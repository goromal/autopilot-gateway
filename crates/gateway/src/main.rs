//! autopilot-gateway: the single MAVLink gateway between ROS 2 services on
//! the mission computer and ArduPilot.
//!
//! DAG: `ingress → gateway → egress`, at 200 Hz.
//!   * `ingress` (`CycleIngressTask<Inbound>`) records every input the
//!     transport received since the last cycle, with the cycle time.
//!   * `gateway` (`FsmBatchTask<GatewayMachine>`) makes every decision.
//!   * `egress` (`BatchEgressTask<Outbound>`) hands the effects back to the
//!     transport, which writes MAVLink, answers ROS 2 and drives the logs.
//!
//! Usage: `autopilot-gateway [CONFIG.toml]`
//!        `autopilot-gateway --replay COPPER_LOG [CONFIG.toml]` (replay gate)
//!        `autopilot-gateway --dump COPPER_LOG` (recorded decisions, without
//!        the telemetry stream)

use std::path::Path;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;
use std::time::{Duration, Instant};

use cu29::prelude::*;
use gateway_core::types::{Inbound, Outbound};
use gateway_core::GatewayMachine;
use msrs_core::{read_copperlists, replay_gate, run_step_all, Batch, LogEnd, Recorded, RtConfig, Trigger};
use msrs_transport::{BatchEgressTask, Cycle, CycleIngressTask, TransportDriver};

mod codec;
mod dataflash;
mod dialect;
mod files;
mod frames;
mod gcs;
mod link;
mod linklog;
mod ros;
mod sessions;
mod settings;
mod transport;

use settings::Settings;
use transport::GatewayTransport;

// Crate-root aliases referenced from copperconfig.ron.
pub type GatewayIngress = CycleIngressTask<Inbound>;
pub type GatewayFsm = msrs_core::FsmBatchTask<GatewayMachine>;
pub type GatewayEgress = BatchEgressTask<Outbound>;
pub type InboundCycle = Cycle<Inbound>;
pub type OutboundBatch = Batch<Outbound>;

#[copper_runtime(config = "copperconfig.ron")]
struct GatewayApplication {}

gen_cumsgs!("copperconfig.ron");

/// 64 MiB copper log slabs.
const SLAB_SIZE: Option<usize> = Some(64 * 1024 * 1024);
/// `cycle_rate` = 200 Hz.
const CYCLE_PERIOD: Duration = Duration::from_millis(5);
/// Inputs waiting for the cycle; beyond this the transport drops and counts.
const INBOUND_CAPACITY: usize = 4096;

fn run(settings: Settings) -> Result<(), String> {
    if !gateway_core::config::install(settings.core.clone()) {
        return Err("configuration installed twice".into());
    }
    let dir = &settings.copper_log_dir;
    std::fs::create_dir_all(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    // Make room for this run within the retention budget, then start a new
    // log named after the run's start time (a restart never overwrites the
    // log of the run before it).
    let reserve = SLAB_SIZE.unwrap_or(0) as u64;
    for f in files::prune_copper_logs(dir, settings.copper_log_keep_bytes.saturating_sub(reserve))
        .map_err(|e| format!("{}: {e}", dir.display()))?
    {
        eprintln!("copper log retention: deleted {}", f.display());
    }
    let log_base = dir.join(format!("{}.copper", files::utc_stamp(std::time::SystemTime::now())));
    eprintln!("recording decisions to {}", log_base.display());

    let stop = Arc::new(AtomicBool::new(false));
    for signal in [signal_hook::consts::SIGTERM, signal_hook::consts::SIGINT] {
        signal_hook::flag::register(signal, stop.clone()).map_err(|e| e.to_string())?;
    }

    let handles = TransportDriver::spawn_bounded(GatewayTransport { settings }, RtConfig::normal(), INBOUND_CAPACITY);
    GatewayIngress::install(handles.from_transport);
    GatewayEgress::install(handles.to_transport);

    let mut app = GatewayApplication::builder()
        .with_log_path(log_base.to_str().ok_or("non-UTF-8 copper log path")?, SLAB_SIZE)
        .map_err(|e| e.to_string())?
        .build()
        .map_err(|e| e.to_string())?;
    app.start_all_tasks().map_err(|e| e.to_string())?;

    let mut next = Instant::now();
    let mut result = Ok(());
    while !stop.load(Ordering::Relaxed) {
        if handles.join.is_finished() {
            result = Err("transport stopped".to_string());
            break;
        }
        if let Err(e) = app.run_one_iteration() {
            result = Err(e.to_string());
            break;
        }
        next += CYCLE_PERIOD;
        let now = Instant::now();
        if next > now {
            std::thread::sleep(next - now);
        } else {
            // Overran: start the next cycle now rather than bursting.
            next = now;
        }
    }
    app.stop_all_tasks().map_err(|e| e.to_string())?;
    // Dropping the application flushes the copper log and closes egress,
    // which ends the transport; wait for it to shut its ROS 2 node down.
    drop(app);
    if let Ok(Err(e)) = handles.join.join() {
        eprintln!("transport: {e}");
    }
    result
}

type RecordedCycle = Recorded<Cycle<Inbound>, Option<OutboundBatch>>;

fn recorded(log_base: &Path) -> Result<Vec<RecordedCycle>, String> {
    let ids = <CuMsgs as MatchingTasks>::get_all_task_ids();
    if ids != ["ingress", "gateway", "egress"] {
        return Err(format!("unexpected copperlist slot order: {ids:?}"));
    }
    let (copperlists, end) = read_copperlists::<CuMsgs>(log_base).map_err(|e| e.to_string())?;
    if end != LogEnd::Eof {
        eprintln!("log did not end cleanly ({end:?}); using what was recorded");
    }
    Ok(copperlists
        .iter()
        .filter_map(|cl| {
            Some(Recorded { id: cl.id, input: cl.msgs.0 .0.payload()?.clone(), output: cl.msgs.0 .1.payload().cloned() })
        })
        .collect())
}

/// Prints every recorded event and effect except the periodic telemetry.
fn dump(log_base: &Path) -> Result<(), String> {
    let telemetry_in = |e: &Inbound| {
        matches!(
            e,
            Inbound::LocalPosition { .. }
                | Inbound::Attitude { .. }
                | Inbound::Gps { .. }
                | Inbound::Battery { .. }
                | Inbound::Heartbeat { .. }
                | Inbound::ExtendedSysState { .. }
                | Inbound::ControllerStatus { .. }
                | Inbound::LogStats { .. }
                | Inbound::FlatSetpoint { .. }
                | Inbound::Keepalive { .. }
        )
    };
    let telemetry_out = |o: &Outbound| {
        matches!(
            o,
            Outbound::VehicleState(_) | Outbound::GatewayStatus(_) | Outbound::ContingencyStatus(_) | Outbound::FlatSetpoint { .. }
        )
    };
    for r in recorded(log_base)? {
        let t = r.input.now_ns as f64 * 1e-9;
        for e in r.input.events.iter().filter(|e| !telemetry_in(e)) {
            println!("{t:10.3} {:>6} in  {e:?}", r.id);
        }
        for o in r.output.iter().flat_map(|b| b.0.iter()).filter(|o| !telemetry_out(o)) {
            println!("{t:10.3} {:>6} out {o:?}", r.id);
        }
    }
    Ok(())
}

/// Re-runs the recorded cycles through a fresh machine (same configuration)
/// and compares every step's effects with the recorded ones.
fn replay(settings: Settings, log_base: &Path) -> Result<(), String> {
    gateway_core::config::install(settings.core.clone());
    let recorded = recorded(log_base)?;
    let mut machine = GatewayMachine::new(settings.core);
    let report = replay_gate(&recorded, |c| {
        let out = run_step_all(&mut machine, &Trigger::Message(c));
        (!out.is_empty()).then_some(Batch(out))
    });
    println!("replayed {} cycle(s): {report:?}", recorded.len());
    if report.passed() {
        Ok(())
    } else {
        Err("replay diverged or the log has gaps".into())
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let result = match args.as_slice() {
        [flag, log] if flag == "--dump" => dump(Path::new(log)),
        [flag, log] if flag == "--replay" => Settings::load(None).and_then(|s| replay(s, Path::new(log))),
        [flag, log, config] if flag == "--replay" => Settings::load(Some(config)).and_then(|s| replay(s, Path::new(log))),
        [] => Settings::load(None).and_then(run),
        [config] => Settings::load(Some(config)).and_then(run),
        _ => Err("usage: autopilot-gateway [CONFIG.toml] | --replay COPPER_LOG [CONFIG.toml] | --dump COPPER_LOG".into()),
    };
    if let Err(e) = result {
        eprintln!("autopilot-gateway: {e}");
        std::process::exit(1);
    }
}
