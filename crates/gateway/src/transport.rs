//! The gateway's one msrs transport: MAVLink (autopilot link, GCS relay,
//! DataFlash and link-log writers) and ROS 2 behind a single inbound queue,
//! so the cycle sees every input in arrival order. The driver thread routes
//! each effect of a cycle to the thread that carries it out.

use std::sync::{Arc, Mutex};
use std::thread::JoinHandle;
use std::time::{Duration, Instant, SystemTime};

use crossbeam_channel::{bounded, unbounded, Receiver, Sender};
use gateway_core::types::{Inbound, Outbound};
use msrs_core::{RtConfig, SchedPolicy};
use msrs_transport::Transport;

use crate::codec;
use crate::dataflash::{self, DataflashWriter};
use crate::gcs;
use crate::link::{self, Endpoint, LinkCounters, ReaderSinks};
use crate::linklog;
use crate::ros;
use crate::sessions::Sessions;
use crate::settings::Settings;

const FRAME_QUEUE: usize = 1024;
const ROS_RESTART_DELAY: Duration = Duration::from_secs(1);
/// Longest wait for the link writer to send the final frames at shutdown.
const SHUTDOWN_FLUSH: Duration = Duration::from_millis(500);

pub struct GatewayTransport {
    pub settings: Settings,
}

impl GatewayTransport {
    fn rt(&self) -> RtConfig {
        match self.settings.transport_fifo_priority {
            0 => RtConfig::normal(),
            p => RtConfig { scheduler: SchedPolicy::Fifo(p), affinity: Vec::new() },
        }
    }
}

fn spawn(name: &str, rt: Option<RtConfig>, f: impl FnOnce() + Send + 'static) -> JoinHandle<()> {
    std::thread::Builder::new()
        .name(name.into())
        .spawn(move || {
            if let Some(rt) = rt {
                if let Err(e) = rt.apply() {
                    eprintln!("{}: real-time scheduling: {e}", std::thread::current().name().unwrap_or("?"));
                }
            }
            f()
        })
        .expect("spawn transport thread")
}

impl Transport for GatewayTransport {
    type Inbound = Inbound;
    type Outbound = Outbound;

    fn run(self, rx_out: Receiver<Outbound>, tx_in: Sender<Inbound>) -> Result<(), String> {
        let s = &self.settings;
        let ids = s.ids();
        let endpoint = Endpoint::parse(&s.autopilot_endpoint)?;
        let counters = Arc::new(LinkCounters::default());
        let rt = self.rt();

        let link_log = s.link_log_enabled.then(|| linklog::spawn(s.link_log_dir.clone(), s.link_log_data_blocks));
        let (gw_tx, gw_rx) = unbounded();
        let (relay_tx, relay_rx) = bounded(FRAME_QUEUE);
        let (blocks_tx, blocks_rx) = bounded(dataflash::QUEUE);
        let (log_ctl_tx, log_ctl_rx) = unbounded();
        let writer = Arc::new(Mutex::new(None));

        // GCS relay.
        let gcs_down = if s.gcs_endpoint.is_empty() {
            None
        } else {
            let socket = Arc::new(gcs::bind(&s.gcs_endpoint)?);
            let peers = Arc::new(gcs::Peers::default());
            let gcs_counters = Arc::new(gcs::GcsCounters::default());
            let (down_tx, down_rx) = bounded(FRAME_QUEUE);
            {
                let (socket, peers, counters) = (socket.clone(), peers.clone(), gcs_counters.clone());
                spawn("gcs-down", None, move || gcs::run_downlink(socket, peers, down_rx, counters));
            }
            let (relay_tx, cycle) = (relay_tx.clone(), tx_in.clone());
            spawn("gcs-up", None, move || gcs::run_uplink(ids, socket, peers, relay_tx, cycle, gcs_counters));
            Some(down_tx)
        };

        // Autopilot link.
        {
            let sinks = ReaderSinks { cycle: tx_in.clone(), gcs: gcs_down, log_blocks: blocks_tx, link_log: link_log.clone() };
            let (writer, counters) = (writer.clone(), counters.clone());
            spawn("link-reader", Some(rt.clone()), move || link::run_reader(endpoint, ids, sinks, writer, counters));
        }
        {
            let (link_log, counters) = (link_log.clone(), counters.clone());
            spawn("link-writer", Some(rt), move || link::run_writer(ids, gw_rx, relay_rx, writer, link_log, counters));
        }

        // DataFlash writer.
        {
            let w = DataflashWriter {
                ids,
                dir: s.log_dir.clone(),
                blocks: blocks_rx,
                control: log_ctl_rx,
                to_autopilot: gw_tx.clone(),
                to_cycle: tx_in.clone(),
                counters: counters.clone(),
            };
            spawn("dataflash", None, move || w.run());
        }

        // ROS 2 node, restarted if the middleware fails.
        let (ros_tx, ros_rx) = unbounded();
        let ros_thread;
        {
            let (namespace, node_name, cycle) = (s.ros_namespace.clone(), s.ros_node_name.clone(), tx_in.clone());
            ros_thread = spawn("ros", None, move || loop {
                let settings = ros::RosSettings { namespace: namespace.clone(), node_name: node_name.clone() };
                match ros::run(settings, cycle.clone(), ros_rx.clone()) {
                    Err(e) if e == "cycle disconnected" => return,
                    Err(e) => eprintln!("ros: {e}; restarting"),
                    Ok(()) => return,
                }
                std::thread::sleep(ROS_RESTART_DELAY);
            });
        }
        drop(tx_in);

        let mut sessions = Sessions::new(s.session_dir.clone());
        // Route every effect, in decision order per destination.
        while let Ok(out) = rx_out.recv() {
            if let Some(msg) = codec::encode(&ids, &out) {
                let _ = gw_tx.send(msg);
                continue;
            }
            match out {
                Outbound::Nothing => {}
                Outbound::LogControl { start } => {
                    let _ = log_ctl_tx.send(start);
                }
                Outbound::ArmingEdge { armed } => {
                    if let Some(log) = &link_log {
                        log.roll();
                    }
                    if let Err(e) = sessions.edge(armed, SystemTime::now()) {
                        eprintln!("session record {}: {e}", s.session_dir.display());
                    }
                }
                other => {
                    let _ = ros_tx.send(other);
                }
            }
        }
        if let Err(e) = sessions.shutdown(SystemTime::now()) {
            eprintln!("session record {}: {e}", s.session_dir.display());
        }
        // The DAG is gone. End the DataFlash session (A16) and give the link
        // writer a moment to send it, then shut the ROS 2 node down before
        // the process exits; the link threads hold no middleware state and
        // end with the process.
        let _ = gw_tx.send(codec::log_status(&ids, codec::REMOTE_LOG_STOP, true));
        let deadline = Instant::now() + SHUTDOWN_FLUSH;
        while !gw_tx.is_empty() && Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(5));
        }
        drop(ros_tx);
        let _ = ros_thread.join();
        Ok(())
    }
}
