//! GCS relay (I12): raw MAVLink frames both ways over UDP, outside the
//! decision cycle. Frames that command the vehicle are also reported to the
//! cycle, for status only. A frame claiming the gateway's system id is
//! dropped (R14): only the gateway may heartbeat as the autopilot's GCS.

use std::net::{SocketAddr, UdpSocket};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crossbeam_channel::{Receiver, Sender, TrySendError};
use gateway_core::types::{GcsAction, Inbound};
use mavlink_core::{MAVLinkMessageRaw, MavlinkReader};

use crate::codec::{self, Ids};
use crate::dialect::MavMessage;

/// Repeated observations of one kind (RC override streams at 50 Hz) reach
/// the cycle at most this often.
const REPORT_PERIOD: Duration = Duration::from_secs(1);

#[derive(Default)]
pub struct GcsCounters {
    pub rx: AtomicU64,
    pub tx: AtomicU64,
    pub dropped_claimed_sysid: AtomicU64,
}

pub fn bind(endpoint: &str) -> Result<UdpSocket, String> {
    let addr = endpoint.strip_prefix("udp:").ok_or_else(|| format!("gcs endpoint {endpoint:?}: expected udp:ADDR:PORT"))?;
    UdpSocket::bind(addr).map_err(|e| format!("gcs endpoint {endpoint:?}: {e}"))
}

/// Autopilot frames out to the peer, once a peer has sent anything.
pub fn run_downlink(socket: Arc<UdpSocket>, peer: Arc<Mutex<Option<SocketAddr>>>, frames: Receiver<Vec<u8>>, counters: Arc<GcsCounters>) {
    while let Ok(bytes) = frames.recv() {
        let to = *peer.lock().unwrap();
        if let Some(to) = to {
            if socket.send_to(&bytes, to).is_ok() {
                counters.tx.fetch_add(1, Ordering::Relaxed);
            }
        }
    }
}

/// GCS frames in: relayed to the link writer and observed.
pub fn run_uplink(
    ids: Ids,
    socket: Arc<UdpSocket>,
    peer: Arc<Mutex<Option<SocketAddr>>>,
    relay: Sender<Vec<u8>>,
    cycle: Sender<Inbound>,
    counters: Arc<GcsCounters>,
) {
    let mut buf = vec![0u8; 65_536];
    let mut last_report: Vec<(GcsAction, Instant)> = Vec::new();
    loop {
        let Ok((n, from)) = socket.recv_from(&mut buf) else { continue };
        {
            // The first sender becomes the peer.
            let mut p = peer.lock().unwrap();
            if p.is_none() {
                *p = Some(from);
            }
        }
        let mut reader = MavlinkReader::new(&buf[..n]);
        while let Ok(frame) = reader.read_any_raw_message::<MavMessage>() {
            counters.rx.fetch_add(1, Ordering::Relaxed);
            let action = codec::gcs_action(&ids, &frame, codec::parse(&frame).as_ref());
            if action != Some(GcsAction::ClaimedGatewaySysid) {
                if let Err(TrySendError::Disconnected(_)) = relay.try_send(raw(&frame).to_vec()) {
                    return;
                }
            } else {
                counters.dropped_claimed_sysid.fetch_add(1, Ordering::Relaxed);
            }
            if let Some(action) = action {
                if due(&mut last_report, action, action == GcsAction::MissionUpload) {
                    let _ = cycle.try_send(Inbound::Gcs { action });
                }
            }
        }
    }
}

fn raw(frame: &MAVLinkMessageRaw) -> &[u8] {
    match frame {
        MAVLinkMessageRaw::V1(f) => f.raw_bytes(),
        MAVLinkMessageRaw::V2(f) => f.raw_bytes(),
    }
}

/// Rate-limits reports per action. Mission uploads are always reported:
/// each one invalidates the gateway's mission layout.
fn due(last: &mut Vec<(GcsAction, Instant)>, action: GcsAction, always: bool) -> bool {
    let now = Instant::now();
    match last.iter_mut().find(|(a, _)| *a == action) {
        Some((_, t)) if !always && now.duration_since(*t) < REPORT_PERIOD => false,
        Some((_, t)) => {
            *t = now;
            true
        }
        None => {
            last.push((action, now));
            true
        }
    }
}
