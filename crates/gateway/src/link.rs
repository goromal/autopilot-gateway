//! The autopilot link: endpoint, link reader and link writer (SPEC.md,
//! Ordering and time). The reader routes decision inputs to the cycle,
//! DataFlash blocks to the DataFlash writer and every other frame to the GCS
//! relay, through bounded queues that drop instead of blocking. The writer is
//! the only writer to the link and serves gateway frames before relayed ones.

use std::io::{self, Read, Write};
use std::net::{SocketAddr, TcpStream, UdpSocket};
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crossbeam_channel::{select, tick, Receiver, Sender, TrySendError};
use gateway_core::types::Inbound;
use mavlink_core::{MAVLinkMessageRaw, MavHeader, MavlinkReader, MavlinkVersion};

use crate::codec::{self, Ids, LogBlock, MSG_REMOTE_LOG_DATA_BLOCK};
use crate::dialect::MavMessage;
use crate::linklog::LinkLog;

/// `timesync_period` (compiled in).
const TIMESYNC_PERIOD: Duration = Duration::from_millis(1000);
const RECONNECT_DELAY: Duration = Duration::from_secs(1);

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Endpoint {
    Tcp(String),
    UdpOut(String),
    UdpIn(String),
    Serial { device: String, baud: u32 },
}

impl Endpoint {
    pub fn parse(s: &str) -> Result<Self, String> {
        let (kind, rest) = s.split_once(':').ok_or_else(|| format!("endpoint {s:?}: expected KIND:ADDRESS"))?;
        Ok(match kind {
            "tcp" => Self::Tcp(rest.into()),
            "udpout" => Self::UdpOut(rest.into()),
            "udpin" | "udp" => Self::UdpIn(rest.into()),
            "serial" => {
                let (device, baud) = rest.rsplit_once(':').ok_or_else(|| format!("endpoint {s:?}: expected serial:DEVICE:BAUD"))?;
                Self::Serial { device: device.into(), baud: baud.parse().map_err(|e| format!("endpoint {s:?}: {e}"))? }
            }
            _ => return Err(format!("endpoint {s:?}: unknown kind {kind:?}")),
        })
    }
}

type LinkRead = Box<dyn Read + Send>;
type LinkWrite = Box<dyn Write + Send>;

/// A datagram socket as a byte stream. Frames never span datagrams, so each
/// `read` hands out the rest of the current datagram before receiving the
/// next. With `udpin` the peer is whoever sent last.
struct UdpLink {
    socket: Arc<UdpSocket>,
    peer: Arc<Mutex<Option<SocketAddr>>>,
    learn_peer: bool,
    buf: Vec<u8>,
    pos: usize,
}

impl Read for UdpLink {
    fn read(&mut self, out: &mut [u8]) -> io::Result<usize> {
        if self.pos == self.buf.len() {
            self.buf.resize(65_536, 0);
            let (n, from) = self.socket.recv_from(&mut self.buf)?;
            self.buf.truncate(n);
            self.pos = 0;
            if self.learn_peer {
                *self.peer.lock().unwrap() = Some(from);
            }
        }
        let n = out.len().min(self.buf.len() - self.pos);
        out[..n].copy_from_slice(&self.buf[self.pos..self.pos + n]);
        self.pos += n;
        Ok(n)
    }
}

struct UdpWrite {
    socket: Arc<UdpSocket>,
    peer: Arc<Mutex<Option<SocketAddr>>>,
}

impl Write for UdpWrite {
    fn write(&mut self, buf: &[u8]) -> io::Result<usize> {
        // No peer yet (udpin before the first datagram): the frame is lost,
        // as it would be on a disconnected link.
        match *self.peer.lock().unwrap() {
            Some(peer) => self.socket.send_to(buf, peer),
            None => Ok(buf.len()),
        }
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn connect(endpoint: &Endpoint) -> io::Result<(LinkRead, LinkWrite)> {
    match endpoint {
        Endpoint::Tcp(addr) => {
            let stream = TcpStream::connect(addr)?;
            stream.set_nodelay(true)?;
            Ok((Box::new(stream.try_clone()?), Box::new(stream)))
        }
        Endpoint::UdpOut(addr) | Endpoint::UdpIn(addr) => {
            let out = matches!(endpoint, Endpoint::UdpOut(_));
            let socket = Arc::new(UdpSocket::bind(if out { "0.0.0.0:0" } else { addr.as_str() })?);
            let peer = Arc::new(Mutex::new(if out { Some(resolve(addr)?) } else { None }));
            let reader = UdpLink { socket: socket.clone(), peer: peer.clone(), learn_peer: !out, buf: Vec::new(), pos: 0 };
            Ok((Box::new(reader), Box::new(UdpWrite { socket, peer })))
        }
        Endpoint::Serial { device, baud } => {
            let port = serialport::new(device, *baud).timeout(Duration::from_secs(3600)).open()?;
            Ok((Box::new(port.try_clone()?), Box::new(port)))
        }
    }
}

fn resolve(addr: &str) -> io::Result<SocketAddr> {
    use std::net::ToSocketAddrs;
    addr.to_socket_addrs()?
        .next()
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, format!("cannot resolve {addr}")))
}

/// Shared counters, published in the gateway status through `LogStats`.
#[derive(Default)]
pub struct LinkCounters {
    pub inbound_dropped: AtomicU64,
    pub relay_dropped: AtomicU64,
    pub log_blocks_dropped: AtomicU64,
    pub written_without_link: AtomicU64,
}

/// Where the link reader sends what it reads.
pub struct ReaderSinks {
    pub cycle: Sender<Inbound>,
    pub gcs: Option<Sender<Vec<u8>>>,
    pub log_blocks: Sender<LogBlock>,
    pub link_log: Option<LinkLog>,
}

/// Something to write to the autopilot.
enum Frame {
    /// A gateway frame, serialised here with the gateway's identity.
    Gateway(Box<MavMessage>),
    /// A GCS frame, written byte for byte.
    Relay(Vec<u8>),
}

fn raw_bytes(frame: &MAVLinkMessageRaw) -> &[u8] {
    match frame {
        MAVLinkMessageRaw::V1(f) => f.raw_bytes(),
        MAVLinkMessageRaw::V2(f) => f.raw_bytes(),
    }
}

fn offer<T>(tx: &Sender<T>, value: T, dropped: &AtomicU64) {
    if let Err(TrySendError::Full(_)) = tx.try_send(value) {
        dropped.fetch_add(1, Ordering::Relaxed);
    }
}

/// Connects, reads until the link fails, and reconnects, forever. The writer
/// half of each connection is handed to the link writer through `writer`.
pub fn run_reader(
    endpoint: Endpoint,
    ids: Ids,
    sinks: ReaderSinks,
    writer: Arc<Mutex<Option<LinkWrite>>>,
    counters: Arc<LinkCounters>,
) {
    let mut reported_down = false;
    loop {
        let (read, write) = match connect(&endpoint) {
            Ok(halves) => halves,
            Err(e) => {
                if !reported_down {
                    offer(&sinks.cycle, Inbound::LinkError { reason: format!("connect: {e}") }, &counters.inbound_dropped);
                    reported_down = true;
                }
                std::thread::sleep(RECONNECT_DELAY);
                continue;
            }
        };
        *writer.lock().unwrap() = Some(write);
        let mut reader = MavlinkReader::new(read);
        let reason = loop {
            match reader.read_any_raw_message::<MavMessage>() {
                Ok(frame) => route(&ids, &frame, &sinks, &counters),
                Err(mavlink_core::error::MessageReadError::Io(e)) => break e.to_string(),
                Err(_) => continue,
            }
        };
        *writer.lock().unwrap() = None;
        offer(&sinks.cycle, Inbound::LinkError { reason }, &counters.inbound_dropped);
        reported_down = true;
        std::thread::sleep(RECONNECT_DELAY);
    }
}

fn route(ids: &Ids, frame: &MAVLinkMessageRaw, sinks: &ReaderSinks, counters: &LinkCounters) {
    let bytes = raw_bytes(frame);
    if let Some(log) = &sinks.link_log {
        log.record(frame.message_id(), bytes);
    }
    if frame.message_id() == MSG_REMOTE_LOG_DATA_BLOCK {
        // Addressed to the gateway, which writes the file; the GCS does not
        // need 50–100 kB/s of log data.
        if let Some(block) = codec::log_block(frame) {
            offer(&sinks.log_blocks, block, &counters.log_blocks_dropped);
        }
        return;
    }
    if let Some(gcs) = &sinks.gcs {
        offer(gcs, bytes.to_vec(), &counters.relay_dropped);
    }
    if let Some(msg) = codec::parse(frame) {
        if let Some(event) = codec::decode(ids, frame, &msg) {
            offer(&sinks.cycle, event, &counters.inbound_dropped);
        }
    }
}

/// The only writer to the link. Gateway frames go first; GCS frames are
/// written only when no gateway frame is waiting. Also sends `TIMESYNC`
/// every `timesync_period` so the link log holds the clock offset.
pub fn run_writer(
    ids: Ids,
    gateway: Receiver<MavMessage>,
    relay: Receiver<Vec<u8>>,
    writer: Arc<Mutex<Option<LinkWrite>>>,
    link_log: Option<LinkLog>,
    counters: Arc<LinkCounters>,
) {
    let start = Instant::now();
    let timesync = tick(TIMESYNC_PERIOD);
    let mut sequence: u8 = 0;
    let mut buf = Vec::with_capacity(300);
    loop {
        let frame = match gateway.try_recv() {
            Ok(msg) => Frame::Gateway(Box::new(msg)),
            Err(_) => select! {
                recv(gateway) -> msg => match msg { Ok(m) => Frame::Gateway(Box::new(m)), Err(_) => return },
                recv(relay) -> raw => match raw { Ok(r) => Frame::Relay(r), Err(_) => continue },
                recv(timesync) -> _ => Frame::Gateway(Box::new(codec::timesync_request(start.elapsed().as_nanos() as i64))),
            },
        };
        let (msgid, bytes): (u32, &[u8]) = match &frame {
            Frame::Gateway(msg) => {
                buf.clear();
                let header = MavHeader { system_id: ids.gateway_sysid.into(), component_id: ids.gateway_compid, sequence };
                sequence = sequence.wrapping_add(1);
                if mavlink_core::write_versioned_msg(&mut buf, MavlinkVersion::V2, header, msg.as_ref()).is_err() {
                    continue;
                }
                (mavlink_core::Message::message_id(msg.as_ref()), &buf)
            }
            Frame::Relay(raw) => (relay_msgid(raw), raw),
        };
        let mut guard = writer.lock().unwrap();
        match guard.as_mut() {
            Some(w) => {
                if w.write_all(bytes).is_err() {
                    // The reader sees the same failure and reconnects.
                    *guard = None;
                }
            }
            None => {
                counters.written_without_link.fetch_add(1, Ordering::Relaxed);
                continue;
            }
        }
        drop(guard);
        if let Some(log) = &link_log {
            log.record(msgid, bytes);
        }
    }
}

fn relay_msgid(raw: &[u8]) -> u32 {
    match raw.first() {
        Some(0xFD) if raw.len() >= 10 => u32::from_le_bytes([raw[7], raw[8], raw[9], 0]),
        Some(0xFE) if raw.len() >= 6 => u32::from(raw[5]),
        _ => u32::MAX,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn endpoints_parse() {
        assert_eq!(Endpoint::parse("tcp:127.0.0.1:5760"), Ok(Endpoint::Tcp("127.0.0.1:5760".into())));
        assert_eq!(
            Endpoint::parse("serial:/dev/ttyAMA0:921600"),
            Ok(Endpoint::Serial { device: "/dev/ttyAMA0".into(), baud: 921_600 })
        );
        assert_eq!(Endpoint::parse("udpin:0.0.0.0:14551"), Ok(Endpoint::UdpIn("0.0.0.0:14551".into())));
        assert!(Endpoint::parse("carrier-pigeon:1").is_err());
        assert!(Endpoint::parse("serial:/dev/ttyAMA0").is_err());
    }

    #[test]
    fn relay_msgid_reads_both_versions() {
        assert_eq!(relay_msgid(&[0xFD, 0, 0, 0, 0, 1, 1, 0x68, 0xA6, 0]), 42600);
        assert_eq!(relay_msgid(&[0xFE, 0, 0, 1, 1, 76]), 76);
    }
}
