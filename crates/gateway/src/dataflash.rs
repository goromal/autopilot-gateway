//! DataFlash writer (I13, R9): acknowledges each `REMOTE_LOG_DATA_BLOCK`,
//! writes it at its sequence position (so reordered and resent blocks land
//! in place) and reports statistics to the cycle once per second.
//!
//! ArduPilot starts a log at block 0 on `START`, resends any block not
//! acknowledged within 100 ms, and stops streaming after 10 s without
//! acknowledgements. A block the link reader dropped is therefore not lost:
//! it arrives again. A gap is a block below the highest received that has
//! not arrived (yet).

use std::collections::BTreeSet;
use std::fs::File;
use std::os::unix::fs::FileExt;
use std::path::{Path, PathBuf};
use std::sync::atomic::Ordering;
use std::sync::Arc;
use std::time::{Duration, Instant, SystemTime};

use crossbeam_channel::{select, tick, Receiver, Sender};
use gateway_core::types::Inbound;

use crate::codec::{self, Ids, LogBlock, REMOTE_LOG_BLOCK_LEN, REMOTE_LOG_START, REMOTE_LOG_STOP};
use crate::dialect::MavMessage;
use crate::files::utc_stamp;
use crate::link::LinkCounters;

/// `log_queue` (compiled in): blocks between the link reader and the writer.
pub const QUEUE: usize = 4096;
/// Re-send `START` when streaming was requested but nothing arrived for this
/// long (the link dropped, or the autopilot timed the session out).
const RESTART_AFTER: Duration = Duration::from_secs(3);
const STATS_PERIOD: Duration = Duration::from_secs(1);

/// One streaming session's file.
pub struct Session {
    file: File,
    pub path: PathBuf,
    highest: Option<u32>,
    missing: BTreeSet<u32>,
    pub blocks: u64,
}

impl Session {
    pub fn create(dir: &Path, number: u32) -> std::io::Result<Self> {
        std::fs::create_dir_all(dir)?;
        let path = dir.join(format!("{}_{number}.bin", utc_stamp(SystemTime::now())));
        Ok(Self { file: File::create(&path)?, path, highest: None, missing: BTreeSet::new(), blocks: 0 })
    }

    /// Write one block. Returns false for a duplicate (already written).
    pub fn write(&mut self, block: &LogBlock) -> std::io::Result<bool> {
        let seq = block.seqno;
        match self.highest {
            Some(h) if seq <= h => {
                if !self.missing.remove(&seq) {
                    return Ok(false);
                }
            }
            _ => {
                let first_new = self.highest.map_or(0, |h| h + 1);
                self.missing.extend(first_new..seq);
                self.highest = Some(seq);
            }
        }
        self.file.write_all_at(&block.data, u64::from(seq) * REMOTE_LOG_BLOCK_LEN as u64)?;
        self.blocks += 1;
        Ok(true)
    }

    pub fn gaps(&self) -> u64 {
        self.missing.len() as u64
    }

    /// True when block 0 arrives again: the autopilot started a new log.
    fn restarted_by(&self, block: &LogBlock) -> bool {
        block.seqno == 0 && self.highest.is_some() && !self.missing.contains(&0)
    }
}

pub struct DataflashWriter {
    pub ids: Ids,
    pub dir: PathBuf,
    pub blocks: Receiver<LogBlock>,
    pub control: Receiver<bool>,
    pub to_autopilot: Sender<MavMessage>,
    pub to_cycle: Sender<Inbound>,
    /// The link reader's counters; `log_blocks_dropped` is reported.
    pub counters: Arc<LinkCounters>,
}

impl DataflashWriter {
    pub fn run(self) {
        let stats = tick(STATS_PERIOD);
        let mut wanted = false;
        let mut session: Option<Session> = None;
        let mut sessions = 0u32;
        let mut written_total = 0u64;
        let mut last_block = Instant::now();
        let mut last_start = Instant::now();
        let send = |msg| {
            let _ = self.to_autopilot.send(msg);
        };
        loop {
            select! {
                recv(self.control) -> start => {
                    let Ok(start) = start else { return };
                    wanted = start;
                    send(codec::log_status(&self.ids, if start { REMOTE_LOG_START } else { REMOTE_LOG_STOP }, true));
                    last_start = Instant::now();
                    last_block = Instant::now();
                    // A stop ends the session; a start begins a new one at block 0.
                    session = None;
                }
                recv(self.blocks) -> block => {
                    let Ok(block) = block else { return };
                    if !wanted {
                        // Streaming we did not ask for (or left over): stop it.
                        send(codec::log_status(&self.ids, REMOTE_LOG_STOP, true));
                        continue;
                    }
                    last_block = Instant::now();
                    if session.as_ref().is_some_and(|s| s.restarted_by(&block)) {
                        session = None;
                    }
                    if session.is_none() {
                        sessions += 1;
                        match Session::create(&self.dir, sessions) {
                            Ok(s) => session = Some(s),
                            Err(e) => {
                                // Unacknowledged: the autopilot resends it.
                                eprintln!("dataflash {}: {e}", self.dir.display());
                                continue;
                            }
                        }
                    }
                    let s = session.as_mut().expect("created above");
                    match s.write(&block) {
                        Ok(new) => {
                            written_total += u64::from(new);
                            send(codec::log_status(&self.ids, block.seqno, true));
                        }
                        Err(e) => eprintln!("dataflash {}: {e}", s.path.display()),
                    }
                }
                recv(stats) -> _ => {
                    if wanted && last_block.elapsed() > RESTART_AFTER && last_start.elapsed() > RESTART_AFTER {
                        send(codec::log_status(&self.ids, REMOTE_LOG_START, true));
                        last_start = Instant::now();
                    }
                    let _ = self.to_cycle.try_send(Inbound::LogStats {
                        blocks_written: written_total,
                        gaps: session.as_ref().map_or(0, Session::gaps),
                        dropped: self.counters.log_blocks_dropped.load(Ordering::Relaxed),
                    });
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(seqno: u32, fill: u8) -> LogBlock {
        LogBlock { seqno, data: [fill; REMOTE_LOG_BLOCK_LEN] }
    }

    #[test]
    fn blocks_land_in_place_and_gaps_close() {
        let dir = std::env::temp_dir().join(format!("gw-df-{}", std::process::id()));
        let mut s = Session::create(&dir, 1).unwrap();
        assert!(s.write(&block(0, 1)).unwrap());
        assert!(s.write(&block(3, 4)).unwrap());
        assert_eq!(s.gaps(), 2);
        assert!(s.write(&block(2, 3)).unwrap());
        assert!(!s.write(&block(2, 3)).unwrap(), "duplicate");
        assert!(s.write(&block(1, 2)).unwrap());
        assert_eq!(s.gaps(), 0);
        assert!(s.restarted_by(&block(0, 9)));
        let bytes = std::fs::read(&s.path).unwrap();
        assert_eq!(bytes.len(), 4 * REMOTE_LOG_BLOCK_LEN);
        for (i, chunk) in bytes.chunks(REMOTE_LOG_BLOCK_LEN).enumerate() {
            assert!(chunk.iter().all(|b| usize::from(*b) == i + 1));
        }
        std::fs::remove_dir_all(dir).unwrap();
    }
}
