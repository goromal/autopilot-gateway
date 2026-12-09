//! Link log (`link_log_enabled`): every frame crossing the autopilot link,
//! in a standard `.tlog` (each frame prefixed by its big-endian UTC time in
//! microseconds). A new file starts at every logging edge (rule LG). The link
//! threads only `try_send`; a full queue drops and counts the frame.

use std::fs::File;
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

use crossbeam_channel::{bounded, Receiver, Sender, TrySendError};

use crate::codec::MSG_REMOTE_LOG_DATA_BLOCK;
use crate::files::utc_stamp;

/// `link_log_queue` (compiled in).
const QUEUE: usize = 16_384;

enum Entry {
    Frame { utc_us: u64, bytes: Vec<u8> },
    Roll,
}

/// The link threads' handle to the writer.
#[derive(Clone)]
pub struct LinkLog {
    tx: Sender<Entry>,
    data_blocks: bool,
    pub dropped: Arc<AtomicU64>,
}

impl LinkLog {
    pub fn record(&self, msgid: u32, bytes: &[u8]) {
        if msgid == MSG_REMOTE_LOG_DATA_BLOCK && !self.data_blocks {
            return;
        }
        let utc_us = SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or(Duration::ZERO).as_micros() as u64;
        if let Err(TrySendError::Full(_)) = self.tx.try_send(Entry::Frame { utc_us, bytes: bytes.to_vec() }) {
            self.dropped.fetch_add(1, Ordering::Relaxed);
        }
    }

    /// Close the current file; the next frame opens a new one.
    pub fn roll(&self) {
        let _ = self.tx.try_send(Entry::Roll);
    }
}

pub fn spawn(dir: PathBuf, data_blocks: bool) -> LinkLog {
    let (tx, rx) = bounded(QUEUE);
    std::thread::Builder::new()
        .name("link-log".into())
        .spawn(move || run(dir, rx))
        .expect("spawn link-log writer");
    LinkLog { tx, data_blocks, dropped: Arc::default() }
}

fn run(dir: PathBuf, rx: Receiver<Entry>) {
    let mut file: Option<BufWriter<File>> = None;
    let mut session = 0u32;
    while let Ok(entry) = rx.recv() {
        match entry {
            Entry::Roll => {
                if let Some(mut f) = file.take() {
                    let _ = f.flush();
                }
            }
            Entry::Frame { utc_us, bytes } => {
                if file.is_none() {
                    session += 1;
                    let _ = std::fs::create_dir_all(&dir);
                    let path = dir.join(format!("{}_{session}.tlog", utc_stamp(SystemTime::now())));
                    match File::create(&path) {
                        Ok(f) => file = Some(BufWriter::new(f)),
                        Err(e) => {
                            eprintln!("link log {}: {e}", path.display());
                            continue;
                        }
                    }
                }
                let f = file.as_mut().expect("opened above");
                let _ = f.write_all(&utc_us.to_be_bytes()).and_then(|()| f.write_all(&bytes));
                if rx.is_empty() {
                    let _ = f.flush();
                }
            }
        }
    }
}
