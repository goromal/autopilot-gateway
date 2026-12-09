//! File naming shared by the DataFlash, link-log and copper-log writers, and
//! the copper-log retention budget.

use std::path::{Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

/// `YYYYMMDDTHHMMSSZ` for a wall-clock time (UTC).
pub fn utc_stamp(t: SystemTime) -> String {
    let secs = t.duration_since(UNIX_EPOCH).map_or(0, |d| d.as_secs());
    let (days, rem) = (secs / 86_400, secs % 86_400);
    let (y, m, d) = civil_from_days(days as i64);
    format!("{y:04}{m:02}{d:02}T{:02}{:02}{:02}Z", rem / 3600, rem % 3600 / 60, rem % 60)
}

/// `YYYY-MM-DDTHH:MM:SSZ` (ISO 8601, UTC).
pub fn utc_iso(t: SystemTime) -> String {
    let s = utc_stamp(t);
    format!("{}-{}-{}T{}:{}:{}Z", &s[0..4], &s[4..6], &s[6..8], &s[9..11], &s[11..13], &s[13..15])
}

/// The run a copper-log file belongs to: `<stamp>.copper` (copper's link to
/// the first slab) and `<stamp>_<n>.copper` (the slabs) share `<stamp>`.
fn copper_run(name: &str) -> Option<&str> {
    let stem = name.strip_suffix(".copper")?;
    Some(match stem.rsplit_once('_') {
        Some((run, n)) if !n.is_empty() && n.bytes().all(|b| b.is_ascii_digit()) => run,
        _ => stem,
    })
}

/// Delete the oldest runs' copper logs until the directory holds at most
/// `budget` bytes. Run names are UTC stamps, so they sort oldest first.
/// Returns the deleted files.
pub fn prune_copper_logs(dir: &Path, budget: u64) -> std::io::Result<Vec<PathBuf>> {
    let mut runs: std::collections::BTreeMap<String, (u64, Vec<PathBuf>)> = Default::default();
    for entry in std::fs::read_dir(dir)? {
        let entry = entry?;
        let name = entry.file_name().to_string_lossy().into_owned();
        let Some(run) = copper_run(&name) else { continue };
        let meta = std::fs::symlink_metadata(entry.path())?;
        let size = if meta.file_type().is_symlink() { 0 } else { meta.len() };
        let slot = runs.entry(run.to_string()).or_default();
        slot.0 += size;
        slot.1.push(entry.path());
    }
    let mut total: u64 = runs.values().map(|(size, _)| size).sum();
    let mut deleted = Vec::new();
    for (size, files) in runs.into_values() {
        if total <= budget {
            break;
        }
        for f in files {
            std::fs::remove_file(&f)?;
            deleted.push(f);
        }
        total -= size;
    }
    Ok(deleted)
}

/// Gregorian date from days since 1970-01-01 (Howard Hinnant's algorithm).
fn civil_from_days(z: i64) -> (i64, u32, u32) {
    let z = z + 719_468;
    let era = z.div_euclid(146_097);
    let doe = z.rem_euclid(146_097);
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    (yoe + era * 400 + i64::from(m <= 2), m, d)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::Duration;

    #[test]
    fn stamps_are_utc() {
        assert_eq!(utc_stamp(UNIX_EPOCH), "19700101T000000Z");
        // 2026-12-06 13:45:07 UTC
        assert_eq!(utc_stamp(UNIX_EPOCH + Duration::from_secs(1_796_564_707)), "20261206T134507Z");
        // leap day
        assert_eq!(utc_stamp(UNIX_EPOCH + Duration::from_secs(951_782_400)), "20000229T000000Z");
    }

    #[test]
    fn pruning_drops_the_oldest_runs_first() {
        let dir = std::env::temp_dir().join(format!("gw-prune-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        for (run, slabs) in [("20261201T000000Z", 2), ("20261202T000000Z", 1), ("20261203T000000Z", 1)] {
            for n in 0..slabs {
                std::fs::write(dir.join(format!("{run}_{n}.copper")), vec![0u8; 100]).unwrap();
            }
            std::os::unix::fs::symlink(format!("{run}_0.copper"), dir.join(format!("{run}.copper"))).unwrap();
        }
        std::fs::write(dir.join("notes.txt"), b"kept").unwrap();
        // 400 bytes recorded; a 250-byte budget drops the oldest run (200).
        let deleted = prune_copper_logs(&dir, 250).unwrap();
        assert_eq!(deleted.len(), 3);
        let mut left: Vec<_> = std::fs::read_dir(&dir).unwrap().map(|e| e.unwrap().file_name().into_string().unwrap()).collect();
        left.sort();
        assert_eq!(
            left,
            ["20261202T000000Z.copper", "20261202T000000Z_0.copper", "20261203T000000Z.copper", "20261203T000000Z_0.copper", "notes.txt"]
        );
        std::fs::remove_dir_all(dir).unwrap();
    }
}
