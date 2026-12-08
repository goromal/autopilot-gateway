//! Flight-session records. A session runs from an arming to the next
//! disarm (or link loss, or gateway shutdown). Each one is a small JSON file
//! in `session_dir`, named after its start, that log-collection tools use to
//! select every service's files for that flight:
//!
//! `{"id": "20261208T043352Z", "armed_utc": "2026-12-08T04:33:52Z",
//!   "disarmed_utc": null | "...", "closed_by": null | "disarm" | "shutdown"}`
//!
//! A record with `disarmed_utc` null is a session still in progress.

use std::io;
use std::path::PathBuf;
use std::time::SystemTime;

use crate::files::{utc_iso, utc_stamp};

pub struct Sessions {
    dir: PathBuf,
    open: Option<Open>,
}

struct Open {
    id: String,
    armed_utc: String,
}

impl Sessions {
    pub fn new(dir: PathBuf) -> Self {
        Self { dir, open: None }
    }

    /// Record an arming edge observed at `now`.
    pub fn edge(&mut self, armed: bool, now: SystemTime) -> io::Result<()> {
        if armed {
            if self.open.is_none() {
                std::fs::create_dir_all(&self.dir)?;
                let open = Open { id: self.unused_id(now), armed_utc: utc_iso(now) };
                self.write(&open, None, None)?;
                self.open = Some(open);
            }
            Ok(())
        } else {
            self.close(now, "disarm")
        }
    }

    /// Close an open session because the gateway is stopping.
    pub fn shutdown(&mut self, now: SystemTime) -> io::Result<()> {
        self.close(now, "shutdown")
    }

    fn close(&mut self, now: SystemTime, why: &str) -> io::Result<()> {
        match self.open.take() {
            Some(open) => self.write(&open, Some(&utc_iso(now)), Some(why)),
            None => Ok(()),
        }
    }

    /// The start stamp, suffixed if a session with that second exists.
    fn unused_id(&self, now: SystemTime) -> String {
        let base = utc_stamp(now);
        (0..)
            .map(|n| if n == 0 { base.clone() } else { format!("{base}-{n}") })
            .find(|id| !self.dir.join(format!("{id}.json")).exists())
            .expect("an unused id")
    }

    fn write(&self, open: &Open, disarmed: Option<&str>, closed_by: Option<&str>) -> io::Result<()> {
        let quoted = |v: Option<&str>| v.map_or("null".to_string(), |s| format!("\"{s}\""));
        let json = format!(
            "{{\"id\": \"{}\", \"armed_utc\": \"{}\", \"disarmed_utc\": {}, \"closed_by\": {}}}\n",
            open.id,
            open.armed_utc,
            quoted(disarmed),
            quoted(closed_by)
        );
        // Write-then-rename, so readers never see a partial record.
        let path = self.dir.join(format!("{}.json", open.id));
        let tmp = self.dir.join(format!(".{}.json.tmp", open.id));
        std::fs::write(&tmp, json)?;
        std::fs::rename(tmp, path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, UNIX_EPOCH};

    #[test]
    fn a_session_opens_on_arming_and_closes_on_disarm() {
        let dir = std::env::temp_dir().join(format!("gw-sessions-{}", std::process::id()));
        let t0 = UNIX_EPOCH + Duration::from_secs(1_796_564_707);
        let mut s = Sessions::new(dir.clone());
        s.edge(false, t0).unwrap(); // disarmed with nothing open: no record
        s.edge(true, t0).unwrap();
        s.edge(true, t0 + Duration::from_secs(1)).unwrap(); // already open
        let path = dir.join("20261206T134507Z.json");
        assert!(std::fs::read_to_string(&path).unwrap().contains("\"disarmed_utc\": null"));
        s.edge(false, t0 + Duration::from_secs(90)).unwrap();
        assert_eq!(
            std::fs::read_to_string(&path).unwrap(),
            "{\"id\": \"20261206T134507Z\", \"armed_utc\": \"2026-12-06T13:45:07Z\", \
             \"disarmed_utc\": \"2026-12-06T13:46:37Z\", \"closed_by\": \"disarm\"}\n"
        );
        // A second session in the same second gets a suffix; shutdown closes it.
        s.edge(true, t0).unwrap();
        s.shutdown(t0 + Duration::from_secs(2)).unwrap();
        assert!(std::fs::read_to_string(dir.join("20261206T134507Z-1.json")).unwrap().contains("\"closed_by\": \"shutdown\""));
        assert_eq!(std::fs::read_dir(&dir).unwrap().count(), 2, "no temporary files left");
        std::fs::remove_dir_all(dir).unwrap();
    }
}
