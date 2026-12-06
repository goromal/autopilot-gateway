//! State guards (SPEC.md, table G): what a client command needs from the
//! observed vehicle state before it is sent. Checked after the lease, busy
//! and field checks; the first failing condition in table order is reported.

use crate::mav::{CopterMode, MODE_GUIDED};
use crate::types::CommandKind;

/// Observed vehicle state the guards read. `fresh` is false when the latest
/// HEARTBEAT or EXTENDED_SYS_STATE is older than `state_stale`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Observed {
    pub fresh: bool,
    pub armed: bool,
    pub landed: bool,
    pub airborne: bool,
    pub custom_mode: u32,
    pub params_ok: bool,
    pub route_fresh: bool,
    pub route_verified: bool,
}

/// Modes a client may select at any time, and the extra ones allowed only
/// on the ground (manual-throttle modes need a pilot in the air).
const ANY_TIME: [CopterMode; 4] = [CopterMode::Guided, CopterMode::Loiter, CopterMode::Land, CopterMode::Rtl];
const GROUND_ONLY: [CopterMode; 2] = [CopterMode::AltHold, CopterMode::Stabilize];

/// `Ok(())` when the command may be sent, else the table-G reason.
pub fn check(kind: CommandKind, mode: Option<CopterMode>, s: &Observed) -> Result<(), &'static str> {
    if kind != CommandKind::DisengageCustom && !s.fresh {
        return Err("state_unknown");
    }
    let guided = s.custom_mode == MODE_GUIDED;
    match kind {
        CommandKind::Arm => {
            ensure(!s.armed, "already_armed")?;
            ensure(s.landed, "not_landed")
        }
        CommandKind::Disarm => {
            ensure(s.armed, "not_armed")?;
            ensure(s.landed, "in_flight")
        }
        CommandKind::Takeoff => {
            ensure(s.armed, "not_armed")?;
            ensure(s.landed, "not_landed")?;
            ensure(guided, "not_guided")?;
            ensure(s.params_ok, "params_mismatch")?;
            ensure(s.route_fresh, "no_contingency_route")
        }
        CommandKind::SetMode => match mode {
            Some(m) if ANY_TIME.contains(&m) => Ok(()),
            Some(m) if GROUND_ONLY.contains(&m) => ensure(s.landed, "manual_mode_in_flight"),
            _ => Err("mode_not_allowed"),
        },
        CommandKind::EngageCustom => {
            ensure(s.armed, "not_armed")?;
            ensure(s.airborne, "not_airborne")?;
            ensure(guided, "not_guided")
        }
        CommandKind::DisengageCustom => Ok(()),
        CommandKind::ExecuteContingency => {
            ensure(s.armed, "not_armed")?;
            ensure(s.airborne, "not_airborne")?;
            ensure(s.route_verified, "no_contingency_route")
        }
    }
}

fn ensure(ok: bool, reason: &'static str) -> Result<(), &'static str> {
    if ok {
        Ok(())
    } else {
        Err(reason)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flying() -> Observed {
        Observed {
            fresh: true,
            armed: true,
            landed: false,
            airborne: true,
            custom_mode: MODE_GUIDED,
            params_ok: true,
            route_fresh: true,
            route_verified: true,
        }
    }

    #[test]
    fn disarm_in_flight_is_refused() {
        assert_eq!(check(CommandKind::Disarm, None, &flying()), Err("in_flight"));
    }

    #[test]
    fn stale_state_is_unknown_except_disengage() {
        let s = Observed { fresh: false, ..flying() };
        assert_eq!(check(CommandKind::Disarm, None, &s), Err("state_unknown"));
        assert_eq!(check(CommandKind::DisengageCustom, None, &s), Ok(()));
    }

    #[test]
    fn manual_modes_only_on_the_ground() {
        assert_eq!(
            check(CommandKind::SetMode, Some(CopterMode::Stabilize), &flying()),
            Err("manual_mode_in_flight")
        );
        assert_eq!(check(CommandKind::SetMode, Some(CopterMode::Auto), &flying()), Err("mode_not_allowed"));
        assert_eq!(check(CommandKind::SetMode, Some(CopterMode::Land), &flying()), Ok(()));
    }

    #[test]
    fn takeoff_needs_a_fresh_route() {
        let ground = Observed { landed: true, airborne: false, route_fresh: false, ..flying() };
        assert_eq!(check(CommandKind::Takeoff, None, &ground), Err("no_contingency_route"));
    }

    /// A18: every kind against every landed/armed/mode combination matches
    /// the table, and nothing panics.
    #[test]
    fn exhaustive_table() {
        let kinds = [
            CommandKind::Arm,
            CommandKind::Disarm,
            CommandKind::SetMode,
            CommandKind::Takeoff,
            CommandKind::EngageCustom,
            CommandKind::DisengageCustom,
            CommandKind::ExecuteContingency,
        ];
        for kind in kinds {
            for armed in [false, true] {
                for landed in [false, true] {
                    for mode in [0u32, 2, 3, 4, 5, 6, 9] {
                        let s = Observed { armed, landed, airborne: !landed, custom_mode: mode, ..flying() };
                        let got = check(kind, Some(CopterMode::Guided), &s);
                        let expect_ok = match kind {
                            CommandKind::Arm => !armed && landed,
                            CommandKind::Disarm => armed && landed,
                            CommandKind::Takeoff => armed && landed && mode == MODE_GUIDED,
                            CommandKind::SetMode => true,
                            CommandKind::EngageCustom => armed && !landed && mode == MODE_GUIDED,
                            CommandKind::DisengageCustom => true,
                            CommandKind::ExecuteContingency => armed && !landed,
                        };
                        assert_eq!(got.is_ok(), expect_ok, "{kind:?} armed={armed} landed={landed} mode={mode}");
                    }
                }
            }
        }
    }
}
