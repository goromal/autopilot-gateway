//! Conversion of the autopilot's NED / FRD state to the ROS conventions
//! (REP 103): world frame `map` in ENU, body frame `base_link` in FLU.
//! Used only to publish standard pose and TF messages; decisions stay in
//! the autopilot's frames.

/// Quaternion `[w, x, y, z]`.
pub type Quat = [f64; 4];

fn mul(a: Quat, b: Quat) -> Quat {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

/// Rotation taking NED world coordinates to ENU (roll π, yaw π/2).
const NED_TO_ENU: Quat = [0.0, std::f64::consts::FRAC_1_SQRT_2, std::f64::consts::FRAC_1_SQRT_2, 0.0];
/// Rotation taking FLU body coordinates to FRD (roll π).
const FLU_TO_FRD: Quat = [0.0, 1.0, 0.0, 0.0];

/// NED position (or any world vector) in ENU.
pub fn position_enu(ned: [f64; 3]) -> [f64; 3] {
    [ned[1], ned[0], -ned[2]]
}

/// Attitude of the FRD body in NED, `[w, x, y, z]`, as the attitude of the
/// FLU body in ENU.
pub fn attitude_enu(q_ned_frd: Quat) -> Quat {
    let q = mul(mul(NED_TO_ENU, q_ned_frd), FLU_TO_FRD);
    let n = q.iter().map(|c| c * c).sum::<f64>().sqrt();
    if n == 0.0 || !n.is_finite() {
        return [1.0, 0.0, 0.0, 0.0];
    }
    // Keep w non-negative: the same rotation, one canonical sign.
    let s = if q[0] < 0.0 { -1.0 / n } else { 1.0 / n };
    [q[0] * s, q[1] * s, q[2] * s, q[3] * s]
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rotate(q: Quat, v: [f64; 3]) -> [f64; 3] {
        let p = mul(mul(q, [0.0, v[0], v[1], v[2]]), [q[0], -q[1], -q[2], -q[3]]);
        [p[1], p[2], p[3]]
    }

    fn close(a: [f64; 3], b: [f64; 3]) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12)
    }

    #[test]
    fn level_and_facing_north_is_yaw_90_in_enu() {
        let q = attitude_enu([1.0, 0.0, 0.0, 0.0]);
        assert!(close(rotate(q, [1.0, 0.0, 0.0]), [0.0, 1.0, 0.0]), "forward is north");
        assert!(close(rotate(q, [0.0, 0.0, 1.0]), [0.0, 0.0, 1.0]), "up is up");
        assert!(close(position_enu([1.0, 2.0, -3.0]), [2.0, 1.0, 3.0]));
    }

    #[test]
    fn every_body_vector_lands_where_the_ned_attitude_puts_it() {
        // An arbitrary attitude (roll, pitch and yaw all nonzero).
        let raw: Quat = [0.8, 0.2, -0.3, 0.45];
        let n = raw.iter().map(|c| c * c).sum::<f64>().sqrt();
        let q_ned = raw.map(|c| c / n);
        let q_enu = attitude_enu(q_ned);
        for v_frd in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.3, -0.7, 0.2]] {
            let v_flu = [v_frd[0], -v_frd[1], -v_frd[2]];
            let via_ned = position_enu(rotate(q_ned, v_frd));
            assert!(close(rotate(q_enu, v_flu), via_ned));
        }
    }
}
