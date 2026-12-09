//! Local NED (metres from the EKF origin) to WGS-84, on the local tangent
//! plane at the origin using the ellipsoid's radii of curvature there
//! (SPEC.md, Conversion). Accurate to centimetres within the 2 km route
//! radius.

const WGS84_A: f64 = 6_378_137.0;
const WGS84_E2: f64 = 6.694_379_990_14e-3;

/// The EKF origin, as reported in GPS_GLOBAL_ORIGIN.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Origin {
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub alt_amsl_m: f64,
}

impl Origin {
    pub fn from_e7(lat_e7: i32, lon_e7: i32, alt_mm: i32) -> Self {
        Self {
            lat_deg: f64::from(lat_e7) * 1e-7,
            lon_deg: f64::from(lon_e7) * 1e-7,
            alt_amsl_m: f64::from(alt_mm) * 1e-3,
        }
    }

    /// (latitude·1e7, longitude·1e7, altitude AMSL) of a local NED point.
    pub fn to_global(&self, north: f64, east: f64, down: f64) -> (i32, i32, f64) {
        let lat0 = self.lat_deg.to_radians();
        let s = lat0.sin();
        let w = 1.0 - WGS84_E2 * s * s;
        let r_meridian = WGS84_A * (1.0 - WGS84_E2) / (w * w.sqrt());
        let r_normal = WGS84_A / w.sqrt();
        let lat = self.lat_deg + (north / r_meridian).to_degrees();
        let lon = self.lon_deg + (east / (r_normal * lat0.cos())).to_degrees();
        ((lat * 1e7).round() as i32, (lon * 1e7).round() as i32, self.alt_amsl_m - down)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn origin_maps_to_itself() {
        let o = Origin::from_e7(-353_632_621, 1_491_652_374, 584_000);
        assert_eq!(o.to_global(0.0, 0.0, 0.0), (-353_632_621, 1_491_652_374, 584.0));
    }

    #[test]
    fn one_kilometre_north_and_east() {
        // Hand check at 35.36° S: a meridian degree is 110 947.2 m and a
        // parallel degree 90 882.9 m (WGS-84 radii of curvature).
        let o = Origin::from_e7(-353_632_621, 1_491_652_374, 584_000);
        let (lat, lon, alt) = o.to_global(1000.0, 1000.0, -20.0);
        assert!((f64::from(lat - o.to_global(0.0, 0.0, 0.0).0) * 1e-7 - 1000.0 / 110_947.2).abs() < 2e-7);
        assert!((f64::from(lon - 1_491_652_374) * 1e-7 - 1000.0 / 90_882.9).abs() < 2e-7);
        assert!((alt - 604.0).abs() < 1e-9);
    }
}
