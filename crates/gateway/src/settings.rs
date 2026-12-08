//! The service's startup configuration file (TOML): the decision core's
//! `GatewayConfig` plus the transports' endpoints, identities and paths.

use std::path::PathBuf;

use gateway_core::GatewayConfig;
use serde::Deserialize;

#[derive(Debug, Clone, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct Settings {
    /// `tcp:HOST:PORT`, `udpout:HOST:PORT`, `udpin:ADDR:PORT` or
    /// `serial:DEVICE:BAUD`.
    pub autopilot_endpoint: String,
    /// `udp:ADDR:PORT` to listen on; every recent sender is a peer.
    /// Empty disables the GCS relay.
    pub gcs_endpoint: String,
    pub gateway_sysid: u8,
    pub gateway_compid: u8,
    pub log_dir: PathBuf,
    pub link_log_enabled: bool,
    pub link_log_dir: PathBuf,
    pub link_log_data_blocks: bool,
    /// Copper log of every recorded cycle, one per run
    /// (`<dir>/<UTC start>.copper`).
    pub copper_log_dir: PathBuf,
    /// Bytes of copper logs kept; the oldest runs are deleted at startup
    /// beyond this.
    pub copper_log_keep_bytes: u64,
    /// Flight-session records (see sessions.rs).
    pub session_dir: PathBuf,
    /// ROS 2 namespace and node name.
    pub ros_namespace: String,
    pub ros_node_name: String,
    /// `SCHED_FIFO` priority for the transport threads; 0 keeps normal
    /// scheduling (SITL).
    pub transport_fifo_priority: u8,
    pub core: GatewayConfig,
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            autopilot_endpoint: "tcp:127.0.0.1:5760".into(),
            gcs_endpoint: "udp:0.0.0.0:14550".into(),
            gateway_sysid: 245,
            gateway_compid: 191,
            log_dir: "/var/lib/autopilot-gateway/dataflash".into(),
            link_log_enabled: false,
            link_log_dir: "/var/lib/autopilot-gateway/tlog".into(),
            link_log_data_blocks: false,
            copper_log_dir: "/var/lib/autopilot-gateway/copper".into(),
            copper_log_keep_bytes: 2 << 30,
            session_dir: "/var/lib/autopilot-gateway/sessions".into(),
            ros_namespace: "/autopilot".into(),
            ros_node_name: "gateway".into(),
            transport_fifo_priority: 0,
            core: GatewayConfig::default(),
        }
    }
}

impl Settings {
    pub fn load(path: Option<&str>) -> Result<Self, String> {
        let Some(path) = path else { return Ok(Self::default()) };
        let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
        toml::from_str(&text).map_err(|e| format!("{path}: {e}"))
    }

    pub fn ids(&self) -> crate::codec::Ids {
        crate::codec::Ids {
            gateway_sysid: self.gateway_sysid,
            gateway_compid: self.gateway_compid,
            autopilot_sysid: self.core.autopilot_sysid,
            autopilot_compid: self.core.autopilot_compid,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn partial_files_keep_the_defaults() {
        let s: Settings = toml::from_str(
            r#"
            autopilot_endpoint = "serial:/dev/ttyAMA0:921600"
            link_log_enabled = true
            [core]
            route_source = "any"
            "#,
        )
        .unwrap();
        assert_eq!(s.autopilot_endpoint, "serial:/dev/ttyAMA0:921600");
        assert!(s.link_log_enabled);
        assert_eq!(s.core.route_source, gateway_core::config::RouteSource::Any);
        assert_eq!(s.core.slot_items, 32);
        assert_eq!(s.gateway_sysid, 245);
    }

    #[test]
    fn unknown_keys_are_errors() {
        assert!(toml::from_str::<Settings>("autopilot = \"x\"").is_err());
    }
}
