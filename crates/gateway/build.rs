//! Generates the MAVLink dialect from the same XML revision the firmware
//! builds from (third_party/mavlink, or MAVLINK_DEFINITIONS), and exports
//! LOG_INDEX_DIR for #[copper_runtime].

use std::path::PathBuf;

const DIALECTS: [&str; 10] = [
    "ardupilotmega", "common", "standard", "minimal", "uAvionix", "icarous", "loweheiser", "cubepilot",
    "csAirLink", "indi",
];

fn main() {
    let out = PathBuf::from(std::env::var("OUT_DIR").unwrap());
    println!("cargo:rustc-env=LOG_INDEX_DIR={}", out.display());

    let src = std::env::var("MAVLINK_DEFINITIONS").map(PathBuf::from).unwrap_or_else(|_| {
        PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../third_party/mavlink/message_definitions/v1.0")
    });
    println!("cargo:rerun-if-env-changed=MAVLINK_DEFINITIONS");
    let defs = out.join("defs");
    std::fs::create_dir_all(&defs).unwrap();
    for name in DIALECTS {
        let file = src.join(format!("{name}.xml"));
        println!("cargo:rerun-if-changed={}", file.display());
        std::fs::copy(&file, defs.join(format!("{name}.xml")))
            .unwrap_or_else(|e| panic!("dialect {}: {e}", file.display()));
    }
    let gen = out.join("mavlink");
    std::fs::create_dir_all(&gen).unwrap();
    mavlink_bindgen::generate(mavlink_bindgen::XmlDefinitions::Directory(&defs), &gen).expect("generate dialect");
}
