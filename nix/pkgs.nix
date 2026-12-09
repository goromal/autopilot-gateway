# ROS 2 Jazzy from nix-ros-overlay (the same pin as anixpkgs), plus Rust
# 1.95 from rust-overlay applied to that package set: cu29 needs Rust 1.95,
# and the daemon links against ROS libraries built by this nixpkgs.
let
  rustOverlay = import (fetchTarball {
    url = "https://github.com/oxalica/rust-overlay/archive/3c1261f35bbe790053bfd44c4878ff968f70842e.tar.gz";
    sha256 = "sha256-INKS/ZtvjXLYYer6IiYuZWTOlThOO5mYU5YprZkA4jc=";
  });
in
import (fetchTarball {
  url = "https://github.com/lopsided98/nix-ros-overlay/archive/13634b579b61299abfc5389d7d47dd7d1701a3a2.tar.gz";
  sha256 = "sha256-5YNXRhVC6tYWc18tN4ZkWKgQaPnsiFOWQPOasyKjMZM=";
}) { overlays = [ rustOverlay ]; }
