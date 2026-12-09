# SITL scenario shell: the gateway's development shell plus rclpy, the
# ROS 2 CLI and pymavlink (DataFlash parsing only; it is self-describing).
let
  pkgs = import ../nix/pkgs.nix;
  interfaces = import ../nix/interfaces.nix { inherit pkgs; };
  rosEnv = pkgs.rosPackages.jazzy.buildEnv {
    paths = with pkgs.rosPackages.jazzy; [ ros-core rclpy ros2cli ros2topic ros2service std-msgs nav-msgs geometry-msgs tf2-msgs interfaces ];
  };
in
pkgs.mkShell {
  buildInputs = [ rosEnv (pkgs.python3.withPackages (p: [ p.pymavlink ])) ];
}
