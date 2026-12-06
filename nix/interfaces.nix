{ pkgs ? import ./pkgs.nix }:
let
  jazzy = pkgs.rosPackages.jazzy;
in
jazzy.buildRosPackage {
  pname = "ros-jazzy-autopilot-gateway-interfaces";
  version = "0.1.0";
  src = ../interfaces/autopilot_gateway_interfaces;
  buildType = "ament_cmake";
  nativeBuildInputs = [ jazzy.ament-cmake jazzy.rosidl-default-generators ];
  propagatedBuildInputs = [
    jazzy.rosidl-default-runtime
    jazzy.builtin-interfaces
    jazzy.geometry-msgs
    jazzy.nav-msgs
  ];
  meta.description = "ROS 2 messages and services of the autopilot gateway";
}
