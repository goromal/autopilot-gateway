# Development shell: ROS 2 Jazzy with the gateway interfaces, Rust 1.95,
# and libclang for r2r's binding generation.
let
  pkgs = import ./nix/pkgs.nix;
  interfaces = import ./nix/interfaces.nix { inherit pkgs; };
  rosEnv = pkgs.rosPackages.jazzy.buildEnv {
    paths = with pkgs.rosPackages.jazzy; [ ros-core std-msgs nav-msgs geometry-msgs tf2-msgs interfaces ];
  };
  rust = pkgs.rust-bin.stable."1.95.0".default.override { extensions = [ "rustfmt" "clippy" ]; };
in
pkgs.mkShell {
  buildInputs = [ rosEnv rust pkgs.clang pkgs.pkg-config ];
  LIBCLANG_PATH = "${pkgs.llvmPackages.libclang.lib}/lib";
}
