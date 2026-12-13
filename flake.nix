{
  description = "OllieDrive development environment";
  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixpkgs-unstable";
    flake-utils.url = "github:numtide/flake-utils";
  };
  outputs =
    { nixpkgs, flake-utils, ... }:
    flake-utils.lib.eachDefaultSystem (
      system:
      let
        pkgs = nixpkgs.legacyPackages.${system};
      in
      {
        formatter = pkgs.writeShellScriptBin "format" ''
          if [ "$#" = 0 ]; then set -- flake.nix; fi
          exec ${pkgs.nixfmt}/bin/nixfmt "$@"
        '';
        devShells.default = pkgs.mkShell {
          packages = with pkgs; [
            python312
            uv
            ruff
            basedpyright
            python312Packages.pytest
          ];
          UV_PYTHON = "${pkgs.python312}/bin/python3";
          shellHook = ''
            export UV_CACHE_DIR="$PWD/.cache/uv"
            export PIP_CACHE_DIR="$PWD/.cache/pip"
            export PYTHONPYCACHEPREFIX="$PWD/.cache/pycache"
            export UV_PROJECT_ENVIRONMENT="$PWD/.venv"
            mkdir -p "$UV_CACHE_DIR" "$PIP_CACHE_DIR" "$PYTHONPYCACHEPREFIX"
          ''
          + pkgs.lib.optionalString pkgs.stdenv.hostPlatform.isLinux ''
            export LD_LIBRARY_PATH="${
              pkgs.lib.makeLibraryPath [
                pkgs.stdenv.cc.cc.lib
                pkgs.zlib
                pkgs.systemd
                pkgs.libxkbcommon
                pkgs.libX11
              ]
            }''${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
          '';
        };
      }
    );
}
