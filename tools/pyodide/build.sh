#!/usr/bin/env bash
# Build the converter's Pyodide wheel: the Rust crate and its PyO3 binding,
# cross-compiled to wasm32-unknown-emscripten, as an abi3 wheel tagged for
# Pyodide (`cp310-abi3-pyemscripten_<abi>_wasm32`).
#
#   tools/pyodide/build.sh [OUT_DIR]      # default: dist-pyodide
#
# What it needs, and fetches when missing:
#   - `pyodide` (pyodide-build), from PyPI into $WORK/.venv-build with uv;
#   - the Pyodide cross-build environment and its emsdk, into
#     $PYODIDE_XBUILDENV_PATH, from the Pyodide release on GitHub
#     ($PYODIDE_EMSDK_DIR: an emsdk of the same Emscripten to use instead);
#   - a Rust toolchain with the wasm32-unknown-emscripten target, via rustup.
#
# The toolchain is not the one Pyodide names (`pyodide config get
# rust_toolchain`, 1.93.0 for Pyodide 314): Rerun 0.38 needs Rust 1.96
# (`core::range`). Any stable Rust since 1.93 builds the Emscripten target
# with wasm exceptions, as Pyodide does; $RUST_TOOLCHAIN picks another.
#
# Rerun's crates are copied and rewritten for Emscripten first
# (vendor_rerun.py) and patched in through .cargo/config.toml.
#
# Environment:
#   PYODIDE_VERSION        the Pyodide release to build for (default 314.0.8)
#   PYODIDE_BUILD_VERSION  the pyodide-build release (default 0.39.4)
#   RUST_TOOLCHAIN         rustup toolchain (default stable)
#   WORK                   scratch space (default .pyodide-work)
#   PYODIDE_XBUILDENV_PATH where the cross-build environment lives
#                          (default $WORK/xbuildenv)
#   PYODIDE_EMSDK_DIR      an installed emsdk of the release's Emscripten, to
#                          link instead of installing one
set -euo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
project=$(cd "${here}/../.." && pwd)
out=$(mkdir -p "${1:-${project}/dist-pyodide}" && cd "${1:-${project}/dist-pyodide}" && pwd)

PYODIDE_VERSION=${PYODIDE_VERSION:-314.0.8}
PYODIDE_BUILD_VERSION=${PYODIDE_BUILD_VERSION:-0.39.4}
RUST_TOOLCHAIN=${RUST_TOOLCHAIN:-stable}
WORK=${WORK:-${project}/.pyodide-work}
mkdir -p "${WORK}"
WORK=$(cd "${WORK}" && pwd)
export PYODIDE_XBUILDENV_PATH=${PYODIDE_XBUILDENV_PATH:-${WORK}/xbuildenv}

if [ ! -x "${WORK}/.venv-build/bin/pyodide" ]; then
  uv venv --quiet -p 3.14 "${WORK}/.venv-build"
  uv pip install --quiet -p "${WORK}/.venv-build" "pyodide-build==${PYODIDE_BUILD_VERSION}"
fi
pyodide=${WORK}/.venv-build/bin/pyodide

# The cross-build environment, by URL: without one, pyodide-build looks the
# version up on pyodide.github.io, which some networks refuse.
release=https://github.com/pyodide/pyodide/releases/download/${PYODIDE_VERSION}
if ! "${pyodide}" xbuildenv versions 2>/dev/null \
    | grep -q -e "${PYODIDE_VERSION}" -e "${PYODIDE_VERSION//./_}"; then
  "${pyodide}" xbuildenv install --url "${release}/xbuildenv-${PYODIDE_VERSION}.tar.bz2"
fi
emsdk_dir=$("${pyodide}" config get emsdk_dir)
if [ ! -f "${emsdk_dir}/emsdk_env.sh" ]; then
  if [ -n "${PYODIDE_EMSDK_DIR:-}" ]; then
    mkdir -p "$(dirname "${emsdk_dir}")"
    ln -sfn "${PYODIDE_EMSDK_DIR}" "${emsdk_dir}"
  else
    "${pyodide}" xbuildenv install-emscripten
  fi
fi
# shellcheck disable=SC1091
source "${emsdk_dir}/emsdk_env.sh" >/dev/null 2>&1

if ! rustup target list --installed --toolchain "${RUST_TOOLCHAIN}" 2>/dev/null \
    | grep -q wasm32-unknown-emscripten; then
  rustup toolchain install "${RUST_TOOLCHAIN}" --profile minimal \
    --target wasm32-unknown-emscripten
fi
export RUSTUP_TOOLCHAIN=${RUST_TOOLCHAIN}

cd "${project}"
# Rerun, rewritten for Emscripten, patched in for this build only.
# The patch rewrites Cargo.lock's entries for them: put it back after.
# A .cargo/config.toml the project already has is kept: the table is written
# after its contents, and the file is put back as it was.
cp Cargo.lock "${WORK}/Cargo.lock.orig"
base=()
if [ -f .cargo/config.toml ]; then
  cp .cargo/config.toml "${WORK}/config.toml.orig"
  base=("${WORK}/config.toml.orig")
fi
restore() {
  cp "${WORK}/Cargo.lock.orig" "${project}/Cargo.lock"
  if [ ${#base[@]} -gt 0 ]; then
    cp "${WORK}/config.toml.orig" "${project}/.cargo/config.toml"
  else
    rm -f "${project}/.cargo/config.toml"
    rmdir "${project}/.cargo" 2>/dev/null || true
  fi
}
trap restore EXIT
mkdir -p .cargo
python3 "${here}/vendor_rerun.py" "${WORK}/vendor" .cargo/config.toml "${base[@]}" >/dev/null

# Pyodide's own flags (a side module), and mio's poll(2) selector and pipe
# waker: Emscripten has neither epoll nor eventfd.
export CARGO_TARGET_WASM32_UNKNOWN_EMSCRIPTEN_RUSTFLAGS="$("${pyodide}" config get rustflags) --cfg mio_unsupported_force_poll_poll --cfg mio_unsupported_force_waker_pipe"
export CARGO_TARGET_DIR=${WORK}/target
"${pyodide}" build -o "${out}"
ls -l "${out}"/autoware_carla_scenario_rerun-*-pyemscripten_*_wasm32.whl
