#!/usr/bin/env bash
# ci-setup.sh — install system packages, pixi, vendored sources, and build.
#
# Safe to rerun: package installs are idempotent, pixi is installed only when
# missing, vcs import skips trees that are already present, and the colcon
# build is incremental.
#
# GitHub Actions runs this, then `pixi run test`. Locally:
#   bash scripts/ci-setup.sh
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"

PIXI_VERSION="0.87.0"
PIXI_HOME="${PIXI_HOME:-$HOME/.pixi}"
BENCHMARK_SHA="834a61fc65e8b7885fcf177f1230ae4b897118fa"
BENCHMARK_DIR="${BENCHMARK_DIR:-${TMPDIR:-/tmp}/sisyphus-google-benchmark}"

log() { printf 'ci-setup.sh: %s\n' "$*"; }
die() { printf 'ci-setup.sh: %s\n' "$*" >&2; exit 1; }

need_cmd() {
  command -v "$1" >/dev/null 2>&1 || die "required command not found: $1"
}

as_root() {
  if [ "$(id -u)" -eq 0 ]; then
    "$@"
  else
    need_cmd sudo
    sudo "$@"
  fi
}

install_system_packages() {
  log "installing system packages"
  export DEBIAN_FRONTEND=noninteractive
  as_root apt-get update -y
  # clang needs libstdc++ headers (cmath); llvm-ar archives the static libs;
  # lld links MuJoCo's -flto=thin bitcode objects that GNU ld cannot.
  as_root apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    clang \
    curl \
    ffmpeg \
    git \
    libosmesa6 \
    libstdc++-14-dev \
    lld \
    llvm \
    pkg-config \
    tar
}

pixi_asset_for_arch() {
  case "$(uname -m)" in
    x86_64) printf '%s\n' "pixi-x86_64-unknown-linux-musl.tar.gz" ;;
    aarch64|arm64) printf '%s\n' "pixi-aarch64-unknown-linux-musl.tar.gz" ;;
    *) die "unsupported architecture: $(uname -m)" ;;
  esac
}

pixi_sha256_for_arch() {
  case "$(uname -m)" in
    x86_64) printf '%s\n' "8b101f60fcd7a3792e5788f92477f9e5d77ab7aa57f30ab25e244fbf7bac6aa7" ;;
    aarch64|arm64) printf '%s\n' "d30d089b12d00802d01cb5c87a5a74b2259feee045b4fef75956249910c08f34" ;;
    *) die "unsupported architecture: $(uname -m)" ;;
  esac
}

install_pixi_if_missing() {
  if command -v pixi >/dev/null 2>&1; then
    log "pixi already on PATH: $(command -v pixi) ($(pixi --version))"
    return
  fi
  if [ -x "$PIXI_HOME/bin/pixi" ]; then
    export PATH="$PIXI_HOME/bin:$PATH"
    log "using existing pixi at $PIXI_HOME/bin/pixi ($(pixi --version))"
    return
  fi

  local asset sha url tmp
  asset="$(pixi_asset_for_arch)"
  sha="$(pixi_sha256_for_arch)"
  url="https://github.com/prefix-dev/pixi/releases/download/v${PIXI_VERSION}/${asset}"
  tmp="$(mktemp -d)"
  log "installing pixi v${PIXI_VERSION} from ${url}"
  curl -fsSL "$url" -o "$tmp/$asset"
  printf '%s  %s\n' "$sha" "$tmp/$asset" | sha256sum -c -
  tar -xzf "$tmp/$asset" -C "$tmp"
  mkdir -p "$PIXI_HOME/bin"
  install -m 0755 "$tmp/pixi" "$PIXI_HOME/bin/pixi"
  rm -rf "$tmp"
  export PATH="$PIXI_HOME/bin:$PATH"
  need_cmd pixi
  log "installed $(pixi --version)"
}

install_pixi_env() {
  log "pixi install --frozen"
  pixi install --frozen
  # Public GitHub runners are disk-tight; the extracted env is what we cache.
  if [ "${GITHUB_ACTIONS:-}" = "true" ]; then
    log "dropping pixi/rattler download cache to free runner disk"
    pixi clean cache || true
    rm -rf "${HOME}/.cache/rattler/cache"
    df -h
  fi
}

vendored_sources_present() {
  [ -f "$ROOT/src/mujoco/CMakeLists.txt" ] &&
    [ -f "$ROOT/src/mujoco_ros2_control/mujoco_ros2_control/CMakeLists.txt" ]
}

import_vendored_sources() {
  if vendored_sources_present; then
    log "vendored sources already present; skipping vcs import"
    return
  fi
  log "importing vendored sources with pixi run vcs"
  pixi run --frozen vcs import --skip-existing --retry 4 src < "$ROOT/robot.repos"
  vendored_sources_present || die "vcs import did not produce src/mujoco and src/mujoco_ros2_control"
}

benchmark_checkout_ready() {
  [ -d "$BENCHMARK_DIR/.git" ] || return 1
  local head
  head="$(git -C "$BENCHMARK_DIR" rev-parse HEAD 2>/dev/null || true)"
  [ "$head" = "$BENCHMARK_SHA" ]
}

fetch_benchmark() {
  if benchmark_checkout_ready; then
    log "google/benchmark already at ${BENCHMARK_SHA}"
    return
  fi
  log "fetching google/benchmark ${BENCHMARK_SHA} into ${BENCHMARK_DIR}"
  if [ ! -d "$BENCHMARK_DIR/.git" ]; then
    rm -rf "$BENCHMARK_DIR"
    git clone --filter=blob:none --no-checkout \
      https://github.com/google/benchmark.git "$BENCHMARK_DIR"
  fi
  # A default clone may not contain this pinned commit; fetch it by SHA.
  git -C "$BENCHMARK_DIR" fetch --depth 1 origin "$BENCHMARK_SHA"
  git -C "$BENCHMARK_DIR" checkout --detach "$BENCHMARK_SHA"
  benchmark_checkout_ready || die "google/benchmark is not at ${BENCHMARK_SHA}"
}

build_workspace() {
  need_cmd clang
  need_cmd clang++
  need_cmd llvm-ar
  need_cmd ld.lld

  export CC=clang
  export CXX=clang++
  export AR=llvm-ar

  log "building workspace with clang and lld"
  # Also hides mujoco_ros2_control_examples, whose configure step downloads
  # upstream assets and has failed CI when that download flakes.
  pixi run --frozen ensure-mujoco-ignore
  # Flags match pixi.toml's `build` task, plus the linker and FetchContent
  # overrides a clean clang/MuJoCo build needs. Extra args cannot be appended
  # after `pixi run build` because that task already ends in `--cmake-args`.
  pixi run --frozen colcon build --symlink-install --cmake-args \
    -DBUILD_TESTING=OFF \
    -DCMAKE_INSTALL_RPATH_USE_LINK_PATH=TRUE \
    -DCMAKE_BUILD_TYPE=Release \
    -DMUJOCO_BUILD_EXAMPLES=OFF \
    -DFETCHCONTENT_SOURCE_DIR_MUJOCO="$ROOT/src/mujoco" \
    -DCMAKE_CXX_FLAGS="-I$ROOT/src/mujoco/simulate" \
    -DCMAKE_C_COMPILER=clang \
    -DCMAKE_CXX_COMPILER=clang++ \
    -DCMAKE_SHARED_LINKER_FLAGS=-fuse-ld=lld \
    -DCMAKE_EXE_LINKER_FLAGS=-fuse-ld=lld \
    -DCMAKE_MODULE_LINKER_FLAGS=-fuse-ld=lld \
    -DFETCHCONTENT_SOURCE_DIR_BENCHMARK="$BENCHMARK_DIR"
}

main() {
  if [ "${GITHUB_ACTIONS:-}" = "true" ]; then
    df -h
  fi
  install_system_packages
  install_pixi_if_missing
  if [ -n "${GITHUB_PATH:-}" ]; then
    printf '%s\n' "$PIXI_HOME/bin" >> "$GITHUB_PATH"
  fi
  install_pixi_env
  import_vendored_sources
  fetch_benchmark
  build_workspace
  log "setup complete"
}

main "$@"
