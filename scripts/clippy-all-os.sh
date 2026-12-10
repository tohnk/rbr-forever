#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "$0")/.." && pwd)"
cd "$ROOT"

HOST_TRIPLE="$(rustc -vV | tr -d '\r' | awk '/^host: / { print $2 }')"
REQUIRED_TARGETS=(
  "aarch64-apple-darwin"
  "x86_64-unknown-linux-gnu"
  "x86_64-pc-windows-msvc"
)

write_if_changed() {
  local path="$1"
  local content="$2"
  if [[ -f "$path" ]] && [[ "$(cat "$path")" == "$content" ]]; then
    return 0
  fi
  printf '%s\n' "$content" > "$path"
}

ensure_linux_pc_stubs() {
  local dir="$ROOT/out/clippy-linux-pc"
  mkdir -p "$dir"
  write_if_changed "$dir/alsa.pc" "Name: alsa
Description: ALSA stub for metadata-only cross-target clippy
Version: 1.2.10
Libs: -lasound
Cflags:"
  write_if_changed "$dir/libudev.pc" "Name: libudev
Description: libudev stub for metadata-only cross-target clippy
Version: 255
Libs: -ludev
Cflags:"
  printf '%s\n' "$dir"
}

echo "=== Clippy (host: ${HOST_TRIPLE}) ==="
cargo clippy --workspace --all-targets --all-features -- -D warnings
cargo clippy --workspace --lib --bins --all-features -- -D warnings -D unused-crate-dependencies

INSTALLED_TARGETS=""
if command -v rustup >/dev/null 2>&1; then
  INSTALLED_TARGETS="$(rustup target list --installed | tr -d '\r')"
fi

for target in "${REQUIRED_TARGETS[@]}"; do
  if [[ "$target" == "$HOST_TRIPLE" ]]; then
    continue
  fi
  if ! grep -Fqx "$target" <<<"$INSTALLED_TARGETS"; then
    echo "ERROR: required cross-target '${target}' is not installed." >&2
    echo "Install it with: rustup target add ${target}" >&2
    exit 1
  fi

  echo "=== Clippy (cross-target: ${target}) ==="
  if [[ "$target" == *-linux-* && "$HOST_TRIPLE" != *-linux-* ]]; then
    LINUX_PC_DIR="$(ensure_linux_pc_stubs)"
    # `pipewire-sys` invokes `bindgen` against Linux `pipewire-0.3`/`spa-0.2` C headers that
    # cannot be stubbed on non-Linux hosts; `--no-default-features` skips only `cpal/pipewire`
    # while still compiling pure-Rust `cpal/pulseaudio`, `alsa`, and 100% of our Linux Rust code.
    PKG_CONFIG_ALLOW_CROSS=1 \
      PKG_CONFIG_LIBDIR="$LINUX_PC_DIR" \
      PKG_CONFIG_PATH="$LINUX_PC_DIR" \
      cargo clippy --workspace --target "$target" --all-targets --no-default-features --features rbr-viewer/gui-subsystem -- -D warnings
    PKG_CONFIG_ALLOW_CROSS=1 \
      PKG_CONFIG_LIBDIR="$LINUX_PC_DIR" \
      PKG_CONFIG_PATH="$LINUX_PC_DIR" \
      cargo clippy --workspace --target "$target" --lib --bins --no-default-features --features rbr-viewer/gui-subsystem -- -D warnings -D unused-crate-dependencies
  else
    cargo clippy --workspace --target "$target" --all-targets --all-features -- -D warnings
    cargo clippy --workspace --target "$target" --lib --bins --all-features -- -D warnings -D unused-crate-dependencies
  fi
done

echo "clippy-all-os: PASS (0 warnings across macOS, Linux, Windows)"
