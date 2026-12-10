#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

SKIP_BUILD=0
ARCH="$(uname -m)"
MAKE_TAR=1
RUN_SMOKE=1
OUT_DIR="$REPO_ROOT/out/dist"

usage() {
    cat <<'EOF'
Usage: packaging/linux/package_linux.sh [options]

Assembles out/dist/rsf-rbr-linux-<arch>/ (portable binary, .desktop entry, icons,
install-desktop.sh, DejaVu font license, README.txt) and .tar.gz archive.

Options:
  --skip-build       Reuse target/release/rbr-viewer instead of running cargo build
  --arch <arch>      Architecture label (default: uname -m)
  --no-tar           Skip .tar.gz archive creation
  --no-smoke         Skip cwd=/ smoke tests
  --out-dir <dir>    Output directory (default: out/dist)
  -h, --help         Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --skip-build) SKIP_BUILD=1; shift ;;
        --arch) ARCH="${2:?--arch requires a value}"; shift 2 ;;
        --no-tar) MAKE_TAR=0; shift ;;
        --no-smoke) RUN_SMOKE=0; shift ;;
        --out-dir) OUT_DIR="${2:?--out-dir requires a value}"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

mkdir -p "$OUT_DIR"
OUT_DIR="$(cd "$OUT_DIR" && pwd)"

if [[ "$SKIP_BUILD" -eq 0 ]]; then
    echo "==> Building release rbr-viewer..."
    (cd "$REPO_ROOT" && cargo build --release -p rbr-viewer)
fi

BIN_SRC="$REPO_ROOT/target/release/rbr-viewer"
if [[ ! -x "$BIN_SRC" ]]; then
    echo "error: release binary not found at $BIN_SRC" >&2
    exit 1
fi

ICON_DIR="$OUT_DIR/icons"
echo "==> Generating PNG icons..."
python3 -B "$REPO_ROOT/packaging/icons/generate_icons.py" --out-dir "$ICON_DIR" --png

STAGE_NAME="rsf-rbr-linux-${ARCH}"
STAGE_DIR="$OUT_DIR/$STAGE_NAME"
rm -rf "$STAGE_DIR"
mkdir -p "$STAGE_DIR"

cp "$BIN_SRC" "$STAGE_DIR/rsf-rbr"
chmod 0755 "$STAGE_DIR/rsf-rbr"
cp "$ICON_DIR/rsf-rbr-256.png" "$STAGE_DIR/rsf-rbr.png"
cp "$ICON_DIR/rsf-rbr-512.png" "$STAGE_DIR/rsf-rbr-512.png"
cp "$REPO_ROOT/crates/rbr-render/assets/fonts/LicenseDejaVu.txt" "$STAGE_DIR/LicenseDejaVu.txt"

cat > "$STAGE_DIR/rsf-rbr.desktop" <<'EOF'
[Desktop Entry]
Type=Application
Name=RSF-RBR
Comment=Native RallySimFans Richard Burns Rally Simulator
Exec=rsf-rbr
Icon=rsf-rbr
Terminal=false
Categories=Game;Simulation;
StartupWMClass=rsf-rbr
EOF

cat > "$STAGE_DIR/install-desktop.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

SRC_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BIN_DIR="$HOME/.local/bin"
APP_DIR="$HOME/.local/share/applications"
ICON256_DIR="$HOME/.local/share/icons/hicolor/256x256/apps"
ICON512_DIR="$HOME/.local/share/icons/hicolor/512x512/apps"

if [[ "${1:-}" == "--uninstall" ]]; then
    rm -f "$BIN_DIR/rsf-rbr" \
          "$APP_DIR/rsf-rbr.desktop" \
          "$ICON256_DIR/rsf-rbr.png" \
          "$ICON512_DIR/rsf-rbr.png"
    echo "Uninstalled RSF-RBR from ~/.local."
    exit 0
fi

mkdir -p "$BIN_DIR" "$APP_DIR" "$ICON256_DIR" "$ICON512_DIR"
install -m 0755 "$SRC_DIR/rsf-rbr" "$BIN_DIR/rsf-rbr"
install -m 0644 "$SRC_DIR/rsf-rbr.png" "$ICON256_DIR/rsf-rbr.png"
install -m 0644 "$SRC_DIR/rsf-rbr-512.png" "$ICON512_DIR/rsf-rbr.png"
sed "s|^Exec=.*|Exec=\"$BIN_DIR/rsf-rbr\"|" "$SRC_DIR/rsf-rbr.desktop" > "$APP_DIR/rsf-rbr.desktop"
chmod 0644 "$APP_DIR/rsf-rbr.desktop"
echo "Installed RSF-RBR into $BIN_DIR/rsf-rbr and $APP_DIR/rsf-rbr.desktop"
EOF
chmod 0755 "$STAGE_DIR/install-desktop.sh"

cat > "$STAGE_DIR/README.txt" <<'EOF'
RSF-RBR Native Rally Simulator (Linux Portable Build)
=====================================================

Quick Start:
  1. Run `./rsf-rbr` (no arguments required) to open the Game-Folder Setup screen.
  2. Click "BROWSE...", drag-and-drop your RallySimFans RBR folder onto the window,
     or paste the path (Ctrl+V), then press Enter to launch directly into the menu.
  3. Optional desktop launcher install: run `./install-desktop.sh` (`--uninstall` removes it).

Runtime Prerequisites:
  - Vulkan driver (Fedora: `vulkan-loader` + Mesa/NVIDIA ICD; Debian/Ubuntu: `libvulkan1`)
  - Audio: PipeWire (`pipewire-pulse`) or PulseAudio socket (pure Rust, zero `-devel` deps);
    falls back at runtime to `libasound.so.2` (`alsa-lib` / `libasound2`) if no sound server is running.
  - Input & FFB: native kernel `/dev/input/event*` (`evdev`, zero `libudev` dependency).
  - Optional: `zenity` or `kdialog` for native Browse dialog, and `wl-clipboard` (Wayland) or
    `xclip` (X11) for Ctrl+V path paste (drag-and-drop and manual typing always work)

Config & Saves Paths:
  - Default config: ${XDG_CONFIG_HOME:-~/.config}/rsf-rbr/app_config.ini
  - Default saves:  ${XDG_DATA_HOME:-~/.local/share}/rsf-rbr/saves/
  - Portable mode:  create an empty `portable.txt` next to `rsf-rbr` to store config
                    and saves alongside the executable.
  - Env overrides:  RBR_GAME_ROOT, RBR_SAVES_DIR, RBR_CONFIG_DIR
EOF

if command -v ldd >/dev/null 2>&1; then
    echo "==> Auditing shared libraries with ldd..."
    LDD_OUT="$(ldd "$STAGE_DIR/rsf-rbr" 2>&1 || true)"
    if echo "$LDD_OUT" | grep -q 'not found'; then
        echo "error: unresolved shared library dependencies:" >&2
        echo "$LDD_OUT" >&2
        exit 1
    fi
    if command -v ldconfig >/dev/null 2>&1 && ! ldconfig -p | grep -q 'libvulkan\.so\.1'; then
        echo "warning: libvulkan.so.1 not found in ldconfig cache (required at runtime)" >&2
    fi
    if ! command -v zenity >/dev/null 2>&1 && ! command -v kdialog >/dev/null 2>&1; then
        echo "note: neither zenity nor kdialog found; drag-and-drop and path paste remain available"
    fi
fi

if [[ "$RUN_SMOKE" -eq 1 ]]; then
    echo "==> Running isolated cwd=/ smoke checks..."
    SMOKE_TMP="$(mktemp -d)"
    trap 'rm -rf "$SMOKE_TMP"' EXIT
    HELP_OUT="$(cd / && RBR_CONFIG_DIR="$SMOKE_TMP/cfg" RBR_SAVES_DIR="$SMOKE_TMP/saves" "$STAGE_DIR/rsf-rbr" --help)"
    if [[ "$HELP_OUT" != *"Usage:"* ]]; then
        echo "error: --help output missing Usage: header" >&2
        exit 1
    fi
    (cd / && RBR_CONFIG_DIR="$SMOKE_TMP/cfg" RBR_SAVES_DIR="$SMOKE_TMP/saves" "$STAGE_DIR/rsf-rbr" --list-inputs >/dev/null)
fi

if [[ "$MAKE_TAR" -eq 1 ]]; then
    TAR_OUT="$OUT_DIR/${STAGE_NAME}.tar.gz"
    rm -f "$TAR_OUT"
    echo "==> Creating tarball: $TAR_OUT"
    tar -czf "$TAR_OUT" -C "$OUT_DIR" "$STAGE_NAME"
fi

echo "==> Packaged Linux bundle successfully: $STAGE_DIR"
