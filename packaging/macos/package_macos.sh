#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"

SKIP_BUILD=0
TARGET_TRIPLE=""
MAKE_DMG=0
MAKE_ZIP=0
SIGN_IDENTITY="-"
RUN_SMOKE=1
OUT_DIR="$REPO_ROOT/out/dist"

usage() {
    cat <<'EOF'
Usage: packaging/macos/package_macos.sh [options]

Assembles out/dist/RSF-RBR.app (signed, self-contained macOS bundle) with Info.plist,
AppIcon.icns, DejaVu font license, dylib/rpath gate, and cwd=/ smoke tests.

Options:
  --skip-build          Reuse existing release binary instead of running cargo build
  --target <triple>     Cargo target triple (e.g. aarch64-apple-darwin, x86_64-apple-darwin)
  --dmg                 Also package out/dist/RSF-RBR-macos-<arch>.dmg
  --zip                 Also package out/dist/RSF-RBR-macos-<arch>.zip
  --sign <identity>     codesign identity (default: "-" ad-hoc)
  --no-smoke            Skip cwd=/ runtime smoke verification
  --out-dir <dir>       Output directory (default: out/dist)
  -h, --help            Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --skip-build) SKIP_BUILD=1; shift ;;
        --target) TARGET_TRIPLE="${2:?--target requires a value}"; shift 2 ;;
        --dmg) MAKE_DMG=1; shift ;;
        --zip) MAKE_ZIP=1; shift ;;
        --sign) SIGN_IDENTITY="${2:?--sign requires a value}"; shift 2 ;;
        --no-smoke) RUN_SMOKE=0; shift ;;
        --out-dir) OUT_DIR="${2:?--out-dir requires a value}"; shift 2 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "Unknown option: $1" >&2; usage >&2; exit 2 ;;
    esac
done

if [[ "$(uname -s)" != "Darwin" ]]; then
    echo "error: package_macos.sh must run on macOS" >&2
    exit 1
fi

mkdir -p "$OUT_DIR"
OUT_DIR="$(cd "$OUT_DIR" && pwd)"

if [[ "$SKIP_BUILD" -eq 0 ]]; then
    echo "==> Building release rbr-viewer..."
    if [[ -n "$TARGET_TRIPLE" ]]; then
        (cd "$REPO_ROOT" && cargo build --release -p rbr-viewer --target "$TARGET_TRIPLE")
    else
        (cd "$REPO_ROOT" && cargo build --release -p rbr-viewer)
    fi
fi

if [[ -n "$TARGET_TRIPLE" ]]; then
    BIN_SRC="$REPO_ROOT/target/$TARGET_TRIPLE/release/rbr-viewer"
else
    BIN_SRC="$REPO_ROOT/target/release/rbr-viewer"
fi

if [[ ! -x "$BIN_SRC" ]]; then
    echo "error: release binary not found at $BIN_SRC" >&2
    exit 1
fi

APP_VERSION="$(python3 - "$REPO_ROOT/Cargo.toml" <<'PY'
import re, sys
text = open(sys.argv[1], "rb").read().decode("utf-8")
try:
    import tomllib
    print(tomllib.loads(text).get("workspace", {}).get("package", {}).get("version", "0.1.0"))
except ModuleNotFoundError:
    m = re.search(r'(?ms)^\[workspace\.package\][^\[]*?^\s*version\s*=\s*"([^"]+)"', text)
    print(m.group(1) if m else "0.1.0")
PY
)"

MIN_OS="$(otool -l "$BIN_SRC" | awk '/minos /{print $2; exit}')"
MIN_OS="${MIN_OS:-11.0}"
ARCH="$(lipo -archs "$BIN_SRC" 2>/dev/null | tr ' ' '_' || uname -m)"

echo "==> Generating AppIcon.icns..."
ICON_DIR="$OUT_DIR/icons"
python3 -B "$REPO_ROOT/packaging/icons/generate_icons.py" --out-dir "$ICON_DIR" --icns

APP_BUNDLE="$OUT_DIR/RSF-RBR.app"
rm -rf "$APP_BUNDLE"
mkdir -p "$APP_BUNDLE/Contents/MacOS" "$APP_BUNDLE/Contents/Resources"

cp "$BIN_SRC" "$APP_BUNDLE/Contents/MacOS/rbr-viewer"
chmod 0755 "$APP_BUNDLE/Contents/MacOS/rbr-viewer"
cp "$ICON_DIR/AppIcon.icns" "$APP_BUNDLE/Contents/Resources/AppIcon.icns"
cp "$REPO_ROOT/crates/rbr-render/assets/fonts/LicenseDejaVu.txt" \
   "$APP_BUNDLE/Contents/Resources/LicenseDejaVu.txt"
printf 'APPL????' > "$APP_BUNDLE/Contents/PkgInfo"

cat > "$APP_BUNDLE/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleDevelopmentRegion</key>
    <string>en</string>
    <key>CFBundleDisplayName</key>
    <string>RSF-RBR</string>
    <key>CFBundleExecutable</key>
    <string>rbr-viewer</string>
    <key>CFBundleIconFile</key>
    <string>AppIcon</string>
    <key>CFBundleIdentifier</key>
    <string>org.rsf-rbr.viewer</string>
    <key>CFBundleInfoDictionaryVersion</key>
    <string>6.0</string>
    <key>CFBundleName</key>
    <string>RSF-RBR</string>
    <key>CFBundlePackageType</key>
    <string>APPL</string>
    <key>CFBundleShortVersionString</key>
    <string>${APP_VERSION}</string>
    <key>CFBundleVersion</key>
    <string>${APP_VERSION}</string>
    <key>LSApplicationCategoryType</key>
    <string>public.app-category.racing-games</string>
    <key>LSMinimumSystemVersion</key>
    <string>${MIN_OS}</string>
    <key>NSHighResolutionCapable</key>
    <true/>
    <key>NSSupportsAutomaticGraphicsSwitching</key>
    <true/>
    <key>NSPrincipalClass</key>
    <string>NSApplication</string>
    <key>NSAppleEventsUsageDescription</key>
    <string>RSF-RBR opens the native macOS folder picker so you can choose your RallySimFans RBR installation directory.</string>
    <key>NSDesktopFolderUsageDescription</key>
    <string>RSF-RBR reads your RallySimFans RBR game files if stored on your Desktop.</string>
    <key>NSDocumentsFolderUsageDescription</key>
    <string>RSF-RBR reads your RallySimFans RBR game files if stored in Documents.</string>
    <key>NSDownloadsFolderUsageDescription</key>
    <string>RSF-RBR reads your RallySimFans RBR game files if stored in Downloads.</string>
    <key>NSRemovableVolumesUsageDescription</key>
    <string>RSF-RBR reads your RallySimFans RBR game files if stored on an external drive.</string>
</dict>
</plist>
EOF

echo "==> Validating Info.plist..."
plutil -lint "$APP_BUNDLE/Contents/Info.plist"

echo "==> Checking dynamic library self-containment (otool -L / LC_RPATH)..."
BUNDLED_BIN="$APP_BUNDLE/Contents/MacOS/rbr-viewer"
NON_SYSTEM_DYLIBS="$(otool -L "$BUNDLED_BIN" | tail -n +2 | awk '{print $1}' | grep -Ev '^(/System/Library/|/usr/lib/)' || true)"
if [[ -n "$NON_SYSTEM_DYLIBS" ]]; then
    echo "error: non-system dynamic libraries linked into bundle:" >&2
    echo "$NON_SYSTEM_DYLIBS" >&2
    exit 1
fi
if otool -l "$BUNDLED_BIN" | grep -q 'LC_RPATH'; then
    echo "error: unexpected LC_RPATH load command in bundled binary" >&2
    exit 1
fi

echo "==> Signing bundle (identity='$SIGN_IDENTITY')..."
codesign --force --deep --sign "$SIGN_IDENTITY" "$APP_BUNDLE"
codesign --verify --deep --strict --verbose=2 "$APP_BUNDLE"

if [[ "$RUN_SMOKE" -eq 1 ]]; then
    echo "==> Running isolated cwd=/ smoke checks..."
    SMOKE_TMP="$(mktemp -d)"
    trap 'rm -rf "$SMOKE_TMP"' EXIT
    HELP_OUT="$(cd / && RBR_CONFIG_DIR="$SMOKE_TMP/cfg" RBR_SAVES_DIR="$SMOKE_TMP/saves" "$BUNDLED_BIN" --help)"
    if [[ "$HELP_OUT" != *"Usage:"* ]]; then
        echo "error: --help output missing Usage: header" >&2
        exit 1
    fi
    (cd / && RBR_CONFIG_DIR="$SMOKE_TMP/cfg" RBR_SAVES_DIR="$SMOKE_TMP/saves" "$BUNDLED_BIN" --list-inputs >/dev/null)
    (cd / && RBR_CONFIG_DIR="$SMOKE_TMP/cfg" RBR_SAVES_DIR="$SMOKE_TMP/saves" "$BUNDLED_BIN" -psn_0_12345 --list-inputs >/dev/null)
    echo "    cwd=/ smoke checks passed (--help, --list-inputs, -psn_0_12345)."
fi

if [[ "$MAKE_ZIP" -eq 1 ]]; then
    ZIP_OUT="$OUT_DIR/RSF-RBR-macos-${ARCH}.zip"
    rm -f "$ZIP_OUT"
    echo "==> Creating ZIP archive: $ZIP_OUT"
    ditto -c -k --keepParent "$APP_BUNDLE" "$ZIP_OUT"
fi

if [[ "$MAKE_DMG" -eq 1 ]]; then
    DMG_OUT="$OUT_DIR/RSF-RBR-macos-${ARCH}.dmg"
    DMG_STAGE="$(mktemp -d)"
    cp -R "$APP_BUNDLE" "$DMG_STAGE/"
    ln -s /Applications "$DMG_STAGE/Applications"
    rm -f "$DMG_OUT"
    echo "==> Creating DMG image: $DMG_OUT"
    hdiutil create -volname "RSF-RBR" -srcfolder "$DMG_STAGE" -ov -format UDZO "$DMG_OUT"
    rm -rf "$DMG_STAGE"
fi

echo "==> Packaged macOS bundle successfully: $APP_BUNDLE (v${APP_VERSION}, ${ARCH}, minOS ${MIN_OS})"
