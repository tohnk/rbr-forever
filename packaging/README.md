# RSF-RBR Desktop Packaging Guide

All generated icons, app bundles, disk images, and archives are written strictly under `out/dist/` (git-ignored) so the repository working tree stays clean.

## 1. Zero-Arg Desktop Boot & Configuration

Running `rbr-viewer` (or double-clicking `RSF-RBR.app` / `rsf-rbr` / `rsf-rbr.exe`) resolves your RallySimFans / Richard Burns Rally directory in this order:

1. Explicit CLI positional `<game_root>` (unless `--choose-folder` is passed)
2. `RBR_GAME_ROOT` environment variable
3. Persisted `app_config.ini` (`[Paths] game_root=...`)
4. Adjacent installation folder (`rbr_game/`, `RallySimFans/`, or `RBR/` next to the app, or `./out/rbr_game` during development)
5. Interactive **GUI Game-Folder Setup & Asset Validation screen** (native OS Browse dialog, drag-and-drop onto the window, or `Cmd/Ctrl+V` path paste)

### Default User Directories & Portable Mode

| Platform | Default `app_config.ini` | Default `saves/` |
| --- | --- | --- |
| **macOS** | `~/Library/Application Support/RSF-RBR/app_config.ini` | `~/Library/Application Support/RSF-RBR/saves/` |
| **Linux** | `${XDG_CONFIG_HOME:-~/.config}/rsf-rbr/app_config.ini` | `${XDG_DATA_HOME:-~/.local/share}/rsf-rbr/saves/` |
| **Windows** | `%APPDATA%\RSF-RBR\app_config.ini` | `%APPDATA%\RSF-RBR\saves\` |

- **Portable mode:** place an empty `portable.txt` next to `RSF-RBR.app` (never inside the signed `.app` bundle), `rsf-rbr`, or `rsf-rbr.exe` to keep `app_config.ini` and `saves/` beside the app.
- **Environment overrides:** `RBR_GAME_ROOT`, `RBR_SAVES_DIR`, `RBR_CONFIG_DIR`.
- **Re-selecting folder later:** open `[5] CONTROLS` → **GAME FOLDER** row (`Enter` / click) or pass `--choose-folder`.

---

## 2. Reproducible App Icons

Requires only Python 3 standard library (`iconutil` on macOS for `.icns`):

```bash
python3 packaging/icons/generate_icons.py --out-dir out/dist/icons --all
```

Flags: `--icns` (macOS `AppIcon.icns`), `--png` (`256`/`512`/`1024` PNGs), `--ico` (multi-size Windows `rsf-rbr.ico`), `--all`.

---

## 3. Platform Packaging Commands

### macOS (`RSF-RBR.app`, `.dmg`, `.zip`)

```bash
packaging/macos/package_macos.sh --dmg --zip
```

- Embeds `AppIcon.icns`, `LicenseDejaVu.txt`, and `Info.plist` (HiDPI Retina, Metal graphics switching, and Desktop/Documents/Downloads/Removable Volumes/AppleEvents usage strings).
- Verifies `plutil -lint`, zero non-system dylibs / `LC_RPATH`, strict `codesign --verify --deep --strict`, and isolated `cwd=/` smoke checks (`--help`, `--list-inputs`, `-psn_0_12345 --list-inputs`).
- **Gatekeeper note:** ad-hoc signed builds (`--sign -`, default) run locally and can be opened on other Macs via right-click → Open (or signed with a Developer ID via `--sign "Developer ID Application: ..."`).

### Linux (Portable `.tar.gz` + `.desktop`)

```bash
packaging/linux/package_linux.sh
```

- Stages `out/dist/rsf-rbr-linux-<arch>/` (`rsf-rbr`, `rsf-rbr.desktop`, `rsf-rbr.png`, `rsf-rbr-512.png`, `install-desktop.sh`, `LicenseDejaVu.txt`, `README.txt`) and `out/dist/rsf-rbr-linux-<arch>.tar.gz`.
- Runtime prerequisites: Vulkan driver (`libvulkan1`), PipeWire (`pipewire-pulse`) or PulseAudio socket (with optional runtime `dlopen` `libasound.so.2` ALSA fallback), Linux `evdev` input access (`/dev/input/event*`), and optionally `zenity` or `kdialog` for native browse (drag-and-drop & paste always work). Zero `-devel` / `pkg-config` build dependencies are required to compile.

### Windows (Portable `.zip`)

```powershell
.\packaging\windows\package_windows.ps1
```

- Builds with `--features gui-subsystem` (no console window on double-click; pass `-Console` to keep console attached for CLI workflows, `-Portable` to bundle `portable.txt`).
- Stages `out/dist/rsf-rbr-windows-x64/` (`rsf-rbr.exe`, `rsf-rbr.ico`, `LicenseDejaVu.txt`, `README.txt`) and `out/dist/rsf-rbr-windows-x64.zip`.
