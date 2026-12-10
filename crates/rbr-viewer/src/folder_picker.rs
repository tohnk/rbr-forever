//! Non-blocking native OS folder picker and clipboard reader (`std::process::Command` only —
//! zero new crate dependencies, zero `unsafe`).
//!
//! - **macOS:** `/usr/bin/osascript` (absolute path for Finder's minimal `PATH`) using bare
//!   StandardAdditions `choose folder` with `tell current application to activate` and `on run argv`
//!   (zero AppleScript string interpolation, zero `Finder`/`System Events` TCC prompt).
//! - **Linux:** `zenity --file-selection --directory` with automatic fallback to `kdialog`.
//! - **Windows:** `powershell.exe -NoProfile -NonInteractive -STA` (`CREATE_NO_WINDOW`) with
//!   `RBR_PICKER_INIT_DIR` env parameter (zero injection) and a `TopMost` owner `Form`.

use std::path::PathBuf;
use std::process::Command;
use std::sync::mpsc;

/// Outcome returned by [`spawn_folder_picker`] on its background worker thread.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum FolderPickerOutcome {
    Selected(PathBuf),
    Cancelled,
    Unavailable(String),
}

/// Normalizes stdout returned by an OS folder picker or clipboard paste into a clean `PathBuf`.
#[must_use]
pub fn normalize_picked_path(raw: &str) -> Option<PathBuf> {
    let first_line = raw.lines().find(|l| !l.trim().is_empty())?;
    let mut s = first_line.trim();
    if s.len() >= 2
        && ((s.starts_with('"') && s.ends_with('"')) || (s.starts_with('\'') && s.ends_with('\'')))
    {
        s = &s[1..s.len() - 1];
    }
    if s.is_empty() {
        return None;
    }
    // Strip trailing `/` from POSIX paths (macOS `POSIX path of` appends `/`), preserving `/`.
    while s.len() > 1 && s.ends_with('/') {
        s = &s[..s.len() - 1];
    }
    Some(PathBuf::from(s))
}

/// Launches the native OS folder picker on a named background thread so the `winit` event loop
/// stays responsive at 60 FPS while the modal OS dialog is open.
#[must_use]
pub fn spawn_folder_picker(initial_dir: Option<PathBuf>) -> mpsc::Receiver<FolderPickerOutcome> {
    let (tx, rx) = mpsc::channel();
    let tx_bg = tx.clone();
    let spawn_res = std::thread::Builder::new()
        .name("rbr-folder-picker".to_string())
        .spawn(move || {
            let outcome = run_native_folder_picker(initial_dir.as_deref());
            let _ = tx_bg.send(outcome);
        });
    if spawn_res.is_err() {
        let _ = tx.send(FolderPickerOutcome::Unavailable(
            "Failed to spawn folder picker thread — type or drag-and-drop folder path".to_string(),
        ));
    }
    rx
}

#[cfg(target_os = "macos")]
fn run_native_folder_picker(initial_dir: Option<&std::path::Path>) -> FolderPickerOutcome {
    let script = concat!(
        "on run argv\n",
        "  tell current application to activate\n",
        "  if (count of argv) > 0 then\n",
        "    set initPath to POSIX file (item 1 of argv)\n",
        "    return POSIX path of (choose folder with prompt \"Select your RallySimFans / Richard Burns Rally folder:\" default location initPath)\n",
        "  else\n",
        "    return POSIX path of (choose folder with prompt \"Select your RallySimFans / Richard Burns Rally folder:\")\n",
        "  end if\n",
        "end run\n",
    );
    let mut cmd = Command::new("/usr/bin/osascript");
    cmd.arg("-e").arg(script);
    if let Some(dir) = initial_dir.filter(|d| d.is_dir()) {
        cmd.arg("--").arg(dir);
    }
    match cmd.output() {
        Ok(out) if out.status.success() => {
            let stdout = String::from_utf8_lossy(&out.stdout);
            match normalize_picked_path(&stdout) {
                Some(path) => FolderPickerOutcome::Selected(path),
                None => FolderPickerOutcome::Cancelled,
            }
        }
        Ok(out) => {
            let stderr = String::from_utf8_lossy(&out.stderr);
            if stderr.contains("-128") || stderr.to_ascii_lowercase().contains("user canceled") {
                FolderPickerOutcome::Cancelled
            } else {
                let msg = stderr.trim();
                FolderPickerOutcome::Unavailable(if msg.is_empty() {
                    "macOS folder picker unavailable — drag folder onto window or paste path"
                        .to_string()
                } else {
                    format!("Picker error: {msg}")
                })
            }
        }
        Err(err) => FolderPickerOutcome::Unavailable(format!(
            "Could not launch /usr/bin/osascript ({err}) — drag folder onto window or paste path"
        )),
    }
}

#[cfg(target_os = "windows")]
fn run_native_folder_picker(initial_dir: Option<&std::path::Path>) -> FolderPickerOutcome {
    use std::os::windows::process::CommandExt;
    const CREATE_NO_WINDOW: u32 = 0x0800_0000;

    let ps_script = concat!(
        "[Console]::OutputEncoding = [System.Text.Encoding]::UTF8; ",
        "Add-Type -AssemblyName System.Windows.Forms; ",
        "$owner = New-Object System.Windows.Forms.Form; ",
        "$owner.TopMost = $true; ",
        "$dlg = New-Object System.Windows.Forms.FolderBrowserDialog; ",
        "$dlg.Description = 'Select your RallySimFans / Richard Burns Rally folder:'; ",
        "$dlg.ShowNewFolderButton = $false; ",
        "if ($env:RBR_PICKER_INIT_DIR -and (Test-Path -LiteralPath $env:RBR_PICKER_INIT_DIR)) { ",
        "  $dlg.SelectedPath = $env:RBR_PICKER_INIT_DIR ",
        "}; ",
        "if ($dlg.ShowDialog($owner) -eq [System.Windows.Forms.DialogResult]::OK) { ",
        "  [Console]::WriteLine($dlg.SelectedPath) ",
        "}; ",
        "$dlg.Dispose(); $owner.Dispose();"
    );

    let mut cmd = Command::new("powershell.exe");
    cmd.creation_flags(CREATE_NO_WINDOW)
        .args(["-NoProfile", "-NonInteractive", "-STA", "-Command", ps_script]);
    if let Some(dir) = initial_dir.filter(|d| d.is_dir()) {
        cmd.env("RBR_PICKER_INIT_DIR", dir);
    } else {
        cmd.env_remove("RBR_PICKER_INIT_DIR");
    }

    match cmd.output() {
        Ok(out) if out.status.success() => {
            let stdout = String::from_utf8_lossy(&out.stdout);
            match normalize_picked_path(&stdout) {
                Some(path) => FolderPickerOutcome::Selected(path),
                None => FolderPickerOutcome::Cancelled,
            }
        }
        Ok(out) => {
            let stderr = String::from_utf8_lossy(&out.stderr);
            FolderPickerOutcome::Unavailable(format!(
                "Windows folder picker error: {}",
                stderr.trim()
            ))
        }
        Err(err) => FolderPickerOutcome::Unavailable(format!(
            "Could not launch PowerShell picker ({err}) — drag folder onto window or paste path"
        )),
    }
}

#[cfg(not(any(target_os = "macos", target_os = "windows")))]
fn run_native_folder_picker(initial_dir: Option<&std::path::Path>) -> FolderPickerOutcome {
    let mut zenity = Command::new("zenity");
    zenity.args([
        "--file-selection",
        "--directory",
        "--title=Select RallySimFans / Richard Burns Rally Folder",
    ]);
    if let Some(dir) = initial_dir.filter(|d| d.is_dir()) {
        let mut s = dir.to_string_lossy().into_owned();
        if !s.ends_with('/') {
            s.push('/');
        }
        zenity.arg(format!("--filename={s}"));
    }
    match zenity.output() {
        Ok(out) if out.status.success() => {
            let stdout = String::from_utf8_lossy(&out.stdout);
            return match normalize_picked_path(&stdout) {
                Some(path) => FolderPickerOutcome::Selected(path),
                None => FolderPickerOutcome::Cancelled,
            };
        }
        Ok(out) if matches!(out.status.code(), Some(1 | 5)) => {
            return FolderPickerOutcome::Cancelled;
        }
        Ok(_) | Err(_) => {}
    }

    let mut kdialog = Command::new("kdialog");
    kdialog.arg("--getexistingdirectory");
    if let Some(dir) = initial_dir.filter(|d| d.is_dir()) {
        kdialog.arg(dir);
    } else if let Some(home) = std::env::var_os("HOME") {
        kdialog.arg(home);
    } else {
        kdialog.arg(".");
    }
    kdialog.args(["--title", "Select RallySimFans / Richard Burns Rally Folder"]);
    match kdialog.output() {
        Ok(out) if out.status.success() => {
            let stdout = String::from_utf8_lossy(&out.stdout);
            match normalize_picked_path(&stdout) {
                Some(path) => FolderPickerOutcome::Selected(path),
                None => FolderPickerOutcome::Cancelled,
            }
        }
        Ok(out) if out.status.code() == Some(1) => FolderPickerOutcome::Cancelled,
        Ok(out) => FolderPickerOutcome::Unavailable(format!(
            "Linux picker failed ({}) — install zenity/kdialog, drag folder, or paste path",
            String::from_utf8_lossy(&out.stderr).trim()
        )),
        Err(_) => FolderPickerOutcome::Unavailable(
            "Install zenity or kdialog for native browse — or drag folder onto window / paste path"
                .to_string(),
        ),
    }
}

/// Reads plain UTF-8 text from the OS clipboard (used by `Cmd+V` / `Ctrl+V` and the `[PASTE]`
/// button in the Setup overlay). Returns `None` if unavailable or empty.
#[must_use]
pub fn read_clipboard_text() -> Option<String> {
    #[cfg(target_os = "macos")]
    {
        let out = Command::new("/usr/bin/pbpaste").output().ok()?;
        if !out.status.success() {
            return None;
        }
        clean_clipboard_line(&String::from_utf8_lossy(&out.stdout))
    }

    #[cfg(target_os = "windows")]
    {
        use std::os::windows::process::CommandExt;
        const CREATE_NO_WINDOW: u32 = 0x0800_0000;
        let out = Command::new("powershell.exe")
            .creation_flags(CREATE_NO_WINDOW)
            .args([
                "-NoProfile",
                "-NonInteractive",
                "-Command",
                "[Console]::OutputEncoding=[System.Text.Encoding]::UTF8; Get-Clipboard -Raw",
            ])
            .output()
            .ok()?;
        if !out.status.success() {
            return None;
        }
        clean_clipboard_line(&String::from_utf8_lossy(&out.stdout))
    }

    #[cfg(not(any(target_os = "macos", target_os = "windows")))]
    {
        for (bin, args) in [
            ("wl-paste", &["--no-newline", "--type", "text/plain"][..]),
            ("xclip", &["-o", "-selection", "clipboard"][..]),
            ("xsel", &["--clipboard", "--output"][..]),
        ] {
            if let Ok(out) = Command::new(bin).args(args).output()
                && out.status.success()
                && let Some(line) = clean_clipboard_line(&String::from_utf8_lossy(&out.stdout))
            {
                return Some(line);
            }
        }
        None
    }
}

fn percent_decode_uri_path(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%'
            && i + 2 < bytes.len()
            && let (Some(hi), Some(lo)) = (
                (bytes[i + 1] as char).to_digit(16),
                (bytes[i + 2] as char).to_digit(16),
            )
        {
            out.push(((hi << 4) | lo) as u8);
            i += 3;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

fn clean_clipboard_line(raw: &str) -> Option<String> {
    let line = raw.lines().find(|l| !l.trim().is_empty())?.trim();
    let stripped = if line.len() >= 2
        && ((line.starts_with('"') && line.ends_with('"'))
            || (line.starts_with('\'') && line.ends_with('\'')))
    {
        &line[1..line.len() - 1]
    } else {
        line
    };
    let decoded = if let Some(rest) = stripped
        .strip_prefix("file://localhost")
        .or_else(|| stripped.strip_prefix("file://"))
    {
        percent_decode_uri_path(rest)
    } else {
        stripped.to_string()
    };
    let trimmed = decoded.trim();
    if trimmed.is_empty()
        || trimmed
            .chars()
            .any(|c| c.is_control() || c == '\u{FFFD}')
    {
        None
    } else {
        Some(trimmed.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn normalize_picked_path_handles_trailing_slash_quotes_and_root() {
        assert_eq!(
            normalize_picked_path("/Volumes/Extreme/rbr fast/out/rbr_game/\n"),
            Some(PathBuf::from("/Volumes/Extreme/rbr fast/out/rbr_game"))
        );
        assert_eq!(normalize_picked_path("/\n"), Some(PathBuf::from("/")));
        assert_eq!(
            normalize_picked_path("  \"C:\\Games\\RBR\" \r\n"),
            Some(PathBuf::from("C:\\Games\\RBR"))
        );
        assert_eq!(normalize_picked_path("   \n\t  "), None);
    }

    #[test]
    fn pre_playtest_ax6_8_clean_clipboard_decodes_file_uri_and_rejects_binary_garbage() {
        assert_eq!(
            clean_clipboard_line("file:///home/user/My%20Games/RallySimFans%20RBR\n"),
            Some("/home/user/My Games/RallySimFans RBR".to_string())
        );
        assert_eq!(
            clean_clipboard_line("file://localhost/mnt/nvme/RBR%201.02"),
            Some("/mnt/nvme/RBR 1.02".to_string())
        );
        assert_eq!(clean_clipboard_line("\u{FFFD}PNG\x00\x01"), None);
        assert_eq!(clean_clipboard_line("/home/user/\x07bad"), None);
    }
}
