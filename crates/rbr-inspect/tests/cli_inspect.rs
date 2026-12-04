//! CLI subprocess integration tests for `rbr-inspect`.

use std::path::PathBuf;
use std::process::Command;

fn bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_rbr-inspect"))
}

fn game_root() -> Option<PathBuf> {
    let p = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../out/rbr_game");
    p.is_dir().then_some(p)
}

#[test]
fn cli_usage_exit_codes_and_error_handling() {
    // --help / -h -> exit 0
    for flag in ["--help", "-h"] {
        let out = Command::new(bin()).arg(flag).output().expect("run help");
        assert!(out.status.success(), "{flag} must exit 0");
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(stdout.contains("Usage:") && stdout.contains("--sweep"));
    }

    // Usage errors -> exit 2
    for args in [
        &[][..],
        &["--sweep"][..],
        &["--unknown-flag"][..],
        &["a.lbs", "--extra"][..],
    ] {
        let out = Command::new(bin()).args(args).output().expect("run bad args");
        assert_eq!(
            out.status.code(),
            Some(2),
            "args {args:?} must return usage exit code 2, got {:?}",
            out.status.code()
        );
    }

    // Missing file and unsupported extensionless file -> exit 1 without stray '.'
    let missing = Command::new(bin())
        .arg("nonexistent_file_12345.lbs")
        .output()
        .expect("run missing");
    assert_eq!(missing.status.code(), Some(1));

    let tmp = std::env::temp_dir().join(format!("rbr_inspect_noext_{}", std::process::id()));
    std::fs::write(&tmp, b"plain").unwrap();
    let no_ext = Command::new(bin()).arg(&tmp).output().expect("run noext");
    let _ = std::fs::remove_file(&tmp);
    assert_eq!(no_ext.status.code(), Some(1));
    let stderr = String::from_utf8_lossy(&no_ext.stderr);
    assert!(
        stderr.contains("no extension") && !stderr.contains("'.'"),
        "expected clean no-extension error, got: {stderr}"
    );
}

#[test]
fn cli_inspects_shipped_assets_btb_archives_and_full_sweep() {
    let Some(root) = game_root() else {
        return;
    };

    // 1. Both exporter-bugged trailing-chunk .sgs files must succeed (`S6-CLI-1`).
    for rel in ["SGS/REDBULL_prize_01.sgs", "SGS/moose_01.sgs"] {
        let p = root.join(rel);
        let out = Command::new(bin()).arg(&p).output().expect("run sgs");
        assert!(
            out.status.success(),
            "rbr-inspect {rel} failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(stdout.contains("SGS (") && stdout.contains("bones"), "got: {stdout}");
    }

    // 2. BTB stage dir, FMOD bank, CHELALIC dat, TrackInfoDat, TextureFilenameMap.dat, .rbr, archive::member
    let checks: &[(&str, &str)] = &[
        ("RX_CONTENT/Tracks/Bareyo", "BTB Stage"),
        ("AudioFMOD/126p_Grp2.bank", "FMOD Bank"),
        ("audio.dat", "CHELALIC DAT"),
        ("trackinfo.dat", "TrackInfoDat"),
        ("Maps/TextureFilenameMap.dat", "TextureFilenameMap DAT"),
        ("SavedGames/pfMULLIGATAWNY.rbr", "mulligatawny=true"),
    ];
    for (rel, needle) in checks {
        let p = root.join(rel);
        if !p.exists() {
            continue;
        }
        let out = Command::new(bin()).arg(&p).output().expect("run asset");
        assert!(
            out.status.success(),
            "rbr-inspect {rel} failed: {}",
            String::from_utf8_lossy(&out.stderr)
        );
        let stdout = String::from_utf8_lossy(&out.stdout);
        assert!(
            stdout.contains(needle),
            "rbr-inspect {rel} expected '{needle}', got: {stdout}"
        );
    }

    // 3. Archive::member inspection (`ghosts.rbz::Ghosts/demo1.rpl` and `rb_13.gho`)
    let ghosts = root.join("ghosts.rbz");
    if ghosts.is_file() {
        for (member, needle) in [("Ghosts/demo1.rpl", "RPL ("), ("Ghosts/rb_13.gho", "GHO (")] {
            let spec = format!("{}::{member}", ghosts.display());
            let out = Command::new(bin()).arg(&spec).output().expect("run member");
            assert!(
                out.status.success(),
                "rbr-inspect {spec} failed: {}",
                String::from_utf8_lossy(&out.stderr)
            );
            let stdout = String::from_utf8_lossy(&out.stdout);
            assert!(stdout.contains(needle), "expected '{needle}', got: {stdout}");
        }
    }

    // 4. `--sweep out/rbr_game` must parse-verify the shipped corpus with 0 failures (`S6-CLI-2`).
    let sweep = Command::new(bin())
        .args(["--sweep", root.to_str().unwrap()])
        .output()
        .expect("run --sweep");
    assert!(
        sweep.status.success(),
        "rbr-inspect --sweep failed:\n{}\n{}",
        String::from_utf8_lossy(&sweep.stdout),
        String::from_utf8_lossy(&sweep.stderr)
    );
    let stdout = String::from_utf8_lossy(&sweep.stdout);
    assert!(
        stdout.contains("GameCatalog:") && stdout.contains("Corpus sweep summary:"),
        "expected sweep summary, got:\n{stdout}"
    );
}
