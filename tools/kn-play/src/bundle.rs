//! Starts the game as a background app, with no icon in the Dock (owner, 2026-12-10: agent runs never disturb the
//! person at the Mac).
//!
//! macOS gives a process a Dock icon by its activation policy. Bevy does not expose winit's
//! `with_activation_policy`, and winit leaves the policy to the bundle's `Info.plist` when the program runs from an
//! app bundle. So the game is started from a small bundle of its own whose `Info.plist` sets `LSUIElement` (a
//! background app: no Dock icon, no menu bar, never activated), its program a hard link to the game's, so nothing is
//! copied. Where a hard link cannot be made (another volume), the game runs as it is, with its icon.

use std::path::{Path, PathBuf};

const INFO: &str = r#"<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleName</key><string>Kinetic agent run</string>
    <key>CFBundleIdentifier</key><string>game.kinetic.agent</string>
    <key>CFBundleExecutable</key><string>kinetic</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>LSUIElement</key><true/>
    <key>NSHighResolutionCapable</key><true/>
</dict>
</plist>
"#;

/// Where the background bundle goes: beside the game's program, or, when the game is itself inside an app bundle
/// (the owner's build), in the temporary folder, which is on the same volume as `~/Applications`.
fn home_for(game: &Path) -> Option<PathBuf> {
    let dir = game.parent()?;
    let in_app = dir.ancestors().any(|a| a.extension().is_some_and(|e| e == "app"));
    Some(if in_app { std::env::temp_dir().join("kn-play-bundle") } else { dir.join("kn-play-bundle") })
}

/// The program to start for the run on `port`: the game's, hard-linked into a background bundle, or the game's own
/// when that fails. Each port has a bundle of its own, so two runs may start at once.
pub(crate) fn program(game: &str, port: u16) -> PathBuf {
    let original = PathBuf::from(game);
    match link(&original, port) {
        Ok(path) => path,
        Err(e) => {
            eprintln!("kn-play: the game keeps its Dock icon ({e})");
            original
        }
    }
}

fn link(game: &Path, port: u16) -> Result<PathBuf, String> {
    let game = game.canonicalize().map_err(|e| format!("cannot find {}: {e}", game.display()))?;
    let home = home_for(&game).ok_or("the game has no folder")?;
    let contents = home.join(port.to_string()).join("Kinetic agent run.app").join("Contents");
    let macos = contents.join("MacOS");
    std::fs::create_dir_all(&macos).map_err(|e| format!("cannot make {}: {e}", macos.display()))?;
    std::fs::write(contents.join("Info.plist"), INFO).map_err(|e| format!("cannot write Info.plist: {e}"))?;
    let program = macos.join("kinetic");
    // A fresh link each run: a rebuilt game is a new file.
    let _ = std::fs::remove_file(&program);
    std::fs::hard_link(&game, &program).map_err(|e| format!("cannot link {}: {e}", game.display()))?;
    Ok(program)
}
