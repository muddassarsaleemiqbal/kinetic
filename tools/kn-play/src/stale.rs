//! Whether the game's program was built before the source it is built from was last changed.
//!
//! A film or a screenshot of a stale game is worse than none: it shows this morning's labs and says nothing about the
//! change in hand. The tools here start the game from `target/debug/kinetic`, which no tool crate depends on, so
//! `cargo build -p kn-visual-check` leaves it as it was. This looks at the times instead of trusting the build.

use std::path::{Path, PathBuf};
use std::time::SystemTime;

/// How much newer a source may be than the build before the build counts as stale, s: a build's own files are written
/// over a second or two.
const GRACE: u64 = 2;

/// The folders of a workspace that hold the game's source.
const SOURCE: [&str; 3] = ["crates", "tools", "apps"];

/// A build older than its source: the source file that is newest and how far ahead of the build it is, s.
pub(crate) struct Stale {
    /// The newest source file, as it is written from the workspace's root.
    pub(crate) newest: PathBuf,
    /// How long after the build it was last changed, s.
    pub(crate) ahead: u64,
}

/// The workspace `game` sits in: the folder that holds its `target` folder. `None` where it is somewhere else.
fn workspace(game: &Path) -> Option<PathBuf> {
    let mut at = game.canonicalize().ok()?;
    while at.pop() {
        if at.file_name().is_some_and(|name| name == "target") {
            at.pop();
            return SOURCE.iter().all(|folder| at.join(folder).is_dir()).then_some(at);
        }
    }
    None
}

/// When a file was last changed. `None` where that cannot be read.
fn changed(at: &Path) -> Option<SystemTime> {
    at.metadata().ok()?.modified().ok()
}

/// The newest source file under `folder` and when it was changed, looking in every folder but `target`.
fn newest(folder: &Path) -> Option<(PathBuf, SystemTime)> {
    let mut out: Option<(PathBuf, SystemTime)> = None;
    let mut look = vec![folder.to_path_buf()];
    while let Some(at) = look.pop() {
        let Ok(entries) = std::fs::read_dir(&at) else { continue };
        for entry in entries.flatten() {
            let path = entry.path();
            let Ok(kind) = entry.file_type() else { continue };
            if kind.is_dir() {
                if path.file_name().is_some_and(|name| name != "target") {
                    look.push(path);
                }
                continue;
            }
            let source =
                path.extension().is_some_and(|e| e == "rs") || path.file_name().is_some_and(|n| n == "Cargo.toml");
            if let (true, Some(when)) = (source, changed(&path))
                && out.as_ref().is_none_or(|(_, newest)| when > *newest)
            {
                out = Some((path, when));
            }
        }
    }
    out
}

/// How far ahead of the build the source is, s, where that is more than the grace; `None` where the build is the newer
/// or no further ahead than the grace.
fn ahead(built: SystemTime, source: SystemTime) -> Option<u64> {
    let ahead = source.duration_since(built).ok()?.as_secs();
    (ahead > GRACE).then_some(ahead)
}

/// Whether `game` was built before the workspace it sits in was last changed. `None` where it is in no workspace, where
/// the times cannot be read, or where the build is the newer.
pub(crate) fn stale(game: &Path) -> Option<Stale> {
    let root = workspace(game)?;
    let built = changed(game)?;
    let (newest, when) = SOURCE.iter().filter_map(|folder| newest(&root.join(folder))).max_by_key(|(_, when)| *when)?;
    let ahead = ahead(built, when)?;
    Some(Stale { newest: newest.strip_prefix(&root).unwrap_or(&newest).to_path_buf(), ahead })
}

#[cfg(test)]
mod tests {
    use std::time::Duration;

    use super::*;

    /// A build is stale only where a source stands more than the grace ahead of it.
    #[test]
    fn a_source_ahead_of_the_build_is_stale() {
        let built = SystemTime::UNIX_EPOCH + Duration::from_secs(1_000);
        assert_eq!(ahead(built, built + Duration::from_secs(600)), Some(600));
        assert_eq!(ahead(built, built + Duration::from_secs(GRACE)), None);
        assert_eq!(ahead(built, built - Duration::from_secs(600)), None, "a build newer than its source is not stale");
    }

    /// The workspace of `<root>/target/debug/kinetic` is `<root>`, and a program somewhere else is in none.
    #[test]
    fn the_workspace_is_the_folder_over_target() {
        let root = std::env::temp_dir().join(format!("kn-play-stale-{}", std::process::id()));
        let game = root.join("target/debug/kinetic");
        for folder in SOURCE {
            std::fs::create_dir_all(root.join(folder)).expect("a folder");
        }
        std::fs::create_dir_all(root.join("target/debug")).expect("a folder");
        std::fs::write(&game, b"not a game").expect("a file");
        let found = workspace(&game).expect("a workspace");
        assert_eq!(found, root.canonicalize().expect("a path"));
        let loose = root.join("kinetic");
        std::fs::write(&loose, b"not a game").expect("a file");
        assert!(workspace(&loose).is_none(), "a program outside a target folder is in no workspace");
        std::fs::remove_dir_all(&root).expect("the folder goes");
    }
}
