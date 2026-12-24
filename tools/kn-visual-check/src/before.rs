//! What a run before this one found clean, so that a run that was stopped goes on where it left off (`--on`): films of every bench take hours.
//!
//! A bench that came out clean keeps a note in its folder of the game and the clips it was filmed with. The note goes with the folder as soon as the bench is
//! filmed again, and it counts for nothing once the game is another build or the clips are of other lengths.

use std::path::Path;
use std::time::UNIX_EPOCH;

use crate::film::Lengths;

/// The note's name in a bench's folder.
const NOTE: &str = "clean";

/// What a note says: the game's size and when it was built, and the lengths of its clips.
#[must_use]
pub fn mark(game: &Path, lengths: &Lengths) -> Option<String> {
    let about = std::fs::metadata(game).ok()?;
    let built = about.modified().ok()?.duration_since(UNIX_EPOCH).ok()?.as_nanos();
    Some(format!("{} bytes, {built} ns, {lengths:?}", about.len()))
}

/// Notes in `folder` that its bench is clean.
///
/// # Errors
/// If the note cannot be written.
pub fn note(folder: &Path, mark: &str) -> std::io::Result<()> {
    std::fs::create_dir_all(folder)?;
    std::fs::write(folder.join(NOTE), mark)
}

/// Whether a run before noted the bench of `folder` as clean, with the same `mark`.
#[must_use]
pub fn is_clean(folder: &Path, mark: &str) -> bool {
    std::fs::read_to_string(folder.join(NOTE)).is_ok_and(|said| said == mark)
}

/// How long the rest will take, in words, when `done` of `all` took `seconds`.
#[must_use]
pub fn left(done: u32, all: u32, seconds: f64) -> String {
    let rest = seconds / f64::from(done.max(1)) * f64::from(all.saturating_sub(done)) / 60.0;
    if done >= all {
        "the last".to_owned()
    } else if rest < 90.0 {
        format!("about {rest:.0} min left")
    } else {
        format!("about {:.1} h left", rest / 60.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_clean_bench_is_left_out_until_the_game_or_the_clips_change() {
        let folder = std::env::temp_dir().join(format!("kn-before-{}", std::process::id()));
        std::fs::create_dir_all(&folder).unwrap();
        let game = folder.join("game");
        std::fs::write(&game, "one build").unwrap();
        let (long, short) = (Lengths::default(), Lengths { still: 2, ..Lengths::default() });
        let first = mark(&game, &long).unwrap();
        let bench = folder.join("lab/bench");
        assert!(!is_clean(&bench, &first), "nothing was filmed");
        note(&bench, &first).unwrap();
        assert!(is_clean(&bench, &first));
        assert!(!is_clean(&bench, &mark(&game, &short).unwrap()), "other clips");
        std::fs::write(&game, "another build").unwrap();
        assert!(!is_clean(&bench, &mark(&game, &long).unwrap()), "another game");
        std::fs::remove_dir_all(&folder).unwrap();
    }

    #[test]
    fn the_time_left_goes_by_the_benches_done() {
        assert_eq!(left(10, 40, 600.0), "about 30 min left");
        assert_eq!(left(10, 295, 600.0), "about 4.8 h left");
        assert_eq!(left(3, 3, 60.0), "the last");
    }
}
