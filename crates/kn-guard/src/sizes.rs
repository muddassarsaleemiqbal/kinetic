//! The files' size check (`CLAUDE.md` §5; `docs/roadmap/phase-1-gate.md` W2): no source file is over 800 lines, tests
//! and all, so that one can be read whole.

use std::path::Path;

/// The most lines a file may have.
const MOST: usize = 800;

/// Goes through `dir` and what is in it: the files that are too long, and how many were read.
fn walk(dir: &Path, found: &mut Vec<String>) -> usize {
    let mut files = 0;
    for entry in std::fs::read_dir(dir).into_iter().flatten().flatten() {
        let at = entry.path();
        if at.is_dir() {
            if entry.file_name() != "target" {
                files += walk(&at, found);
            }
        } else if at.extension().is_some_and(|e| e == "rs") {
            files += 1;
            let lines = std::fs::read_to_string(&at).map_or(0, |text| text.lines().count());
            if lines > MOST {
                found.push(format!("{}: {lines} lines", at.display()));
            }
        }
    }
    files
}

#[test]
fn no_file_is_over_800_lines() {
    let root = Path::new(concat!(env!("CARGO_MANIFEST_DIR"), "/../.."));
    let (mut found, mut files) = (Vec::new(), 0);
    for part in ["crates", "apps", "tools"] {
        files += walk(&root.join(part), &mut found);
    }
    assert!(files > 2_000, "only {files} files read");
    assert!(found.is_empty(), "split them along a seam:\n{}", found.join("\n"));
}
