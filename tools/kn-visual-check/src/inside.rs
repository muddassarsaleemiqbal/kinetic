//! What the run found from inside (`kn-look-check`): the faults it wrote, and whether building the bench again and
//! again leaves anything behind (CK-7).

use std::io::{Read as _, Seek as _, SeekFrom};
use std::path::{Path, PathBuf};

use kn_agent::Bench;
use serde::Deserialize;

use crate::film::AGAIN;

/// How many pictures the count of what is drawn is taken over: back past the last time the bench was built, with the
/// pictures a slow machine draws beside. A digger's bench draws eleven more things once its first soil flies, twelve
/// pictures on or thirteen, and a count over fewer took that for something left behind.
const FEW: usize = 24;

/// A line of its file, as `kn-look-check` writes it.
#[derive(Deserialize)]
#[serde(rename_all = "snake_case", tag = "is")]
enum Line {
    Fault { check: String, frame: u32, what: String },
    Unsearched { what: String },
    Count { drawn: usize, meshes: usize, paints: usize },
}

/// What was found, a line each, and what was left unchecked.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct Inside {
    /// The faults.
    pub faults: Vec<String>,
    /// What was not looked at, and why.
    pub left: Vec<String>,
}

/// The file read as it grows.
#[derive(Clone, Debug)]
pub struct Book {
    file: PathBuf,
    read: u64,
}

impl Book {
    /// The one at `file`, none of it read.
    #[must_use]
    pub const fn new(file: PathBuf) -> Self {
        Self { file, read: 0 }
    }

    /// The faults written since the last time.
    ///
    /// # Errors
    ///
    /// That it cannot be read.
    pub fn news(&mut self) -> Result<Vec<String>, String> {
        let told = |e: std::io::Error| format!("cannot read {}: {e}", self.file.display());
        let mut file = std::fs::File::open(&self.file).map_err(told)?;
        file.seek(SeekFrom::Start(self.read)).map_err(told)?;
        let mut text = String::new();
        file.read_to_string(&mut text).map_err(told)?;
        // A line still being written waits for the next time.
        let whole = text.rfind('\n').map_or("", |end| text.get(..=end).unwrap_or(""));
        self.read += u64::try_from(whole.len()).unwrap_or(0);
        Ok(whole
            .lines()
            .filter_map(|l| match serde_json::from_str(l) {
                Ok(Line::Fault { check, what, .. }) => Some(format!("{check}: {what}")),
                _ => None,
            })
            .collect())
    }
}

/// The check that must find the fault planted on a bench beside the film, if one must.
fn planted(bench: &Bench) -> Option<&'static str> {
    (bench.plant.as_deref() == Some("boil")).then_some("CK-5")
}

/// Reads the file of a run of `bench`.
///
/// # Errors
///
/// That it is not there or not whole.
pub fn read(file: &Path, bench: &Bench) -> Result<Inside, String> {
    let text = std::fs::read_to_string(file).map_err(|e| format!("cannot read {}: {e}", file.display()))?;
    let lines: Vec<Line> = text
        .lines()
        .map(|l| serde_json::from_str(l).map_err(|e| format!("{}: {e}: {l}", file.display())))
        .collect::<Result<_, _>>()?;
    judge(&lines, planted(bench))
}

fn judge(lines: &[Line], planted: Option<&str>) -> Result<Inside, String> {
    let mut out = Inside::default();
    let mut met = false;
    let mut counts = Vec::new();
    for line in lines {
        match line {
            Line::Fault { check, .. } if Some(check.as_str()) == planted => met = true,
            Line::Fault { check, frame, what } => out.faults.push(format!("{check}, frame {frame}: {what}")),
            Line::Unsearched { what } => out.left.push(what.clone()),
            Line::Count { drawn, meshes, paints } => counts.push([*drawn, *meshes, *paints]),
        }
    }
    if let Some(planted) = planted.filter(|_| !met) {
        out.faults.push(format!("{planted} missed the fault planted here"));
    }
    // The last picture, and the one as long after the bench was first built again as the last is after the last time.
    let (times, between, settled) = AGAIN;
    let back = usize::try_from(times * (between + 2) + settled).unwrap_or(0);
    // The least of those pictures at each: a surface that is changing has its next mesh beside the one it wears, and what
    // a bench makes as it runs comes and goes, while what each building leaves behind is there in all of them.
    let least = |end: usize| {
        let few = counts.get(end.checked_sub(FEW)?..end)?;
        Some([0, 1, 2].map(|n| few.iter().filter_map(|c| c.get(n)).copied().min().unwrap_or(0)))
    };
    let first = counts.len().checked_sub(back).and_then(least);
    let (Some(first), Some(last)) = (first, least(counts.len())) else {
        return Err("too few pictures counted".into());
    };
    for ((what, a), b) in ["drawn meshes", "meshes kept", "paints kept"].iter().zip(first).zip(last) {
        if a != b {
            out.faults.push(format!("CK-7: built again {times} times, {a} {what} became {b}"));
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::{AGAIN, Line, judge};

    fn run(kept: impl Fn(usize) -> usize) -> Vec<Line> {
        (0..200).map(|k| Line::Count { drawn: 7, meshes: kept(k), paints: 3 }).collect()
    }

    #[test]
    fn what_each_building_leaves_behind_is_told_and_a_planted_fault_must_be_found() {
        assert!(judge(&run(|_| 9), None).unwrap().faults.is_empty());
        let leak = judge(&run(|k| 9 + k / 20), None).unwrap().faults;
        assert!(leak.len() == 1 && leak[0].contains("meshes kept"), "{leak:?}");
        assert_eq!(judge(&run(|_| 9), Some("CK-5")).unwrap().faults.len(), 1);
        let mut found = run(|_| 9);
        found.push(Line::Fault { check: "CK-5".into(), frame: 3, what: "two surfaces".into() });
        assert!(judge(&found, Some("CK-5")).unwrap().faults.is_empty());
        assert_eq!(judge(&found, None).unwrap().faults.len(), 1);
        assert!(judge(&run(|_| 9)[..usize::try_from(AGAIN.0).unwrap()], None).is_err());
    }
}
