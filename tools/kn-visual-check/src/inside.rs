//! What the run found from inside (`kn-look-check`): the faults it wrote, and whether building the bench again and
//! again leaves anything behind (CK-7).

use std::path::Path;

use kn_agent::Bench;
use serde::Deserialize;

use crate::film::AGAIN;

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
    let first = counts.len().checked_sub(1 + back).and_then(|i| counts.get(i));
    let (Some(first), Some(last)) = (first, counts.last()) else { return Err("too few pictures counted".into()) };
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
