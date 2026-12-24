//! One run of one scene, in the one form every design's scenes are reported in: its budget lines, what else it
//! measured, its hash, its thread check, and any fault.

use std::fmt::Write as _;

use serde::Serialize;

/// What a budget line measures.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize)]
pub enum Measure {
    /// A time, ms. Over its limit is over budget: reported, and fails the run only under `--strict`.
    Time,
    /// A count of faults (a tree that could not be integrated, a failed solve, an unbalanced ledger). Over its limit
    /// fails the run.
    Faults,
    /// A ratio between two runs (the scene at ×8 over ×1). Over its limit is over budget, as a time.
    Ratio,
}

/// One budget line: what, the value, the limit if it has one.
#[derive(Clone, Debug, PartialEq, Serialize)]
pub struct Line {
    /// What is measured.
    pub what: String,
    /// The value.
    pub value: f64,
    /// The limit, if the design gives one at this scale.
    pub limit: Option<f64>,
    /// What kind of value it is.
    pub measure: Measure,
}

impl Line {
    /// A time against a limit, ms.
    #[must_use]
    pub fn time(what: &str, value: f64, limit: Option<f64>) -> Self {
        Self { what: what.to_owned(), value, limit, measure: Measure::Time }
    }

    /// A count of faults, which must be none.
    #[must_use]
    pub fn faults(what: &str, count: u64) -> Self {
        let value = f64::from(u32::try_from(count).unwrap_or(u32::MAX));
        Self { what: what.to_owned(), value, limit: Some(0.0), measure: Measure::Faults }
    }

    /// A ratio against a limit (the drift of a long run's last stretch from its first, as a fraction).
    #[must_use]
    pub fn ratio(what: &str, value: f64, limit: Option<f64>) -> Self {
        Self { what: what.to_owned(), value, limit, measure: Measure::Ratio }
    }

    /// Whether the value is within its limit (a line with no limit always is).
    #[must_use]
    pub fn pass(&self) -> bool {
        self.limit.is_none_or(|limit| self.value <= limit)
    }
}

/// A state's hash on one thread and on several, which must be the same.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Check {
    /// What was hashed (the scene, or one of its sites).
    pub what: String,
    /// How many threads each hash was taken on, and the hash, hex; `None` where the run could not be made.
    pub hashes: Vec<(usize, Option<String>)>,
}

impl Check {
    /// A check from hashes taken on these thread counts.
    #[must_use]
    pub fn new(what: &str, hashes: &[(usize, Option<u64>)]) -> Self {
        let hashes = hashes.iter().map(|&(t, h)| (t, h.map(|h| format!("{h:016x}")))).collect();
        Self { what: what.to_owned(), hashes }
    }

    /// Whether every hash was taken and all are the same.
    #[must_use]
    pub fn same(&self) -> bool {
        let first = self.hashes.first().and_then(|(_, h)| h.as_ref());
        first.is_some() && self.hashes.iter().all(|(_, h)| h.as_ref() == first)
    }
}

/// A save round trip: the scene saved part way through, read back into a copy, and both stepped on alike.
#[derive(Clone, Debug, PartialEq, Eq, Serialize)]
pub struct Trip {
    /// Bytes saved.
    pub bytes: usize,
    /// The frames run before the save, and after it.
    pub frames: [u32; 2],
    /// The hash when saved, hex.
    pub saved: String,
    /// The hashes of the scene stepped on and of its restored copy stepped on alike, hex.
    pub after: [String; 2],
}

impl Trip {
    /// A trip from its figures.
    #[must_use]
    pub fn new(bytes: usize, frames: [u32; 2], saved: u64, after: [u64; 2]) -> Self {
        Self { bytes, frames, saved: format!("{saved:016x}"), after: after.map(|h| format!("{h:016x}")) }
    }

    /// Whether the restored copy went on bit for bit.
    #[must_use]
    pub fn same(&self) -> bool {
        self.after[0] == self.after[1]
    }
}

/// One scene at one scale, run.
#[derive(Clone, Debug, Default, PartialEq, Serialize)]
pub struct Report {
    /// The design the scene belongs to.
    pub family: &'static str,
    /// The scene's name.
    pub scene: String,
    /// Its scale.
    pub scale: u32,
    /// Frames measured, after `warm` frames run first.
    pub frames: u32,
    /// Frames run before measuring.
    pub warm: u32,
    /// Its budget lines.
    pub lines: Vec<Line>,
    /// What else it measured or what happened in it, as (what, value) in words.
    pub notes: Vec<(String, String)>,
    /// The state's hash at the end, hex, where the scene gives one.
    pub hash: Option<String>,
    /// The budgeted average, ms, which a ×8 run is held to against ×1 (the design's ratio).
    pub average: Option<f64>,
    /// The design's limit on that ratio, if it gives one.
    pub ratio: Option<f64>,
    /// The thread checks, if asked for.
    pub checks: Vec<Check>,
    /// The save round trip, if asked for and the design saves.
    pub trip: Option<Trip>,
    /// Why the run did not finish: the scene could not be built, or it panicked (contained).
    pub fault: Option<String>,
    /// Resident memory at the end, MB.
    pub memory_mb: f64,
    /// The wall clock the run took, s.
    pub wall_s: f64,
}

impl Report {
    /// A report of a run that did not finish.
    #[must_use]
    pub fn failed(family: &'static str, scene: &str, scale: u32, why: String) -> Self {
        Self { family, scene: scene.to_owned(), scale, fault: Some(why), ..Self::default() }
    }

    /// Whether it faulted: it did not finish, a fault line failed, or a thread check differed.
    #[must_use]
    pub fn faulted(&self) -> bool {
        self.fault.is_some()
            || self.lines.iter().any(|l| l.measure == Measure::Faults && !l.pass())
            || self.checks.iter().any(|c| !c.same())
            || self.trip.as_ref().is_some_and(|t| !t.same())
    }

    /// Whether every budget line passes.
    #[must_use]
    pub fn within(&self) -> bool {
        self.lines.iter().all(Line::pass)
    }

    /// The report as text, a few lines.
    #[must_use]
    pub fn text(&self) -> String {
        let mut out = format!(
            "{} x{}, {} frames after {}, {:.1} s, {:.0} MB",
            self.scene, self.scale, self.frames, self.warm, self.wall_s, self.memory_mb
        );
        if let Some(why) = &self.fault {
            let _ = write!(out, "\n  FAULT {why}");
        }
        for l in &self.lines {
            let unit = if l.measure == Measure::Time { " ms" } else { "" };
            let mark = match (l.limit, l.pass()) {
                (None, _) => "     ",
                (Some(_), true) => "pass ",
                (Some(_), false) if l.measure == Measure::Faults => "FAULT",
                (Some(_), false) => "over ",
            };
            let limit = l.limit.map_or_else(String::new, |x| format!("   limit {x:.3}"));
            let _ = write!(out, "\n  {mark} {:<22} {:>10.3}{unit}{limit}", l.what, l.value);
        }
        for (what, value) in &self.notes {
            let _ = write!(out, "\n        {what:<22} {value}");
        }
        if let Some(h) = &self.hash {
            let _ = write!(out, "\n        hash {h}");
        }
        for c in &self.checks {
            let each: Vec<String> = c
                .hashes
                .iter()
                .map(|(t, h)| {
                    format!("{t} thread{} {}", if *t == 1 { "" } else { "s" }, h.as_deref().unwrap_or("none"))
                })
                .collect();
            let verdict = if c.same() { "same" } else { "DIFFER" };
            let _ = write!(out, "\n  {} hash {}: {verdict}", c.what, each.join(", "));
        }
        if let Some(t) = &self.trip {
            let verdict = if t.same() { "bit for bit" } else { "DIFFERS" };
            let _ = write!(
                out,
                "\n  saved after {} frames ({} KB, hash {}), {} more frames: {} and {}, {verdict}",
                t.frames[0],
                t.bytes / 1024,
                t.saved,
                t.frames[1],
                t.after[0],
                t.after[1]
            );
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_fault_line_or_a_differing_check_faults_the_run_and_a_slow_frame_does_not() {
        let mut r = Report { lines: vec![Line::time("average", 2.0, Some(1.0))], ..Report::default() };
        assert!(!r.faulted() && !r.within());
        r.lines.push(Line::faults("faults", 1));
        assert!(r.faulted());
        r.lines.pop();
        r.checks.push(Check::new("scene", &[(1, Some(7)), (10, Some(8))]));
        assert!(r.faulted());
        r.checks = vec![Check::new("scene", &[(1, Some(7)), (10, Some(7))])];
        assert!(!r.faulted());
        r.checks = vec![Check::new("scene", &[(1, None), (10, None)])];
        assert!(r.faulted(), "a check with no hash is not a pass");
        r.checks.clear();
        r.trip = Some(Trip::new(10, [1, 1], 3, [4, 5]));
        assert!(r.faulted(), "a restored copy that parts is a fault");
        r.trip = Some(Trip::new(10, [1, 1], 3, [4, 4]));
        assert!(!r.faulted());
    }
}
