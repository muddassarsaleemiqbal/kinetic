//! Runs cases and says how each went, as text and as JSON.

use std::path::Path;

use crate::case::{Case, Reading, Tolerance, Want};
use crate::outside::Answer;

/// How one case went.
#[derive(Clone, Debug)]
pub struct Outcome {
    /// The case.
    pub case: &'static Case,
    /// What the engine read, or why it could not run.
    pub engine: Result<Vec<Reading>, String>,
    /// What each outside tool said.
    pub outside: Vec<Answer>,
}

/// Runs `case`, and its outside tools in `folder` if one is given.
#[must_use]
pub fn run(case: &'static Case, folder: Option<&Path>) -> Outcome {
    let engine = (case.run)();
    let outside = folder.map_or_else(Vec::new, |f| case.outside.iter().map(|o| o.solve(case.id, f)).collect());
    Outcome { case, engine, outside }
}

/// The names an outside answer disagrees on, each with its value.
fn disagreements<'a>(readings: &'a [Reading], answer: &'a Answer) -> Vec<(&'a Reading, f64)> {
    let Answer::Read(values, _) = answer else { return Vec::new() };
    readings.iter().filter_map(|r| values.get(r.name).map(|&v| (r, v))).filter(|(r, v)| !r.agrees(*v)).collect()
}

/// How many of `readings` an answer holds.
fn compared(readings: &[Reading], answer: &Answer) -> usize {
    let Answer::Read(values, _) = answer else { return 0 };
    readings.iter().filter(|r| values.contains_key(r.name)).count()
}

impl Outcome {
    /// Whether every reading is what it must be and no outside tool failed or disagreed. A tool that is not on this
    /// machine does not fail a case; [`Outcome::unchecked`] says it was not asked.
    #[must_use]
    pub fn pass(&self) -> bool {
        let Ok(readings) = &self.engine else { return false };
        readings.iter().all(Reading::pass)
            && self.outside.iter().all(|a| match a {
                Answer::Read(..) => compared(readings, a) > 0 && disagreements(readings, a).is_empty(),
                Answer::NotRun(_) => true,
                Answer::Failed(_) => false,
            })
    }

    /// Whether an outside tool this case has could not be asked.
    #[must_use]
    pub fn unchecked(&self) -> bool {
        self.outside.iter().any(|a| matches!(a, Answer::NotRun(_)))
    }

    /// The outcome as lines of text: a line for the case, one for each reading if `all` or if it missed, and one for
    /// each outside tool.
    #[must_use]
    pub fn text(&self, all: bool) -> String {
        let mark = if self.pass() { "ok  " } else { "FAIL" };
        let mut out = format!("{mark} {:<8} {}\n", self.case.id, self.case.about);
        let readings = match &self.engine {
            Ok(readings) => readings,
            Err(why) => {
                out += &format!("       could not run: {why}\n");
                return out;
            }
        };
        for r in readings.iter().filter(|r| all || !r.pass()) {
            out += &format!("       {}\n", line(r));
        }
        for a in &self.outside {
            out += &match a {
                Answer::Read(_, tool) => {
                    let off = disagreements(readings, a);
                    let count = compared(readings, a);
                    let mut said = format!("       {tool}: {} of {count} readings agree\n", count - off.len());
                    for (r, v) in off {
                        said += &format!("         {} {} here, {v} by {tool}\n", r.name, r.got);
                    }
                    said
                }
                Answer::NotRun(why) => format!("       not compared: {why}\n"),
                Answer::Failed(why) => format!("       comparison failed: {why}\n"),
            };
        }
        if all {
            out += &format!("       source: {}\n", self.case.source);
        }
        out
    }

    /// The outcome as JSON.
    #[must_use]
    pub fn json(&self) -> serde_json::Value {
        let readings = self.engine.as_ref().map(|rs| {
            rs.iter()
                .map(|r| {
                    let outside: Vec<f64> = self
                        .outside
                        .iter()
                        .filter_map(|a| if let Answer::Read(v, _) = a { v.get(r.name).copied() } else { None })
                        .collect();
                    // JSON has no infinity: a device that held reads null, as does an open band's end.
                    let (want, low, high) = match r.want {
                        Want::Near(v, t) => (Some(v), v - t.margin(v), v + t.margin(v)),
                        Want::Within(lo, hi) => (None, lo, hi),
                    };
                    serde_json::json!({
                        "name": r.name, "got": r.got, "want": want, "low": low, "high": high, "unit": r.unit,
                        "pass": r.pass(), "outside": outside,
                    })
                })
                .collect::<Vec<_>>()
        });
        serde_json::json!({
            "id": self.case.id, "about": self.case.about, "source": self.case.source, "pass": self.pass(),
            "readings": readings.as_ref().ok(), "error": self.engine.as_ref().err(),
        })
    }
}

/// A reading in words.
fn line(r: &Reading) -> String {
    let must = match r.want {
        Want::Near(v, Tolerance::Fraction(f)) => format!("{v:.6} within {} %", f * 100.0),
        Want::Near(v, Tolerance::Absolute(a)) => format!("{v:.6} within {a}"),
        Want::Within(lo, hi) => format!("{lo} to {hi}"),
    };
    let mark = if r.pass() { "" } else { "  <-- missed" };
    format!("{:<24} {:>14.6} {:<8} must be {must}{mark}", r.name, r.got, r.unit)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::case::{Tier, near, within};
    use std::collections::BTreeMap;

    static CASE: Case = Case {
        id: "X-01",
        about: "a made-up case",
        source: "none",
        tier: Tier::Ci,
        run: || Ok(vec![near("a", 1.0, 1.001, 0.01, "V"), within("b", f64::INFINITY, 3.0, f64::INFINITY, "s")]),
        outside: &[],
    };

    fn told(outside: Vec<Answer>) -> Outcome {
        Outcome { case: &CASE, engine: (CASE.run)(), outside }
    }

    /// An outside answer off by more than the reading's own tolerance fails the case, as does a tool that failed or that
    /// answered none of its readings; one that is not installed does not, and is counted as not compared.
    #[test]
    fn a_disagreeing_tool_fails_a_case_and_a_missing_one_does_not() {
        let read = |name: &str, v: f64| Answer::Read(BTreeMap::from([(name.to_owned(), v)]), "tool".to_owned());
        assert!(told(vec![read("a", 1.005)]).pass());
        assert!(!told(vec![read("a", 1.05)]).pass());
        assert!(!told(vec![read("other", 1.0)]).pass());
        assert!(!told(vec![Answer::Failed(String::new())]).pass());
        let missing = told(vec![Answer::NotRun(String::new())]);
        assert!(missing.pass() && missing.unchecked());
    }
}
