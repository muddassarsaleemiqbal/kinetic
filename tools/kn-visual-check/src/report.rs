//! What was found, as a page a person can look at: each fault with the frames before, at and after it, cut out.

use std::fmt::Write as _;
use std::path::Path;

use crate::fault::{Area, Fault};
use crate::frame::Frame;
use crate::inside::Inside;

/// The least side of a cut-out, pixels, and the room round the fault.
const LEAST: usize = 160;
const ROOM: usize = 24;

/// One fault, and the pictures of it.
#[derive(Clone, Debug)]
pub struct Shown {
    /// Which clip it is in: `near/glide`, say.
    pub clip: String,
    /// The fault.
    pub fault: Fault,
    /// The cut-outs' names in the report's folder.
    pub pictures: Vec<String>,
}

/// What came of one bench.
#[derive(Clone, Debug, Default)]
pub struct Outcome {
    /// Its lab and name.
    pub bench: String,
    /// The fault planted there, if one is.
    pub plant: Option<String>,
    /// The worst faults, worst first.
    pub shown: Vec<Shown>,
    /// How many there are in all.
    pub found: usize,
    /// What was found from inside the run.
    pub inside: Inside,
    /// Why it could not be filmed, if it could not.
    pub error: Option<String>,
}

impl Outcome {
    /// Whether the bench is as it should be: clean, or its planted fault found and nothing else.
    #[must_use]
    pub fn right(&self) -> bool {
        let mut kinds = self.shown.iter().map(|s| s.fault.kind.name());
        self.error.is_none()
            && self.inside.faults.is_empty()
            && match &self.plant {
                None => self.found == 0,
                Some(plant) => self.found > 0 && kinds.all(|k| k == plant),
            }
    }

    /// One line about it.
    #[must_use]
    pub fn line(&self) -> String {
        let mark = if self.right() { "ok   " } else { "FAULT" };
        let mut out = format!("{mark} {}", self.bench);
        if let Some(e) = &self.error {
            let _ = write!(out, ": {e}");
        } else if let Some(plant) = &self.plant {
            let kinds: Vec<&str> = self.shown.iter().map(|s| s.fault.kind.name()).collect();
            let _ = write!(
                out,
                ": planted {plant}, found {}",
                if kinds.is_empty() { "nothing".into() } else { kinds.join(", ") }
            );
        } else if self.found > 0 {
            let worst = self.shown.first().map(|s| describe(&s.clip, &s.fault)).unwrap_or_default();
            let _ = write!(out, ": {} found; worst: {worst}", self.found);
        }
        if let Some(first) = self.inside.faults.first() {
            let _ = write!(out, "; {} from inside: {first}", self.inside.faults.len());
        }
        if let Some(first) = self.inside.left.first() {
            let _ = write!(out, "; not searched: {first}");
        }
        out
    }
}

/// A fault in words.
#[must_use]
pub fn describe(clip: &str, f: &Fault) -> String {
    let [l, t, r, b] = f.area;
    format!(
        "{} in {clip} at frame {} ({} frames), {} pixels in {l},{t} to {r},{b}, up to {} levels",
        f.kind.name(),
        f.frame,
        f.frames,
        f.pixels,
        f.levels
    )
}

/// The part of `frame` round `area`.
#[must_use]
pub fn cut(frame: &Frame, area: Area) -> Frame {
    let [l, t, r, b] = area;
    let span = |from: usize, to: usize, most: usize| {
        let side = (to - from + 2 * ROOM).max(LEAST).min(most);
        let start = (from + to).saturating_sub(side) / 2;
        (start.min(most - side), side)
    };
    let ((x, w), (y, h)) = (span(l, r, frame.size.0), span(t, b, frame.size.1));
    let pixels = (y..y + h).flat_map(|y| (x..x + w).filter_map(move |x| frame.at(x, y))).collect();
    Frame { size: (w, h), pixels }
}

/// Writes the page of `outcomes` in `folder`, the benches with faults first.
///
/// # Errors
///
/// Why it could not be written.
pub fn write(folder: &Path, stamp: &str, outcomes: &[Outcome]) -> Result<(), String> {
    let wrong = outcomes.iter().filter(|o| !o.right()).count();
    let mut page = format!(
        "<!doctype html><meta charset=utf-8><title>Flicker</title><style>body{{font:15px system-ui;margin:2em;\
         background:#16181c;color:#e8e8e4}}img{{image-rendering:pixelated;min-width:240px;margin:4px;border:1px solid \
         #444}}h2{{margin-top:2em}}.ok{{color:#8c8}}.bad{{color:#f88}}</style><h1>{} benches, {wrong} with \
         faults</h1><p>{stamp}</p>",
        outcomes.len()
    );
    let (bad, good): (Vec<_>, Vec<_>) = outcomes.iter().partition(|o| !o.right() || o.plant.is_some());
    for o in bad {
        let class = if o.right() { "ok" } else { "bad" };
        let _ = write!(page, "<h2 class={class}>{}</h2>", o.line());
        for line in o.inside.faults.iter().chain(&o.inside.left) {
            let _ = write!(page, "<p>{line}</p>");
        }
        for s in &o.shown {
            let _ = write!(page, "<p>{}<br>", describe(&s.clip, &s.fault));
            for p in &s.pictures {
                let _ = write!(page, "<img src=\"{p}\">");
            }
            page.push_str("</p>");
        }
    }
    page.push_str("<h2 class=ok>Clean</h2><p>");
    page.push_str(&good.iter().map(|o| o.bench.as_str()).collect::<Vec<_>>().join(", "));
    page.push_str("</p>");
    let path = folder.join("index.html");
    std::fs::write(&path, page).map_err(|e| format!("cannot write {}: {e}", path.display()))
}
