//! The swing foot's path over the ground between two footfalls (`person-motion-interaction.md` §2.1, step 2).
//!
//! Along the ground the ankle follows a minimum-jerk path (Flash & Hogan, *J. Neurosci.* 5, 1985). Up and down it
//! follows two cubic Hermite halves with level ends, rising from the lift-off height to an apex and falling to the
//! footfall's. The apex is the lowest that keeps the sole a clearance over the ground at three probes along the
//! way, a quarter, half and three quarters through, each probe taking the highest ground the sole passes over
//! between its neighbours: so a stair's nose or a kerb under the swing is cleared, not only the two ends.

use kn_math::{DVec3, det};

use super::plan::{Ground, Sole};

/// How far the sole clears the highest ground under the swing, m (§2.1's `Δh_clear`).
pub const CLEARANCE: f64 = 0.06;
/// The probes along the swing.
const PROBES: [f64; 3] = [0.25, 0.5, 0.75];
/// The spacing of the ground's samples under a probe, m.
const SPACING: f64 = 0.01;
/// The fastest the ankle rises, on average, from lift-off to its apex over the first half of a high step's swing, m/s
/// (estimate, `docs/decisions.md` §468).
pub const RISE_SPEED: f64 = 1.4;
/// The highest face a swing steps up at its cadence's pace, m (estimate, §468): a stair's riser (150–200 mm) is
/// stepped in stride; a truck's access step (up to ISO 2867's 400 mm) is a high step, taken slower.
pub const HIGH_FACE: f64 = 0.25;
/// How far the footfall's level must stand over the lift-off's for the swing to step up onto it, and how far the
/// ground must drop from one sample to the next to count as a face, m (estimate, `docs/decisions.md` §468).
const STEP_UP: f64 = 0.02;
/// Where a tread with no edge near ahead is taken to end, past the footfall, m.
const NO_EDGE: f64 = 2.0;

/// A swing from one ankle place to another.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SwingPath {
    /// The ankle at lift-off.
    pub from: DVec3,
    /// The ankle at the footfall.
    pub to: DVec3,
    /// The ankle's highest point.
    pub apex: f64,
    /// A step up's nose: where, on the ground plane, the last face below the footfall's level stands on the way to it,
    /// that level's height, and the face's height; none when the footfall is not a step up.
    pub nose: Option<(DVec3, f64, f64)>,
    /// A step down's tread; none when the footfall is not a step down.
    pub tread: Option<Tread>,
    /// The ground's rise over its run from the lift-off to the footfall where no face stands between them; zero over
    /// one.
    pub slope: f64,
}

/// The level a step down lands on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tread {
    /// Where, on the ground plane along the way, it begins, under the face the foot comes down.
    pub begins: DVec3,
    /// Where it ends, at the next face; far off when none is near.
    pub ends: DVec3,
    /// The height of the level over that face, m.
    pub above: f64,
}

/// The steepest a slope is walked, rise over run between two samples; steeper it is a face (estimate, `docs/decisions.md` §960).
const STEEPEST: f64 = 0.7;

/// The cubic Hermite rise with level ends, `3t² − 2t³`.
fn rise(t: f64) -> f64 {
    let t = det::clamp(t, 0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// `v` on the ground plane.
fn flat_of(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z)
}

/// A step up's nose on the way from ankle `from` to ankle `to`: walking back from the footfall toward the lift-off, the
/// first face, where the ground drops by more than [`STEP_UP`] from one sample to the next, below the footfall's
/// level, that level and the face's height; none when the footfall stands less than [`STEP_UP`] over the lift-off or the way rises
/// without a face (a slope).
fn nose(from: DVec3, to: DVec3, sole: &Sole, ground: &impl Ground) -> Option<(DVec3, f64, f64)> {
    let level = to.y - sole.ankle.value();
    if level - (from.y - sole.ankle.value()) < STEP_UP {
        return None;
    }
    let (a, b) = (flat_of(from), flat_of(to));
    let n = (b - a).length() / SPACING;
    let mut k = 1.0;
    let mut last = b;
    while k <= n + 1e-9 {
        let p = b + (a - b) * (k / det::max(n, 1.0));
        let (h, above) = (ground.height(p.x, p.z), ground.height(last.x, last.z));
        if above - h > STEP_UP && h < level - STEP_UP {
            return Some((last, level, above - h));
        }
        last = p;
        k += 1.0;
    }
    None
}

/// A step down's tread on the way from ankle `from` to ankle `to`: from the footfall back to the face it comes down, and
/// on to the next one, each a change of more than [`STEP_UP`] from one sample to the next; none when the footfall stands
/// less than [`STEP_UP`] under the lift-off or the way falls without a face (a slope).
fn tread(from: DVec3, to: DVec3, sole: &Sole, ground: &impl Ground) -> Option<Tread> {
    if from.y - to.y < STEP_UP {
        return None;
    }
    let (a, b) = (flat_of(from), flat_of(to));
    let way = (b - a).normalize_or(DVec3::ZERO);
    let edge = |step: DVec3, most: f64| {
        let mut last = b;
        let mut far = SPACING;
        while far <= most {
            let p = b + step * far;
            if (ground.height(p.x, p.z) - ground.height(last.x, last.z)).abs() > STEP_UP {
                return Some(last);
            }
            last = p;
            far += SPACING;
        }
        None
    };
    let begins = edge(-way, (b - a).length())?;
    let above = begins - way * SPACING;
    let ends = edge(way, 2.0 * sole.toe.value()).unwrap_or(b + way * NO_EDGE);
    Some(Tread { begins, ends, above: ground.height(above.x, above.z) })
}

/// The ground's rise over its run from under ankle `from` to under ankle `to` where no face stands between them, however low:
/// nowhere steeper than [`STEEPEST`]; zero over one.
fn slope(from: DVec3, to: DVec3, ground: &impl Ground) -> f64 {
    let (a, b) = (flat_of(from), flat_of(to));
    let run = (b - a).length();
    let n = det::max((run / SPACING).ceil(), 1.0);
    let start = ground.height(a.x, a.z);
    let mut last = start;
    let mut k = 1.0;
    while k <= n {
        let p = a + (b - a) * (k / n);
        let h = ground.height(p.x, p.z);
        if (h - last).abs() > STEEPEST * run / n {
            return 0.0;
        }
        last = h;
        k += 1.0;
    }
    if run > SPACING { (last - start) / run } else { 0.0 }
}

/// The minimum-jerk share at `t`.
fn minimum_jerk(t: f64) -> f64 {
    let t = det::clamp(t, 0.0, 1.0);
    t * t * t * (10.0 - 15.0 * t + 6.0 * t * t)
}

impl SwingPath {
    /// The same swing on ground that has moved meanwhile: `by` where each point of it is now, and `up` how much higher it all is, m.
    #[must_use]
    pub fn moved(&self, by: impl Fn(DVec3) -> DVec3, up: f64) -> Self {
        let on_plane = |p: DVec3| flat_of(by(p));
        Self {
            from: by(self.from),
            to: by(self.to),
            apex: self.apex + up,
            nose: self.nose.map(|(at, level, face)| (on_plane(at), level + up, face)),
            tread: self.tread.map(|t| Tread {
                begins: on_plane(t.begins),
                ends: on_plane(t.ends),
                above: t.above + up,
            }),
            slope: self.slope,
        }
    }

    /// The swing from ankle `from` to ankle `to` facing `heading` (a horizontal unit vector) over `ground`, the sole
    /// clearing it by [`CLEARANCE`] at each probe and the apex at least that over the higher end.
    #[must_use]
    pub fn over(from: DVec3, to: DVec3, heading: DVec3, sole: &Sole, ground: &impl Ground) -> Self {
        let ankle = sole.ankle.value();
        let mut apex = det::max(from.y, to.y) + CLEARANCE;
        let flat = |s: f64| {
            let p = from + (to - from) * minimum_jerk(s);
            DVec3::new(p.x, 0.0, p.z)
        };
        let edges = [0.0, 0.25, 0.5, 0.75, 1.0];
        for (i, s) in PROBES.iter().enumerate() {
            let (Some(&a), Some(&b)) = (edges.get(i), edges.get(i + 2)) else { continue };
            let lo = flat(a) - heading * sole.heel.value();
            let hi = flat(b) + heading * sole.toe.value();
            let n = (hi - lo).length() / SPACING;
            let mut top = f64::NEG_INFINITY;
            let mut k = 0.0;
            while k <= n + 1e-9 {
                let p = lo + (hi - lo) * (k / det::max(n, 1.0));
                top = det::max(top, ground.height(p.x, p.z));
                k += 1.0;
            }
            // The ankle at `s` is `end + (apex − end) w`; it must stand `ankle + CLEARANCE` over `top`.
            let (end, w) = if *s <= 0.5 { (from.y, rise(2.0 * s)) } else { (to.y, rise(2.0 * (1.0 - s))) };
            if w > 0.0 {
                apex = det::max(apex, end + (top + ankle + CLEARANCE - end) / w);
            }
        }
        Self {
            from,
            to,
            apex,
            nose: nose(from, to, sole, ground),
            tread: tread(from, to, sole, ground),
            slope: slope(from, to, ground),
        }
    }

    /// Whether the swing steps up a face higher than [`HIGH_FACE`].
    #[must_use]
    pub fn high(&self) -> bool {
        self.nose.is_some_and(|(_, _, face)| face > HIGH_FACE)
    }

    /// The swing's time, s: `least` (the cadence's), or for a high step long enough that the ankle rises to its apex
    /// in half the swing at no more than [`RISE_SPEED`] on average.
    #[must_use]
    pub fn time(&self, least: f64) -> f64 {
        if self.high() { det::max(least, 2.0 * (self.apex - self.from.y) / RISE_SPEED) } else { least }
    }

    /// How high foot `ankle` (world) must stand to clear the nose on its way: from its toe's coming within `margin` of
    /// the nose until its heel is past it, the ankle at least `margin` over the level as the sole stands; down onto a tread,
    /// over the level the foot leaves until its heel is past the edge; none clear of it.
    #[must_use]
    pub fn over_nose(&self, ankle: DVec3, sole: &Sole, margin: f64) -> Option<f64> {
        let way = flat_of(self.to - self.from).normalize_or(DVec3::X);
        if let Some(tread) = self.tread {
            let past = flat_of(ankle - tread.begins).dot(way) - sole.heel.value();
            return (past < 0.0).then_some(tread.above + sole.ankle.value() + margin);
        }
        let (at, level, _) = self.nose?;
        let along = flat_of(ankle - at).dot(way);
        let under = along + sole.toe.value() + margin >= 0.0 && along - sole.heel.value() < 0.0;
        under.then_some(level + sole.ankle.value() + margin)
    }

    /// Whether foot `ankle` (world) stands over the footfall's level: past a step up's nose, or the edge it comes down
    /// from, by its heel; anywhere when the footfall is on the level it left or on a slope.
    #[must_use]
    pub fn past_nose(&self, ankle: DVec3, sole: &Sole) -> bool {
        let way = flat_of(self.to - self.from).normalize_or(DVec3::X);
        let past = |edge: DVec3| flat_of(ankle - edge).dot(way) - sole.heel.value();
        match self.tread {
            Some(tread) => past(tread.begins) > -SPACING,
            None => self.nose.is_none_or(|(at, _, _)| past(at) >= 0.0),
        }
    }

    /// The ankle at `s` of the way through the swing (0 to 1).
    #[must_use]
    pub fn at(&self, s: f64) -> DVec3 {
        let s = det::clamp(s, 0.0, 1.0);
        let p = self.from + (self.to - self.from) * minimum_jerk(s);
        let y = if s <= 0.5 {
            self.from.y + (self.apex - self.from.y) * rise(2.0 * s)
        } else {
            self.to.y + (self.apex - self.to.y) * rise(2.0 * (1.0 - s))
        };
        DVec3::new(p.x, y, p.z)
    }
}
