//! A friction spring's loop as one compliant row: a knuckle's draft gear or a side buffer, with the steel in series.

use kn_physics::ExternalKind;
use kn_rail::coupler::Draft;

/// Which way a spring can be loaded.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub(super) enum Ways {
    /// Pulled and pushed: a knuckle's draft gear.
    Both,
    /// Pushed only: a side buffer.
    Buff,
}

/// Which line of its loop the spring is on.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Branch {
    /// In the slack: the spring is not loaded, and holds rigid up to its preload.
    #[default]
    Slack,
    /// Closing along the loading line.
    Closing,
    /// Held between the lines, its wedges or rings stuck.
    Sticking,
    /// Opening along the returned line.
    Opening,
}

/// A friction spring behind free slack, in series with the steel that carries it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Gear {
    draft: Draft,
    /// The free travel before it is loaded, each way.
    slack: f64,
    /// The steel in series (a shank, a plunger), whose stiffness alone carries it past the solid stop.
    steel: f64,
    ways: Ways,
    /// The spring's closure, and which way it is loaded: `1` in pull, `−1` in buff, `0` in the slack.
    closure: f64,
    side: f64,
    branch: Branch,
    /// The force along the line over the last step, positive pushing the two ends apart.
    force: f64,
}

/// No force: the row's place kept while a spring is unloadable this way or broken.
pub(super) const IDLE: ExternalKind =
    ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 };

/// Two springs in series.
fn series(a: f64, b: f64) -> f64 {
    if a <= 0.0 || b <= 0.0 { 0.0 } else { a * b / (a + b) }
}

impl Gear {
    /// `draft` behind `slack` each way, in series with steel of stiffness `steel`, loadable `ways`.
    pub(super) fn new(draft: Draft, slack: f64, steel: f64, ways: Ways) -> Self {
        Self { draft, slack: slack.abs(), steel, ways, closure: 0.0, side: 0.0, branch: Branch::Slack, force: 0.0 }
    }

    /// The loading and returned forces at closure `g`, the loading line's slope, and the stroke.
    fn lines(&self, g: f64) -> (f64, f64, f64, f64) {
        let (p, top, stroke) = (self.draft.preload.value(), self.draft.solid.value(), self.draft.stroke.value());
        let slope = if stroke > 0.0 { (top - p) / stroke } else { 0.0 };
        let close = p + slope * g.clamp(0.0, stroke);
        (close, self.draft.returned * close, slope, stroke)
    }

    /// The side the spring is loaded on, separated `x` past its rest and parting at `rate` over a step of `h`: a
    /// buffer's always buff, else the side it was on, else the side the ends will be on as the step ends, `x + rate h`,
    /// the only end of the slack they can reach in it (taken from `x` alone, a pair at rest in a slackless coupler is
    /// on the pull side, and a blow in buff passes a whole step unresisted into the steel).
    fn side_at(&self, x: f64, rate: f64, h: f64) -> f64 {
        let ahead = x + rate * h;
        if self.ways == Ways::Buff {
            -1.0
        } else if self.side != 0.0 {
            self.side
        } else if ahead >= 0.0 {
            1.0
        } else {
            -1.0
        }
    }

    /// The row's kind for a coming step of `h`, the ends separated `x` past rest and parting at `rate`, on the
    /// spring's branch.
    pub(super) fn kind(&self, x: f64, rate: f64, h: f64) -> ExternalKind {
        let s = self.side_at(x, rate, h);
        let (close, open, slope, stroke) = self.lines(self.closure);
        let k = self.steel;
        let returned = self.draft.returned;
        // Past the solid stop both lines are the steel alone.
        let solid = self.closure >= stroke;
        let closing = if solid { k } else { series(slope, k) };
        // Opening, the spring follows its returned line down to its free length and no further: at closure 0 its
        // preload holds it, and the force falls to nothing through the steel. Within a step the line is the chord to
        // that free length, `open / g`, no shallower than the returned line's own slope, and it is aimed at the free
        // length from the pair's whole stretch as it stands, spring and steel together, so the force is nothing just
        // where the pair is back at its slack. Aimed from the returned line's force instead, its end lay inside the
        // slack by the difference between that force and the one the step carried, over the steel, and a parting pair
        // was still pushed a few micrometres into its slack.
        let g = self.closure;
        let opening = if solid || g <= 0.0 { k } else { series((open / g).max(returned * slope), k) };
        // The stretch past the slack and the closure: `F = −k (s x − slack − g)` in pull.
        let stretch = s * x - self.slack - g;
        let (stiffness, position, low, high) = match self.branch {
            Branch::Slack => (k, stretch, 0.0, self.draft.preload.value()),
            Branch::Closing => (closing, close / closing, 0.0, f64::INFINITY),
            Branch::Sticking => (k, self.force.abs() / k, open, close),
            Branch::Opening => (opening, stretch + g, 0.0, close),
        };
        // Written for pull, where the force `−s F` draws the ends together: its bounds turn with it.
        ExternalKind::Compliant {
            stiffness,
            damping: 0.0,
            position: s * position,
            least: if s > 0.0 { -high } else { low },
            most: if s > 0.0 { -low } else { high },
        }
    }

    /// After the step: `force` along the line (positive pushing apart), the ends separated `x` past rest and parting at
    /// `rate`. The closure is the separation less the slack and the steel's stretch; the branch is closing while the
    /// ends move further out of the slack as the step ends, opening if the force slid down the returned line the step
    /// began on, sticking between.
    pub(super) fn read(&mut self, force: f64, x: f64, rate: f64) {
        self.force = force;
        let pull = -force;
        let s = if self.ways == Ways::Buff {
            -1.0
        } else if pull > 0.0 {
            1.0
        } else if pull < 0.0 {
            -1.0
        } else if x >= 0.0 {
            1.0
        } else {
            -1.0
        };
        let carried = pull.abs();
        let g = s * x - self.slack - carried / self.steel;
        let deeper = s * rate > 0.0;
        let preload = self.draft.preload.value();
        // A spring in its slack, or back at its free length, holds rigid until it carries its preload; one with no
        // preload (a buffer) is loaded as soon as it closes.
        let held =
            (self.branch == Branch::Slack && carried < preload) || (g <= 0.0 && (carried <= 0.0 || carried < preload));
        if held {
            (self.closure, self.side, self.branch) = (0.0, 0.0, Branch::Slack);
            if carried > 0.0 && g <= 0.0 {
                self.side = s;
            }
            return;
        }
        // The step's bounds were the lines at the closure it began with: a force at the returned one's slid open.
        let (_, open, _, stroke) = self.lines(self.closure);
        self.closure = g.clamp(0.0, stroke);
        self.side = s;
        self.branch = if deeper {
            Branch::Closing
        } else if carried <= open * (1.0 + 1e-6) {
            Branch::Opening
        } else {
            Branch::Sticking
        };
    }

    /// The force over the last step, positive pushing the ends apart.
    pub(super) const fn force(&self) -> f64 {
        self.force
    }

    /// The spring's closure.
    pub(super) const fn closure(&self) -> f64 {
        self.closure
    }
}
