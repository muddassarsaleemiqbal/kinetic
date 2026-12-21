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
    /// How far past its slack's end the spring took its load up, and the ends' separation past rest as the last step
    /// left them ([`Gear::take_up`]).
    late: f64,
    at: f64,
}

/// A preload is nothing to a spring's loading line that rises by this many times it within a step, over one.
const FAINT: f64 = 0.01;

/// A row's kind for a step, and whether a spring carries it that takes no energy from the waves running down a train
/// (`World::average_external_row`; `rail.md` §8, RL-06; issue #129): a draft gear or a buffer on one of its lines, a
/// hook's drawgear. The steel alone, in the slack, between the lines or past the solid stop, is far too stiff for the
/// step to follow, and rings at the step's own rate unless its force is read at the step's end.
#[derive(Clone, Copy, Debug)]
pub(super) struct Set {
    pub(super) kind: ExternalKind,
    pub(super) sprung: bool,
}

/// No force: the row's place kept while a spring is unloadable this way or broken.
pub(super) const IDLE: Set = Set {
    kind: ExternalKind::Compliant { stiffness: 1.0, damping: 0.0, position: 0.0, least: 0.0, most: 0.0 },
    sprung: false,
};

/// Two springs in series.
fn series(a: f64, b: f64) -> f64 {
    if a <= 0.0 || b <= 0.0 { 0.0 } else { a * b / (a + b) }
}

impl Gear {
    /// `draft` behind `slack` each way, in series with steel of stiffness `steel`, loadable `ways`.
    pub(super) fn new(draft: Draft, slack: f64, steel: f64, ways: Ways) -> Self {
        Self {
            draft,
            slack: slack.abs(),
            steel,
            ways,
            closure: 0.0,
            side: 0.0,
            branch: Branch::Slack,
            force: 0.0,
            late: 0.0,
            at: 0.0,
        }
    }

    /// The loading and returned forces at closure `g`, the loading line's slope, and the stroke.
    fn lines(&self, g: f64) -> (f64, f64, f64, f64) {
        let (p, top, stroke) = (self.draft.preload.value(), self.draft.solid.value(), self.draft.stroke.value());
        let slope = if stroke > 0.0 { (top - p) / stroke } else { 0.0 };
        let close = p + slope * g.clamp(0.0, stroke);
        (close, self.draft.returned * close, slope, stroke)
    }

    /// The closure of a spring that leaves its slack in a step that moved its ends `travel` further out against `carried`,
    /// standing `out` past its slack: the one whose loading line has taken that step's work,
    /// `p g + ½ k g² = carried × travel`, no more than the ends stand out by from where the step began. Within that step
    /// the row held at most the preload, so read from where the ends stand, a spring struck at 1 m/s had closed up to 4 mm
    /// for that alone, and gave back work it had never taken: 2 % at the head of a struck string, 6 % at its tail (issue
    /// #129). The rest of the travel stands as slack taken up late (`late`), until the spring is free again.
    fn take_up(&self, carried: f64, travel: f64, out: f64) -> f64 {
        let (p, _, slope, stroke) = self.lines(0.0);
        let (work, from) = (carried * travel.max(0.0), out.max(travel).max(0.0));
        let g = if slope > 0.0 { (libm::sqrt(p * p + 2.0 * slope * work) - p) / slope } else { work / p.max(1.0) };
        g.min(from).min(stroke)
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
    pub(super) fn kind(&mut self, x: f64, rate: f64, h: f64) -> Set {
        let s = self.side_at(x, rate, h);
        let (close, open, slope, stroke) = self.lines(self.closure);
        // With no preload to speak of (a buffer), its loading line runs on from nothing, and it leaves its slack on that
        // line within the step; behind a preload it is first the steel's (`take_up`).
        let entering = self.branch == Branch::Slack && self.late <= 0.0 && close <= FAINT * slope * rate.abs() * h;
        if entering {
            (self.branch, self.side) = (Branch::Closing, s);
        }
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
        let stretch = s * x - self.slack - self.late - g;
        let (stiffness, position, low, high) = match self.branch {
            Branch::Slack => (k, stretch, 0.0, self.draft.preload.value()),
            Branch::Closing if entering => (closing, close / closing + stretch - close / k, 0.0, f64::INFINITY),
            Branch::Closing => (closing, close / closing, 0.0, f64::INFINITY),
            Branch::Sticking => (k, self.force.abs() / k, open, close),
            Branch::Opening => (opening, stretch + g, 0.0, close),
        };
        // Written for pull, where the force `−s F` draws the ends together: its bounds turn with it.
        let kind = ExternalKind::Compliant {
            stiffness,
            damping: 0.0,
            position: s * position,
            least: if s > 0.0 { -high } else { low },
            most: if s > 0.0 { -low } else { high },
        };
        Set { kind, sprung: stiffness < k }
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
        let travel = s * (x - self.at);
        self.at = x;
        let out = s * x - self.slack - carried / self.steel;
        let g = out - self.late;
        let deeper = s * rate > 0.0;
        let preload = self.draft.preload.value();
        // A spring in its slack, or back at its free length, holds rigid until it carries its preload; one with no
        // preload (a buffer) is loaded as soon as it closes.
        let held =
            (self.branch == Branch::Slack && carried < preload) || (g <= 0.0 && (carried <= 0.0 || carried < preload));
        if held {
            (self.closure, self.side, self.branch) = (0.0, 0.0, Branch::Slack);
            // Slack taken up late is given back as the ends come back through it.
            self.late = self.late.min(out.max(0.0)).max(0.0);
            if carried > 0.0 && g <= 0.0 {
                self.side = s;
            }
            return;
        }
        // The step's bounds were the lines at the closure it began with: a force at the returned one's slid open.
        let (_, open, _, stroke) = self.lines(self.closure);
        let g = if self.branch == Branch::Slack { self.take_up(carried, travel, g) } else { g };
        if self.branch == Branch::Slack {
            self.late = out - g;
        }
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
