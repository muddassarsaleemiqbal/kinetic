//! C3's track: a level approach, a ladder of six turnouts and a run-out onto a 1.5 % grade, at standard gauge.
//!
//! Each turnout's toe is the end of the main line before it; its straight route goes on along the main line for 50 m
//! to the next, and its diverging route curves off at 190 m radius for 30 m (a 1:9 turnout's lead, as `rail.md` §6.2
//! lays one) and runs straight into a siding. Every turnout is set for the straight route: a 1:9 turnout's 190 m curve
//! at 60 km/h would ask 1.46 m/s² of lateral acceleration with no cant to meet it, and `rail.md`'s RL-06 takes such a
//! route at 40 km/h (0.65 m/s²), so C3, at 60 km/h, runs through on the straight.
//!
//! The run-out falls from level into its grade over a vertical curve 300 m long, 20 km in radius, so the train meets
//! no kink: its vertical acceleration over the crest at 60 km/h is 0.014 m/s².

use kn_align::{Grade, Piece, Plan, Pose, Profile};
use kn_rail_network::{Edge, EdgeEnd, EdgeId, End, Network};
use kn_units::{Meters, Radians, RadiansPerMeter};

use super::profile::FLANGEWAY;

/// The approach's length for a train it holds; a longer one's is as long as it, and its run-out longer by as much.
pub const APPROACH: f64 = 700.0;
/// How far a train stands clear of the approach's ends.
pub const CLEAR: f64 = 12.0;
/// The main line between two turnouts' toes.
const BETWEEN: f64 = 50.0;
/// The turnouts.
pub const TURNOUTS: u32 = 6;
/// The run-out's length.
const RUNOUT: f64 = 2_500.0;
/// Where the run-out's vertical curve ends and its grade begins, along it.
pub const CREST: f64 = 300.0;
/// The run-out's grade (falling).
pub const GRADE: f64 = -0.015;
/// Standard gauge.
const GAUGE: f64 = 1.435;

/// The track: its network, the approach where the train starts and the run-out where it stops.
pub struct Yard {
    /// The network.
    pub network: Network,
    /// The approach.
    pub approach: EdgeId,
    /// The approach's length.
    pub before: Meters,
    /// The run-out.
    pub runout: EdgeId,
    /// The main line between the turnouts.
    ladder: Vec<EdgeId>,
}

fn m(v: f64) -> Meters {
    Meters::new(v)
}

/// A level edge from `x` along the world's `x` axis, `pieces` long.
fn level(network: &mut Network, (x, z): (f64, f64), pieces: &[Piece]) -> Option<EdgeId> {
    let plan = Plan::new(Pose { x: m(x), z: m(z), heading: Radians::new(0.0) }, pieces)?;
    Some(network.add(Edge::level(plan, m(0.0), 0.0, m(GAUGE))?))
}

fn at(edge: EdgeId, end: End) -> EdgeEnd {
    EdgeEnd { edge, end }
}

impl Yard {
    /// The yard for a train `train` long. `None` if an edge cannot be laid.
    #[must_use]
    pub fn new(train: Meters) -> Option<Self> {
        let length = APPROACH.max(train.value() + 2.0 * CLEAR);
        let falls = RUNOUT - CREST + length - APPROACH;
        let mut network = Network::new();
        let line = |length: f64| Piece::Line { length: m(length) };
        let approach = level(&mut network, (0.0, 0.0), &[line(length)])?;
        let (mut before, mut x, mut ladder) = (approach, length, Vec::new());
        for _ in 0..TURNOUTS {
            let main = level(&mut network, (x, 0.0), &[line(BETWEEN)])?;
            let lead = Piece::Arc { length: m(30.0), curvature: RadiansPerMeter::new(1.0 / 190.0) };
            let siding = level(&mut network, (x, 0.0), &[lead, line(70.0)])?;
            let switch = network.turnout(at(before, End::Finish), at(main, End::Start), at(siding, End::Start));
            if !network.frog(switch, m(FLANGEWAY)) {
                return None;
            }
            network.buffer(at(siding, End::Finish));
            ladder.push(main);
            (before, x) = (main, x + BETWEEN);
        }
        let plan = Plan::new(Pose { x: m(x), z: m(0.0), heading: Radians::new(0.0) }, &[line(CREST + falls)])?;
        let mut edge = Edge::level(plan, m(0.0), 0.0, m(GAUGE))?;
        let pieces = [Grade { length: m(CREST), end: GRADE }, Grade { length: m(falls), end: GRADE }];
        edge.profile = Profile::new(m(0.0), 0.0, &pieces)?;
        let runout = network.add(edge);
        network.join(at(before, End::Finish), at(runout, End::Start));
        network.buffer(at(runout, End::Finish));
        Some(Self { network, approach, before: m(length), runout, ladder })
    }

    /// Whether `edge` is the main line between two turnouts.
    #[must_use]
    pub fn main(&self, edge: EdgeId) -> bool {
        self.ladder.contains(&edge)
    }
}
