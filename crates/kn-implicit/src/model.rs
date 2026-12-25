//! What a solver is built from: bodies, joints, ropes and couplings, as plain descriptions.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

/// A body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BodyDesc {
    /// Mass, kg.
    pub mass: f64,
    /// Principal central inertia along the body's own axes, kg m².
    pub inertia: DVec3,
    /// Its centre of mass, world, m.
    pub position: DVec3,
    /// Its orientation.
    pub rotation: DQuat,
    /// Linear velocity, m/s.
    pub velocity: DVec3,
    /// Angular velocity, world, rad/s.
    pub angular_velocity: DVec3,
    /// Its shape, centred on its centre of mass, for contacts with static surfaces.
    pub shape: Shape,
    /// Its Coulomb friction coefficient.
    pub friction: f64,
    /// Collision group (0 = collides with everything; same non-zero group = ignored).
    pub group: u32,
    /// Whether it never moves.
    pub fixed: bool,
    /// Whether it takes part in contacts at all (a machine's own parts may be kept off the ground by others).
    pub collides: bool,
}

/// A joint's kind.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Kind {
    /// No relative motion: merged into one rigid body before the solve.
    Fixed,
    /// Rotation about the joint frame's x axis.
    Hinge,
    /// Translation along the joint frame's x axis.
    Slider,
    /// Free rotation about the anchor.
    Ball,
}

/// A joint: the frames on its two bodies coincide at rest.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JointDesc {
    /// The parent body's index.
    pub parent: usize,
    /// The child body's index.
    pub child: usize,
    /// Its kind.
    pub kind: Kind,
    /// The anchor in the parent's own coordinates (about its centre of mass), m.
    pub anchor_parent: DVec3,
    /// The joint frame in the parent.
    pub frame_parent: DQuat,
    /// The anchor in the child's own coordinates, m.
    pub anchor_child: DVec3,
    /// The joint frame in the child.
    pub frame_child: DQuat,
    /// A spring about the rest position along the free motion (N/m or N m/rad; a ball's per axis).
    pub stiffness: f64,
    /// A damper along the free motion (N s/m or N m s/rad).
    pub damping: f64,
    /// Dry (Coulomb) breakaway friction along the free motion (N for sliders, N m for hinges).
    pub friction: f64,
    /// The free motion's limits (m or rad), hinges and sliders.
    pub limits: Option<[f64; 2]>,
    /// The free coordinate at the start (a hinge's angle may be past a turn), m or rad; not finite to take it as
    /// measured from the frames.
    pub start: f64,
}

/// Where a rope node holds the rope, in its body's frame.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum RopePlace {
    /// Made fast to a point.
    Point(DVec3),
    /// Over a rim: its centre, unit axis and the rope's centreline radius, m.
    Rim {
        /// Its centre.
        centre: DVec3,
        /// Its axis.
        axis: DVec3,
        /// The rope's radius on it.
        radius: f64,
        /// Sliding capstan friction `μ` when the rope slides over a fixed rim (`None` for a turning sheave/drum).
        slip_friction: Option<f64>,
        /// `1.0` or `-1.0`: which way the rope turns about the axis as it travels from its start to its end (as
        /// `kn-rope`'s). An interior rim with a sense leaves the rope's path when the rope lifts off it and takes it
        /// back when a span passes inside it (`rope/path.rs`); `0.0` keeps the rim on the path whatever it wraps.
        sense: f64,
    },
}

/// A rope node: a body and where on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RopeNode {
    /// The body.
    pub body: usize,
    /// Where on it.
    pub place: RopePlace,
    /// Whether the rope has left this rim (an interior rim with a sense): it is not on the rope's path, and the span
    /// arriving on the last node before it runs straight on to the next node the rope lies on.
    pub off: bool,
}

/// A drum's rope, wound in layers across the drum's width, each `d √3 / 2` above the last (as `kn-rope`'s spool): the
/// radius the rope leaves at grows with the rope wound on it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spool {
    /// The rope's centreline radius in the first layer, m.
    pub root: f64,
    /// The drum's width between its flanges, m.
    pub width: f64,
    /// The rope's diameter, m.
    pub diameter: f64,
    /// The rope wound on it, m.
    pub length: f64,
}

impl Spool {
    /// The rope's centreline radius where it leaves: that of the layer holding its last turn (at most 64 layers).
    #[must_use]
    pub fn radius(&self) -> f64 {
        let step = self.diameter * kn_math::det::sqrt(3.0) / 2.0;
        let turns = ((self.width / self.diameter).floor()).max(1.0);
        let mut left = self.length;
        let mut r = self.root;
        for _ in 0..64 {
            let holds = turns * core::f64::consts::TAU * r;
            if left <= holds {
                break;
            }
            left -= holds;
            r += step;
        }
        r
    }
}

/// A rope of straight spans between its nodes, each a one-sided row.
#[derive(Clone, Debug, PartialEq)]
pub struct RopeDesc {
    /// Start, rims, end: every rim it was made over, those it has left among them.
    pub nodes: Vec<RopeNode>,
    /// When it starts on a drum (its first node a rim), the rope wound there: the drum's radius follows it.
    pub spool: Option<Spool>,
    /// Each span's free length, m: a span between each two nodes the rope lies on, one fewer than they.
    pub free: Vec<f64>,
    /// Each span's ends at the start, world (to pick each rim's tangent side).
    pub ends: Vec<(DVec3, DVec3)>,
    /// `E A`, N.
    pub stiffness: f64,
    /// Kelvin-Voigt retardation time, s.
    pub retardation: f64,
    /// Its mass a metre, kg/m: each span's weight hangs half on each of its two end bodies (`rope.rs`).
    pub mass: f64,
}

/// A ratio coupling: `Σ ratio q` held at `rest`.
#[derive(Clone, Debug, PartialEq)]
pub struct CouplingDesc {
    /// (joint index, ratio).
    pub terms: Vec<(usize, f64)>,
    /// The value held.
    pub rest: f64,
}

/// The solver's settings.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// The step, s.
    pub step: f64,
    /// Gravity, m/s².
    pub gravity: DVec3,
    /// A rigid row's compliance, m/N (or rad/(N m)).
    pub compliance: f64,
    /// A rigid row's damping time in steps (SPOOK's `d`).
    pub relax: f64,
    /// A contact's compliance, m/N.
    pub contact_compliance: f64,
    /// Contacts are kept within this distance of a surface, m.
    pub margin: f64,
    /// Most factorisations a tick (the first, then one a change of the active set).
    pub passes: usize,
    /// Whether a pass after the first re-factorises only the columns its changes reach; bit for bit the same as a
    /// full factorisation, only faster.
    pub partial: bool,
    /// Shares the factorisation is split into, which the threads there are take side by side: fewer than two for none. Bit for bit
    /// the same whatever the number, but a solver keeps its numbers in the shares' order, and its save with them: the number is the
    /// model's and not the machine's, so that a save is the same on any (`docs/decisions.md` §1543).
    pub shares: usize,
    /// Whether dynamic cargo merging (P5: resting loose bodies welded into their carrier composite) is enabled.
    pub cargo: bool,
    /// Whether resting loose bodies can sleep and wake on contact.
    pub sleep: bool,
}

/// The step the machines are made for, s: a finer one's rigid rows ease as slowly as its.
const MADE_FOR: f64 = 1.0 / 240.0;

impl Settings {
    /// A rigid row's and a contact's damping time, s: `relax` steps, and never less than that many of 240 a second.
    ///
    /// Rigid rows give a little ([`Settings::compliance`]), and on that give a crane's boom of thirty metres swings at some
    /// nine cycles a second, its root's three meganewton metres turning each joint of it by 3·10⁻⁵ rad. What damps
    /// that swing is this time. Counted in steps alone it made the same crane rock four times as long at 960 steps a
    /// second as at 240 (`docs/decisions.md` §1516): the step decided it.
    #[must_use]
    pub fn eases(&self) -> f64 {
        self.relax * self.step.max(MADE_FOR)
    }
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            step: 1.0 / 240.0,
            gravity: DVec3::new(0.0, -9.806_65, 0.0),
            compliance: 1e-11,
            relax: 2.0,
            contact_compliance: 1e-9,
            margin: 0.01,
            passes: 4,
            partial: true,
            shares: 8,
            cargo: true,
            sleep: true,
        }
    }
}

/// Everything a solver is built from.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Model {
    /// The bodies.
    pub bodies: Vec<BodyDesc>,
    /// The joints.
    pub joints: Vec<JointDesc>,
    /// The ropes.
    pub ropes: Vec<RopeDesc>,
    /// The couplings.
    pub couplings: Vec<CouplingDesc>,
}
