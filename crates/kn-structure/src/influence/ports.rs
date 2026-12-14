//! The places a table's loads act at, and how a load is found to act at one.
//!
//! A port is an attachment's place on the frame: a hinge's axle, a drawbar's eye. A load the world reports near it
//! (its joint's anchor, carried through the bodies' poses, differs from the port by rounding and the joint's drift)
//! is taken to act at the port, with the moment its force makes about the port added: the same resultant and the
//! same moment about every point, so the same load on the frame. [`crate::Frame::spread`] then shares it over the
//! nodes around the port, the same nodes every time. Spread where it was reported, a load whose place is a node's
//! own distance from the reach (twice the nearest node's) would take that node or not by rounding: scene I's
//! drawbar eyes stand 0.3 m beyond the chassis's last row and 0.6 m from the row before it.

use kn_math::DVec3;

use crate::Frame;

/// A load at a point in the frame's coordinates (N, N·m).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PointLoad {
    /// Where it acts (m), frame coordinates.
    pub at: DVec3,
    /// Its force (N).
    pub force: DVec3,
    /// Its moment (N·m).
    pub moment: DVec3,
}

/// Ports whose loads along one component share a mode: their common part (weighted by `signs`, defaulting to all `+1`
/// when empty) is one column and each earlier port's difference from `sign * reference` another. This changes the
/// basis only, so every answer is the same; it tightens the screen's bound where the ports carry like or opposing
/// loads (a chassis's axles share its weight, and its front and rear drawbars carry equal and opposite tension).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Common {
    /// The component: 0 to 2 the force's x, y and z, 3 to 5 the moment's.
    pub component: usize,
    /// The ports (indices into the table's), at least two, each once; the last is the reference.
    pub ports: Vec<usize>,
    /// Optional per-port sign (`+1` or `-1`, last `+1`); empty means all `+1`.
    pub signs: Vec<i8>,
}

impl Common {
    /// Equal-sign shared mode across `ports` (e.g., vertical weight shared by four axles).
    #[must_use]
    pub const fn same(component: usize, ports: Vec<usize>) -> Self {
        Self { component, ports, signs: Vec::new() }
    }

    /// Equal-and-opposite shared mode between two ports (`-1` on `a`, `+1` on `b`, e.g., drawbar tension).
    #[must_use]
    pub fn opposed(component: usize, a: usize, b: usize) -> Self {
        Self { component, ports: vec![a, b], signs: vec![-1, 1] }
    }

    /// Sign (`+1.0` or `-1.0`) of entry `idx` in `ports`.
    pub(super) fn sign(&self, idx: usize) -> f64 {
        f64::from(self.signs.get(idx).copied().unwrap_or(1))
    }
}

/// A port: its place, and how near a load must be to act at it.
#[derive(Clone, Copy, Debug)]
pub(super) struct Port {
    pub(super) at: DVec3,
    reach: f64,
}

impl Port {
    /// The port at `at` on `frame`, or `None` if it stands on a node. A load acts at it from within half the
    /// nearest node's distance: nearer the port than any node, and a joint's drift, micrometres, is far inside. Two
    /// ports share no load while each one's reach is under half their distance apart; where a re-split has taken the
    /// nodes near two close ports away, their reaches can overlap, and the first port listed takes a load in both
    /// (the round 18 review, nit 1). The statics are the same either way.
    pub(super) fn new(frame: &Frame, at: DVec3) -> Option<Self> {
        let reach = 0.5 * (frame.node_at(frame.nearest(at)) - at).length();
        (reach > 0.0).then_some(Self { at, reach })
    }

    /// Whether a load at `at` acts at the port.
    pub(super) fn captures(&self, at: DVec3) -> bool {
        (at - self.at).length() < self.reach
    }

    /// `load` moved to the port, with the moment its force makes about it.
    pub(super) fn moved(&self, load: &PointLoad) -> PointLoad {
        PointLoad { at: self.at, force: load.force, moment: load.moment + (load.at - self.at).cross(load.force) }
    }
}
