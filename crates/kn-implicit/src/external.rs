//! Rows a caller puts to the solver beside its own: a tyre's load and grip, a brake, a clutch, a gear mesh, a
//! differential. Each is one scalar rate `J v` over up to three bodies or joints, and a law that says what impulse it
//! gives at a rate ([`Law`]). They are solved with the machine in the same system, never after it (`rows/external.rs`).

use kn_math::DVec3;

use crate::rows::{Few, Joints, Rows, Unit};
use crate::solver::{Owner, Solver, moving};

/// One side of an external row: what a force of one along the row puts there.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Side {
    /// A body: a force and a moment about its centre of mass, world.
    Body {
        /// The model body.
        body: usize,
        /// The force.
        force: DVec3,
        /// The moment about the body's centre of mass.
        moment: DVec3,
    },
    /// A joint's free motion: an effort along it, on its second body, and the opposite on its first.
    Joint {
        /// The model joint.
        joint: usize,
        /// The effort: `x` for a hinge or a slider, a moment (world) for a ball.
        effort: DVec3,
    },
}

/// What an external row gives over the coming step: the impulse `λ` that meets `J v + soft λ = target` at the step's end,
/// kept within its bounds. A spring, a damper, a held rate and a one-sided stop are all this law.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Law {
    /// How far the rate gives for each unit of impulse; 0 for a rigid row.
    pub soft: f64,
    /// The rate aimed at.
    pub target: f64,
    /// How much of `1 / soft` is a damper's, `h c`: the solver takes it at a mean of the rates the step begins and ends with.
    #[serde(default)]
    pub drag: f64,
    /// A rate more, m/s, that its bodies are moved by and do not keep: what draws an overlap out, or a slipped place back.
    pub push: f64,
    /// The least impulse and the most.
    pub least: f64,
    /// The most.
    pub most: f64,
    /// How much both bounds widen for each unit of rate, whichever way: a friction that changes with its slip.
    pub slope: f64,
    /// Bounds that follow another row's push instead: Coulomb friction.
    pub grip: Option<Grip>,
}

impl Law {
    /// Whether it gives nothing at any rate: its bounds stand at nothing and no rate or push widens them.
    pub(crate) fn holds_nothing(&self) -> bool {
        self.grip.is_none() && self.slope == 0.0 && self.least >= 0.0 && self.most <= 0.0
    }
}

/// Coulomb's law: a row's bounds are `±(hold + mu N)`, `N` the impulse another row gives in the same step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Grip {
    /// The row that presses, by its place in the list; only its push counts.
    pub normal: usize,
    /// The friction coefficient.
    pub mu: f64,
    /// The impulse held whatever presses: cohesion.
    pub hold: f64,
}

/// An external row for the coming step.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct External {
    /// Its sides.
    pub sides: [Option<Side>; 3],
    /// Its law.
    pub law: Law,
    /// The row, by its place in the list, that shares one friction ellipse with it, its semi-axes the two rows' bounds. Each names
    /// the other.
    pub partner: Option<usize>,
    /// How it stood as the last step ended: where this one starts from. A row that gave nothing then stood at a bound.
    pub was: Given,
}

/// What an external row did over the last step.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Given {
    /// The impulse it gave.
    pub impulse: f64,
    /// Its rate `J v` at the step's end.
    pub rate: f64,
    /// Whether it stood at a bound, or its pair on its ellipse.
    pub bound: bool,
}

impl External {
    /// Whether it acts on the same bodies and joints as `other`: then only its numbers changed.
    fn like(&self, other: &Self) -> bool {
        let same = |a: &Option<Side>, b: &Option<Side>| match (a, b) {
            (None, None) => true,
            (Some(Side::Body { body: a, .. }), Some(Side::Body { body: b, .. }))
            | (Some(Side::Joint { joint: a, .. }), Some(Side::Joint { joint: b, .. })) => a == b,
            _ => false,
        };
        self.partner == other.partner && self.sides.iter().zip(&other.sides).all(|(a, b)| same(a, b))
    }
}

impl Solver {
    /// Puts `rows` to the solver for the next step, in place of those before. The factor's pattern is found again only
    /// where other bodies are joined than before: a row on one body adds nothing to it. They change places with the last step's,
    /// which `rows` holds after it.
    pub fn set_externals(&mut self, rows: &mut Vec<External>) {
        let like = rows.len() == self.externals.len() && rows.iter().zip(&self.externals).all(|(a, b)| a.like(b));
        core::mem::swap(&mut self.externals, rows);
        self.given.clear();
        self.given.extend(self.externals.iter().map(|e| e.was));
        if !like {
            self.units = Unit::all(&self.externals);
            self.seat_units();
        }
    }

    /// Seats new units in the system as it stands, or lays it out again where they join other bodies than the last did.
    fn seat_units(&mut self) {
        if !self.laid {
            self.lay_out();
            return;
        }
        let groups = self.unit_groups();
        let first = self.rows.iter().position(|(_, o)| matches!(o, Owner::External(_))).unwrap_or(self.rows.len());
        let had = self.rows.get(first..).unwrap_or(&[]);
        let joins = |r: &Rows| (r.n, r.nb, r.bodies);
        let same = had.len() == groups.len() && had.iter().zip(&groups).all(|((a, _), (b, _))| joins(a) == joins(b));
        let alone = |u: &Unit| u.group.is_none() && u.base.nb > 0;
        let seated = |u: &Unit| u.base.bodies.first().and_then(|&b| self.group_of.get(b)).is_some_and(Option::is_some);
        if !same || self.units.iter().any(|u| alone(u) && !seated(u)) {
            self.lay_out();
            return;
        }
        self.rows.truncate(first);
        self.rows.extend(groups);
        for u in &mut self.units {
            u.group = u.group.map(|k| first + k);
        }
    }

    /// The row groups of the units that join more than one body, each unit told which it is among them.
    pub(crate) fn unit_groups(&mut self) -> Vec<(Rows, Owner)> {
        let joints = Joints { joints: &self.joints, of: &self.joint_of };
        let mut groups = Vec::with_capacity(self.units.len());
        for (ui, unit) in self.units.iter_mut().enumerate() {
            let list = moving(&unit.named(&self.externals, &self.members, joints), &self.bodies);
            unit.base = Few::new(&list);
            unit.group = (list.len() > 1).then_some(groups.len());
            if unit.group.is_some() {
                groups.push((Rows::new(&list, unit.count()), Owner::External(ui)));
            }
        }
        groups
    }

    /// What external row `i` did over the last step.
    #[must_use]
    pub fn external(&self, i: usize) -> Given {
        self.given.get(i).copied().unwrap_or_default()
    }
}

#[cfg(test)]
mod tests;
