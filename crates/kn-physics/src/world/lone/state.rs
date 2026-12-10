//! The lone bodies' state for one substep, packed: what the solver reads (inverse mass and inertia, the free
//! motion) in one array, and what it changes (velocities, displacements) in another of atomics, so the colours'
//! constraints can update their bodies from many threads in safe Rust. A colour never has two constraints on one
//! body, so no two threads touch one body at once: the atomics are only plain loads and stores (`Relaxed`), and the
//! thread pool's join between colours orders them.

use core::sync::atomic::{AtomicU64, Ordering};

use kn_math::{DMat3, DQuat, DVec3};

use crate::articulation::{Rigid, Tree, free_motion};
use crate::pose::Pose;
use crate::spatial::{Si, Sv};

/// Three `f64`s stored as atomics.
#[derive(Debug, Default)]
pub(crate) struct AtomicVec3([AtomicU64; 3]);

impl AtomicVec3 {
    pub(crate) fn new(v: DVec3) -> Self {
        Self([AtomicU64::new(v.x.to_bits()), AtomicU64::new(v.y.to_bits()), AtomicU64::new(v.z.to_bits())])
    }

    pub(crate) fn get(&self) -> DVec3 {
        let [x, y, z] = &self.0;
        DVec3::new(
            f64::from_bits(x.load(Ordering::Relaxed)),
            f64::from_bits(y.load(Ordering::Relaxed)),
            f64::from_bits(z.load(Ordering::Relaxed)),
        )
    }

    pub(crate) fn set(&self, v: DVec3) {
        let [x, y, z] = &self.0;
        x.store(v.x.to_bits(), Ordering::Relaxed);
        y.store(v.y.to_bits(), Ordering::Relaxed);
        z.store(v.z.to_bits(), Ordering::Relaxed);
    }
}

/// A lone body's data that changes only between the colour passes: what it is (mass, inertia, the forces on it
/// for the step), and its free motion over the current substep, which the passes read.
#[derive(Clone, Copy, Debug)]
pub(crate) struct BodyMass {
    pub(crate) mass: f64,
    /// Principal central inertia, body axes.
    pub(crate) inertia: DVec3,
    /// The step's force (through the centre of mass) and moment, world.
    pub(crate) force: DVec3,
    pub(crate) torque: DVec3,
    pub(crate) inv_mass: f64,
    /// The inverse central inertia in world axes, at the substep's start.
    pub(crate) inv_inertia: DMat3,
    /// The pose at the substep's start (its position is the centre of mass).
    pub(crate) start: Pose,
    /// The free motion over the substep: its displacement, turn, and the velocities it ended with.
    pub(crate) dx: DVec3,
    pub(crate) dth: DVec3,
    pub(crate) v_free: DVec3,
    pub(crate) w_free: DVec3,
    /// Its motion could not be integrated (no mass, or turning too fast): it stays where it is and is put to sleep
    /// at the step's end, as the general solver does.
    pub(crate) frozen: bool,
}

impl BodyMass {
    /// A lone tree's, at the step's start. A sleeping tree's body does not move.
    pub(crate) fn of(t: &Tree) -> Self {
        let l = t.links.first();
        Self {
            mass: l.map_or(0.0, |l| l.mass),
            inertia: l.map_or(DVec3::ZERO, |l| l.inertia),
            force: l.map_or(DVec3::ZERO, |l| l.force),
            torque: l.map_or(DVec3::ZERO, |l| l.torque),
            inv_mass: 0.0,
            inv_inertia: DMat3::ZERO,
            start: l.map_or(Pose::IDENTITY, |l| l.pose),
            dx: DVec3::ZERO,
            dth: DVec3::ZERO,
            v_free: DVec3::ZERO,
            w_free: DVec3::ZERO,
            frozen: t.asleep || l.is_none(),
        }
    }

    /// How far the free motion over `h` takes the body beyond `h` times its end velocities, in translation and in
    /// rotation: `Δx − h v` (`½ g h²` under gravity alone, since the translation is exact) and `Δθ − h ω` (zero for
    /// a body spinning freely with equal principal inertias).
    pub(crate) fn drift(&self, h: f64) -> (DVec3, DVec3) {
        (self.dx - self.v_free * h, self.dth - self.w_free * h)
    }

    /// Integrates the free motion over `h` from where the last substep left the body (`state`), and starts the
    /// substep there with the free motion's velocities.
    pub(crate) fn integrate(&mut self, state: &BodyState, g: DVec3, h: f64) {
        let pose = state.pose(self);
        self.start = pose;
        let body = Rigid {
            rotation: pose.rotation,
            mass: self.mass,
            inertia: self.inertia,
            force: self.force,
            torque: self.torque,
            v: state.v.get(),
            w: state.w.get(),
        };
        let motion = if self.frozen { None } else { free_motion(&body, g, h) };
        match motion {
            Some(m) => {
                self.inv_mass = 1.0 / self.mass;
                self.inv_inertia = m.inv_inertia;
                (self.dx, self.dth, self.v_free, self.w_free) = (m.dx, m.dth, m.v, m.w);
            }
            None => {
                self.frozen = true;
                self.inv_mass = 0.0;
                self.inv_inertia = DMat3::ZERO;
                (self.dx, self.dth, self.v_free, self.w_free) = (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO, DVec3::ZERO);
            }
        }
        state.v.set(self.v_free);
        state.w.set(self.w_free);
        state.dp.set(DVec3::ZERO);
        state.dth.set(DVec3::ZERO);
    }
}

/// What the solver changes of a lone body: its velocity and its displacement from the substep's start.
#[derive(Debug, Default)]
pub(crate) struct BodyState {
    pub(crate) v: AtomicVec3,
    pub(crate) w: AtomicVec3,
    pub(crate) dp: AtomicVec3,
    pub(crate) dth: AtomicVec3,
}

impl BodyState {
    pub(crate) fn of(t: &Tree) -> Self {
        Self {
            v: AtomicVec3::new(if t.asleep { DVec3::ZERO } else { t.root_v }),
            w: AtomicVec3::new(if t.asleep { DVec3::ZERO } else { t.root_w }),
            dp: AtomicVec3::default(),
            dth: AtomicVec3::default(),
        }
    }

    /// The body's pose now: its start moved by its displacement.
    pub(crate) fn pose(&self, m: &BodyMass) -> Pose {
        let turn = DQuat::from_scaled_axis(self.dth.get());
        Pose::new(m.start.position + self.dp.get(), (turn * m.start.rotation).normalize())
    }

    /// Writes the velocities into the tree, as the general solver keeps them.
    pub(crate) fn write_velocity(&self, t: &mut Tree) {
        let (v, w) = (self.v.get(), self.w.get());
        t.root_sv = Sv::new(w, v);
        t.root_v = v;
        t.root_w = w;
        if let Some(l) = t.links.first_mut() {
            l.v = t.root_sv;
        }
    }

    /// Reads the velocities back from the tree after the general solver changed them.
    pub(crate) fn read_velocity(&self, t: &Tree) {
        self.v.set(t.root_sv.lin);
        self.w.set(t.root_sv.ang);
    }

    /// Writes the pose into the tree.
    pub(crate) fn write_pose(&self, m: &BodyMass, t: &mut Tree) {
        if let Some(l) = t.links.first_mut() {
            l.pose = self.pose(m);
        }
    }

    /// Gives the tree everything the general solver reads of a lone body at a substep's start: its pose and
    /// reference point, its inverse inertia, and its free motion's velocities.
    pub(crate) fn hand_out_start(&self, m: &BodyMass, t: &mut Tree) {
        t.root_ia_inv = Si { aa: m.inv_inertia, al: DMat3::ZERO, ll: DMat3::IDENTITY * m.inv_mass };
        if let Some(l) = t.links.first_mut() {
            l.pose = m.start;
            l.dyn_.at = m.start.position;
        }
        self.write_velocity(t);
    }

    /// Writes the step's end state into the tree, as `Tree::sync_velocities` leaves a free root.
    pub(crate) fn finish(&self, m: &BodyMass, t: &mut Tree) {
        self.write_velocity(t);
        t.root_ia_inv = Si { aa: m.inv_inertia, al: DMat3::ZERO, ll: DMat3::IDENTITY * m.inv_mass };
        if let Some(l) = t.links.first_mut() {
            l.pose = self.pose(m);
            l.dyn_.at = l.pose.position;
            l.dyn_.s = [Sv::ZERO; 3];
            l.dyn_.n = 0;
        }
    }

    /// Reads the displacement back from the tree's pose after the general solver moved it.
    pub(crate) fn read_pose(&self, m: &BodyMass, t: &Tree) {
        if let Some(l) = t.links.first() {
            self.dp.set(l.pose.position - m.start.position);
            self.dth.set(kn_math::rotation_vector(l.pose.rotation * m.start.rotation.inverse()));
        }
    }
}
