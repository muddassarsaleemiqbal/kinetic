//! The lone bodies' state for one substep, packed: what the passes read (inverse mass and inertia, the free
//! motion) in one array, and what they change (velocities, displacements) in another, both of atomics so the
//! stages can update their bodies from many threads in safe Rust. A colour never has two constraints on one body,
//! so no two threads touch one body at once: the atomics are only plain loads and stores (`Relaxed`), and the
//! barriers between stages order them.

use core::sync::atomic::{AtomicBool, AtomicU64, Ordering};

use kn_math::{DMat3, DQuat, DVec3};

use kn_articulation::{Rigid, Tree, free_motion, spin_held};
use kn_body::Pose;
use kn_body::{Si, Sv};

/// How much more rotational energy than its held spin a touching body's free spin may read at the substep's start
/// inertia before it is held ([`spin_held`]): a ten-thousandth. A 0.6 m steel disc rolling at 5 m/s, leaning, reads
/// about a millionth more a substep and keeps its gyroscopic motion; the thin bodies that ran away read thousandths
/// and more.
const READ_GAIN: f64 = 1e-4;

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

/// An `f64` stored as an atomic.
#[derive(Debug, Default)]
pub(crate) struct AtomicF64(AtomicU64);

impl AtomicF64 {
    pub(crate) fn get(&self) -> f64 {
        f64::from_bits(self.0.load(Ordering::Relaxed))
    }

    pub(crate) fn set(&self, v: f64) {
        self.0.store(v.to_bits(), Ordering::Relaxed);
    }
}

/// A rotation stored as atomics.
#[derive(Debug, Default)]
pub(crate) struct AtomicQuat([AtomicF64; 4]);

impl AtomicQuat {
    pub(crate) fn get(&self) -> DQuat {
        let [x, y, z, w] = &self.0;
        DQuat::from_xyzw(x.get(), y.get(), z.get(), w.get())
    }

    pub(crate) fn set(&self, q: DQuat) {
        let [x, y, z, w] = &self.0;
        x.set(q.x);
        y.set(q.y);
        z.set(q.z);
        w.set(q.w);
    }
}

/// A lone body's mass and the forces on it for the step, which nothing changes during the step, and its free
/// motion over the current substep, which the free-motion stage writes and the colour passes read. The free motion
/// is held in atomics so a stage on the thread pool can write it in safe Rust; a stage never writes what another
/// thread reads in the same stage, so the atomics are only plain loads and stores (`Relaxed`), ordered by the
/// stages' barriers.
#[derive(Debug, Default)]
pub(crate) struct BodyMass {
    pub(crate) mass: f64,
    /// Principal central inertia, body axes.
    pub(crate) inertia: DVec3,
    /// The step's force (through the centre of mass) and moment, world.
    pub(crate) force: DVec3,
    pub(crate) torque: DVec3,
    /// Its riders' forces at their centres, `Σ r_i F_iᵀ` (`Rigid::levers`).
    pub(crate) levers: DMat3,
    inv_mass: AtomicF64,
    /// The inverse central inertia in world axes, at the substep's start, by columns.
    inv_inertia: [AtomicVec3; 3],
    /// The pose at the substep's start (its position is the centre of mass).
    start_position: AtomicVec3,
    start_rotation: AtomicQuat,
    /// The free motion over the substep: its displacement, turn, and the velocities it ended with.
    dx: AtomicVec3,
    dth: AtomicVec3,
    v_free: AtomicVec3,
    w_free: AtomicVec3,
    /// Its motion could not be integrated (no mass, or turning too fast): it stays where it is and is put to sleep
    /// at the step's end, as the general solver does.
    frozen: AtomicBool,
    /// Whether it is a composite of welded bodies (its link has riders), whose contacts' anchors are on the riders.
    pub(crate) composite: bool,
    /// The velocities at the substep's start, before its free motion: with the end's, the composite's acceleration
    /// over the substep, which its welds' readout reads.
    v_start: AtomicVec3,
    w_start: AtomicVec3,
}

/// `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

impl BodyMass {
    /// A packed tree's, at the step's start. A sleeping tree's body does not move. A composite's applied loads are its
    /// link's and its riders', each rider's force through its own centre of mass with its moment (`Rider::torque`),
    /// taken to the link's centre of mass.
    pub(crate) fn of(t: &Tree) -> Self {
        let l = t.links.first();
        let (mut force, mut torque) = l.map_or((DVec3::ZERO, DVec3::ZERO), |l| (l.force, l.torque));
        // Each rider's force acts through its own centre, a point of the link, so its lever turns with the link
        // through the step (`Rigid::levers`), as it does held through the general solver's free motion (`held.rs`).
        // Taken once at the step's start, a force along a spinning rider's lever added no moment however far it
        // turned (the round 16 review, finding 8).
        let mut levers = DMat3::ZERO;
        if let Some(l) = l {
            for r in &l.riders {
                force += r.force;
                torque += r.torque;
                levers += outer(r.offset.position, r.force);
            }
        }
        let m = Self {
            mass: l.map_or(0.0, |l| l.mass),
            inertia: l.map_or(DVec3::ZERO, |l| l.inertia),
            force,
            torque,
            levers,
            composite: l.is_some_and(|l| !l.riders.is_empty()),
            ..Self::default()
        };
        m.set_start(l.map_or(Pose::IDENTITY, |l| l.pose));
        m.frozen.store(t.asleep || l.is_none(), Ordering::Relaxed);
        m
    }

    /// A body that does not move, at the origin.
    pub(crate) fn still() -> Self {
        let m = Self::default();
        m.set_start(Pose::IDENTITY);
        m.frozen.store(true, Ordering::Relaxed);
        m
    }

    fn set_start(&self, p: Pose) {
        self.start_position.set(p.position);
        self.start_rotation.set(p.rotation);
    }

    /// The pose at the substep's start.
    pub(crate) fn start(&self) -> Pose {
        Pose::new(self.start_position.get(), self.start_rotation.get())
    }

    pub(crate) fn inv_mass(&self) -> f64 {
        self.inv_mass.get()
    }

    /// The inverse central inertia in world axes at the substep's start.
    pub(crate) fn inv_inertia(&self) -> DMat3 {
        let [x, y, z] = &self.inv_inertia;
        DMat3::from_cols(x.get(), y.get(), z.get())
    }

    fn set_inv_inertia(&self, m: DMat3) {
        let [x, y, z] = &self.inv_inertia;
        x.set(m.x_axis);
        y.set(m.y_axis);
        z.set(m.z_axis);
    }

    pub(crate) fn frozen(&self) -> bool {
        self.frozen.load(Ordering::Relaxed)
    }

    /// Marks it as one whose motion could not be integrated (see `frozen`).
    pub(crate) fn freeze(&self) {
        self.frozen.store(true, Ordering::Relaxed);
    }

    /// The free motion's drift over `h` for the points on this body ([`Swing`]).
    pub(crate) fn swing(&self, h: f64) -> Swing {
        let (dx, dth) = (self.dx.get(), self.dth.get());
        let angle = dth.length();
        let turn = if angle > 0.0 {
            let (sin, cos) = kn_math::det::sin_cos(angle / 2.0);
            DMat3::from_quat(DQuat::from_xyzw(dth.x / angle * sin, dth.y / angle * sin, dth.z / angle * sin, cos))
        } else {
            DMat3::IDENTITY
        };
        Swing {
            slide: dx - self.v_free.get() * h,
            turn: turn - DMat3::IDENTITY,
            spin: self.w_free.get() * h,
            turned: dth,
        }
    }

    /// The displacement and turn over the substep with the velocities `v` and `w` at its end: the free motion's,
    /// plus `h` times what the contacts changed.
    pub(crate) fn displacement(&self, v: DVec3, w: DVec3, h: f64) -> (DVec3, DVec3) {
        (self.dx.get() + (v - self.v_free.get()) * h, self.dth.get() + (w - self.w_free.get()) * h)
    }

    /// How far the free motion over `h` takes the body beyond `h` times its end velocities, in translation and in
    /// rotation: `Δx − h v` (`½ g h²` under gravity alone, since the translation is exact) and `Δθ − h ω` (zero for
    /// a body spinning freely with equal principal inertias).
    pub(crate) fn start_velocity(&self) -> Sv {
        Sv::new(self.w_start.get(), self.v_start.get())
    }

    /// How far the free motion over `h` takes the body beyond `h` times its end velocities, in translation and in
    /// rotation (`drift`).
    pub(crate) fn drift(&self, h: f64) -> (DVec3, DVec3) {
        (self.dx.get() - self.v_free.get() * h, self.dth.get() - self.w_free.get() * h)
    }

    /// What a composite's welds' readout reads of its link over the last substep of length `h` (`kn-articulation`,
    /// `Rider::weld_forces`), as the general solver leaves it, all at the substep's end, where the link's pose, its
    /// reference point (its centre of mass) and its velocity are published: the spatial velocity the bias forces are
    /// found at, `end`'s; and the spatial acceleration, `(ω̇, v̇ − ω × v)` at the point fixed in space where the centre
    /// is, from the substep's change in the centre's velocity and the turn rate (Featherstone, *Rigid Body Dynamics
    /// Algorithms*, 2008, section 2.11). Read about the start's centre with the end's pose, the riders' places were
    /// off by the centre's travel `h v`, so a pair spinning at 24 rad/s and carried at 12 m/s read 1.2 m/s across
    /// and 28.8 N more on its weld than at rest (the round 16 review, findings 1 and 3).
    pub(crate) fn link_motion(&self, (v_end, w_end): (DVec3, DVec3), h: f64) -> (Sv, Sv) {
        let (v, w) = (self.v_start.get(), self.w_start.get());
        let rate = if h > 0.0 { 1.0 / h } else { 0.0 };
        let a = Sv::new((w_end - w) * rate, (v_end - v) * rate - w_end.cross(v_end));
        (Sv::new(w_end, v_end), a)
    }

    /// Integrates the free motion over `h` from where the last substep left the body (`state`), and starts the
    /// substep there with the free motion's velocities. A body `held` by constraints keeps its spin fixed in space over
    /// the substep where the spin Euler's equations end it with, read at the start's inertia as the rows read it,
    /// holds more than [`READ_GAIN`] more energy than the held spin ([`spin_held`]). A 47 mg rod rolling at 2,700
    /// rad/s, its spin swung with its wobbling axis, read 39 times its energy and was driven to it (decision 160); a
    /// 61 g, 0.36 m cylinder sliding into a roll read 0.3 % more a substep, and its tumble grew until it threw itself
    /// up spinning (#43, decision 162). A body in no constraint keeps Euler's motion whole.
    pub(crate) fn integrate(&self, state: &BodyState, g: DVec3, h: f64, held: bool) {
        let pose = state.pose(self);
        self.set_start(pose);
        self.v_start.set(state.v.get());
        self.w_start.set(state.w.get());
        let body = Rigid {
            rotation: pose.rotation,
            mass: self.mass,
            inertia: self.inertia,
            force: self.force,
            torque: self.torque,
            levers: self.levers,
            v: state.v.get(),
            w: state.w.get(),
        };
        let motion = if self.frozen() { None } else { free_motion(&body, g, h) };
        let motion = match motion {
            Some(m) if held => Some(spin_held(&body, &m, h, READ_GAIN).unwrap_or(m)),
            m => m,
        };
        let (dx, dth, v, w) = match motion {
            Some(m) => {
                self.inv_mass.set(1.0 / self.mass);
                self.set_inv_inertia(m.inv_inertia);
                (m.dx, m.dth, m.v, m.w)
            }
            None => {
                self.frozen.store(true, Ordering::Relaxed);
                self.inv_mass.set(0.0);
                self.set_inv_inertia(DMat3::ZERO);
                (DVec3::ZERO, DVec3::ZERO, DVec3::ZERO, DVec3::ZERO)
            }
        };
        self.dx.set(dx);
        self.dth.set(dth);
        self.v_free.set(v);
        self.w_free.set(w);
        state.v.set(v);
        state.w.set(w);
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
        let start = m.start();
        Pose::new(start.position + self.dp.get(), (turn * start.rotation).normalize())
    }

    /// Whether the solve left its velocity or displacement not finite; if so, stops it where its substep started
    /// (no velocity, no displacement) and marks it frozen, so it sleeps and its state is read again from its tree.
    pub(crate) fn stop_if_lost(&self, m: &BodyMass) -> bool {
        let finite = [&self.v, &self.w, &self.dp, &self.dth].iter().all(|x| x.get().is_finite());
        if finite {
            return false;
        }
        for x in [&self.v, &self.w, &self.dp, &self.dth] {
            x.set(DVec3::ZERO);
        }
        m.freeze();
        true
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
        t.root_ia_inv = Si { aa: m.inv_inertia(), al: DMat3::ZERO, ll: DMat3::IDENTITY * m.inv_mass() };
        if let Some(l) = t.links.first_mut() {
            l.pose = m.start();
            l.dyn_.at = l.pose.position;
        }
        self.write_velocity(t);
    }

    /// Writes the step's end state into the tree, as `Tree::sync_velocities` leaves a free root, and restarts the
    /// body there, as `BodyMass::of` and `BodyState::of` would read it back (the same pose, no displacement).
    pub(crate) fn finish(&self, m: &BodyMass, t: &mut Tree) {
        self.write_velocity(t);
        t.root_ia_inv = Si { aa: m.inv_inertia(), al: DMat3::ZERO, ll: DMat3::IDENTITY * m.inv_mass() };
        let pose = self.pose(m);
        m.set_start(pose);
        self.dp.set(DVec3::ZERO);
        self.dth.set(DVec3::ZERO);
        if let Some(l) = t.links.first_mut() {
            l.pose = pose;
            l.dyn_.at = l.pose.position;
            l.dyn_.s = [Sv::ZERO; 3];
            l.dyn_.n = 0;
        }
    }

    /// Reads the displacement back from the tree's pose after the general solver moved it.
    pub(crate) fn read_pose(&self, m: &BodyMass, t: &Tree) {
        if let Some(l) = t.links.first() {
            let start = m.start();
            self.dp.set(l.pose.position - start.position);
            self.dth.set(kn_math::rotation_vector(l.pose.rotation * start.rotation.inverse()));
        }
    }
}

/// How far a body's free motion over a substep takes a point at offset `r` from its centre (world axes, at the
/// substep's start) beyond `h` times its end velocity `v + ω × r`: `(Δx − h v) + (R(Δθ) r − r) − h ω × r`, the
/// rotation taken whole (its matrix from the unit quaternion of `Δθ`; Goldstein, *Classical Mechanics*, 3rd ed.,
/// section 4.7). Its first-order part is `(Δθ − h ω) × r`; the rest, `½ Δθ × (Δθ × r)` to second order, is the
/// point's swing round the centre, which a row on `h J v` alone takes as straight-line motion. Found once a body
/// and applied to each of its points.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Swing {
    slide: DVec3,
    /// `R(Δθ) − I`.
    turn: DMat3,
    /// `h ω`.
    spin: DVec3,
    /// `Δθ`, the free motion's turn as a rotation vector.
    turned: DVec3,
}

impl Swing {
    /// A still body's: none.
    pub(crate) const NONE: Self =
        Self { slide: DVec3::ZERO, turn: DMat3::ZERO, spin: DVec3::ZERO, turned: DVec3::ZERO };

    /// The drift of the point at offset `r`.
    pub(crate) fn at(&self, r: DVec3) -> DVec3 {
        self.slide + self.turn * r - self.spin.cross(r)
    }

    /// The drift of a round side's contact at offset `r`, its centre of curvature at offset `c`: the centre's drift,
    /// and the turn's first-order part at the contact's lever from it, `(Δθ − h ω) × (r − c)`. The contact is no
    /// material point: it stays where the normal through the centre meets the surface, so it does not swing round
    /// with the body, and taken as one, a disc rolling at 10 m/s read `R (θ − sin θ)` a substep as slip and went
    /// 10 mm short of its speed's integral in a second (round 14; the general solver's `round_slip` is the same).
    pub(crate) fn round_at(&self, c: DVec3, r: DVec3) -> DVec3 {
        self.at(c) + (self.turned - self.spin).cross(r - c)
    }
}
