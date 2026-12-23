//! The drive shaft from a tractor's power take-off to its implement (`pto_driveline`, `machines-drivetrain.md` §5.3;
//! ISO 5673-1): two telescoping tubes with a Hooke joint at each end, stretched and bent by the hitch between two
//! bodies.
//!
//! What turns is the driveline's: the stub, the tubes and the implement's input are three shafts, joined by two
//! [`HookeJoint`]s whose angles, and the plane each is bent in, are read off the two bodies each step. Bent alike at
//! both ends the second joint takes out the first one's ripple; bent unlike, as in a tight turn or with the implement
//! lifted, the input runs unevenly twice a turn (Wilson and Sadler, *Kinematics and Dynamics of Machinery*, ch. 9).
//!
//! What pushes is the bodies':
//!
//! - **Too short a space, and the tubes bottom out**: the shaft is then a strut between the tractor's stub and the
//!   implement's gearbox, and whatever pushes them together goes through both their bearings (a one-sided row along it,
//!   [`PtoShaft::thrust`]).
//! - **Too long, and they part**: they turn nothing until the shaft is put back on.
//! - **Turning under torque they do not slide freely**: the profile's flanks are pressed together by `2 T / d` in all,
//!   so the shaft holds against telescoping with `2 μ T / d` (a friction row along it). A shaft at full torque pushes and
//!   pulls its implement by hundreds of kilograms as the hitch works.
//!
//! **It breaks** where its torque passes what its tube carries, or where a joint is bent past where its yokes strike each
//! other. **It wears** at its crosses' needles, the faster the more it is bent and the harder it is worked, and many times as
//! fast with its boots torn ([`WornJoint`]); with them gone it breaks. Its weight is left out.

use kn_drivetrain::shaft::HookeJoint;
use kn_drivetrain::{Driveline, Handle, Shaft};
use kn_math::{DVec3, det};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointError, RowSide, World};
use kn_units::{Meters, NewtonMeters, Newtons, Radians, Seconds};
use kn_wear::{JointRating, WornJoint};

/// One end of the shaft: the joint's centre and the axis of the shaft it stands on, in its body's own frame, the axis
/// pointing along the drive (out of the tractor, into the implement).
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct PtoEnd {
    /// The tractor or the implement.
    pub body: BodyId,
    /// The joint's centre.
    pub at: DVec3,
    /// The axis of the stub or the input.
    pub axis: DVec3,
}

/// What a drive shaft is.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PtoShaftSpec {
    /// Its length joint to joint with its tubes bottomed out.
    pub closed: Meters,
    /// Its length where the tubes part.
    pub open: Meters,
    /// The mean diameter its tubes drive each other at.
    pub profile: Meters,
    /// The friction between them (greased steel about 0.1).
    pub friction: f64,
    /// The torque that twists a tube off.
    pub strength: NewtonMeters,
    /// The angle at which a joint's yokes strike each other.
    pub most: Radians,
    /// What its joints' bearings are rated at.
    pub rating: JointRating,
}

/// What has become of a drive shaft.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum PtoState {
    /// It drives.
    Whole,
    /// Its tubes have been pulled apart; put back on, it drives again.
    Apart,
    /// A tube was twisted off, or a yoke broken.
    Broken,
}

/// A drive shaft between two bodies.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct PtoShaft {
    ends: [PtoEnd; 2],
    spec: PtoShaftSpec,
    joints: [Handle<HookeJoint>; 2],
    /// The row that stops the tubes at their bottom, and the one that holds them with their friction.
    rows: [ExternalRowId; 2],
    state: PtoState,
    length: f64,
    angles: [f64; 2],
    torque: f64,
    thrust: f64,
    /// Its joints' bearings.
    worn: [WornJoint; 2],
    /// How fast it turns, rad/s, and the mean of its torque's power 10/3 over its last [`SMOOTHS`], as its needles count it.
    rate: f64,
    works: f64,
}

/// The power of the torque that wears needles, and how long a shaft's work is averaged over, s.
const WEARS: f64 = 10.0 / 3.0;
const SMOOTHS: f64 = 10.0;

/// The shaft as the bodies hold it: its length, its direction, its ends in the world and its joints' axes there.
struct Held {
    length: f64,
    along: DVec3,
    at: [DVec3; 2],
    axes: [DVec3; 2],
}

impl PtoShaft {
    /// A shaft between `ends`, turned by `stub` through its own shaft `tube` to `input`.
    ///
    /// # Errors
    ///
    /// The world's for a row it refuses, or [`JointError::BadExternalRow`] for ends at one place or on no body.
    pub fn new(
        world: &mut World,
        line: &mut Driveline,
        [stub, tube, input]: [Shaft; 3],
        ends: [PtoEnd; 2],
        spec: PtoShaftSpec,
    ) -> Result<Self, JointError> {
        let held = Self::held(world, &ends).ok_or(JointError::BadExternalRow)?;
        let sides = Self::sides(&ends, &held);
        let rows = [
            world.add_external_row(&sides, ExternalKind::Unilateral { gap: held.length - spec.closed.value() })?,
            world.add_external_row(&sides, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 })?,
        ];
        let first = HookeJoint::new(line, stub, tube, Radians::ZERO);
        let second = HookeJoint::new(line, tube, input, Radians::ZERO);
        let joints = [line.add(first), line.add(second)];
        let mut shaft = Self {
            ends,
            spec,
            joints,
            rows,
            state: PtoState::Whole,
            length: held.length,
            angles: [0.0; 2],
            torque: 0.0,
            thrust: 0.0,
            worn: [WornJoint::new(spec.rating); 2],
            rate: 0.0,
            works: 0.0,
        };
        shaft.bend(line, &held);
        Ok(shaft)
    }

    /// Where the bodies hold it, unless one is gone or its ends meet.
    fn held(world: &World, ends: &[PtoEnd; 2]) -> Option<Held> {
        let [a, b] = [world.pose(ends[0].body)?, world.pose(ends[1].body)?];
        let at = [a.transform_point(ends[0].at), b.transform_point(ends[1].at)];
        let axes = [a.rotation * ends[0].axis, b.rotation * ends[1].axis].map(DVec3::normalize_or_zero);
        let span = at[1] - at[0];
        let length = span.length();
        (length > 1e-6).then(|| Held { length, along: span / length, at, axes })
    }

    /// The row's sides: its rate is the shaft's growing longer.
    fn sides(ends: &[PtoEnd; 2], held: &Held) -> [RowSide; 2] {
        let side = |k: usize, force: DVec3| RowSide::Body {
            body: ends.get(k).map_or(ends[0].body, |e| e.body),
            force,
            point: held.at.get(k).copied().unwrap_or(DVec3::ZERO),
            moment: DVec3::ZERO,
        };
        [side(1, held.along), side(0, -held.along)]
    }

    /// Bends the joints to `held`, and turns the second's plane against the first's by as much as the shaft is bent out
    /// of one plane. Its tubes' yokes lie in one plane, so in one plane the second is a quarter turn on.
    fn bend(&mut self, line: &mut Driveline, held: &Held) {
        let angle = |axis: DVec3| libm::acos(axis.dot(held.along).clamp(-1.0, 1.0));
        self.angles = held.axes.map(angle);
        let [n1, n2] = [held.axes[0].cross(held.along), held.along.cross(held.axes[1])];
        let twist = if n1.length_squared() > 1e-12 && n2.length_squared() > 1e-12 {
            libm::atan2(n1.cross(n2).dot(held.along), n1.dot(n2))
        } else {
            0.0
        };
        let phases = [0.0, core::f64::consts::FRAC_PI_2 - twist];
        for ((h, a), p) in self.joints.iter().zip(self.angles).zip(phases) {
            if let Some(j) = line.get_mut(*h) {
                j.set_angle(Radians::new(a));
                j.set_phase(Radians::new(p));
                j.part(self.state != PtoState::Whole);
            }
        }
    }

    /// Before the driveline's own step: reads where the bodies hold it, bends its joints, and sets its rows in the world.
    pub fn before(&mut self, world: &mut World, line: &mut Driveline) {
        let Some(held) = Self::held(world, &self.ends) else { return };
        self.length = held.length;
        if self.state == PtoState::Whole && held.length > self.spec.open.value() {
            self.state = PtoState::Apart;
        }
        self.bend(line, &held);
        if self.state == PtoState::Whole && self.angles.iter().any(|a| *a > self.spec.most.value()) {
            self.fail(line);
        }
        let sides = Self::sides(&self.ends, &held);
        // Parted, there is nothing between the two.
        let whole = self.state == PtoState::Whole;
        let gap = if whole { held.length - self.spec.closed.value() } else { f64::MAX };
        let cap = 2.0 * self.spec.friction * self.torque.abs() / self.spec.profile.value();
        let cap = if whole && cap.is_finite() { cap } else { 0.0 };
        let kinds = [ExternalKind::Unilateral { gap }, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }];
        for (row, kind) in self.rows.into_iter().zip(kinds) {
            world.set_external_row_sides(row, &sides);
            world.set_external_row(row, kind);
        }
    }

    /// After the step: reads the torque it carried and the force along it.
    pub fn after(&mut self, world: &World, line: &mut Driveline) {
        let torque = |h: &Handle<HookeJoint>| line.get(*h).map_or(0.0, |j| j.torque().value());
        self.torque = if self.state == PtoState::Whole { torque(&self.joints[1]) } else { 0.0 };
        self.thrust = self.rows.iter().map(|r| world.external_row_force(*r).unwrap_or(0.0)).sum();
        if self.torque.abs() > self.spec.strength.value() {
            self.fail(line);
        }
        self.rate = line.get(self.joints[0]).map_or(0.0, |j| j.rate().value());
        let dt = world.settings().step;
        self.works += (det::pow(self.torque.abs(), WEARS) - self.works) * (dt.value() / SMOOTHS);
        self.wear(NewtonMeters::new(self.torque), dt);
        if self.worn.iter().any(WornJoint::gone) && self.state != PtoState::Broken {
            self.fail(line);
        }
    }

    /// Wears its joints for `dt` as it now turns, under `torque`.
    fn wear(&mut self, torque: NewtonMeters, dt: Seconds) {
        for (worn, angle) in self.worn.iter_mut().zip(self.angles) {
            worn.turn(torque, Radians::new(angle), self.rate, dt);
        }
    }

    /// Works it on for `hours` as it has worked in the last ten seconds, all at once, for its joints' sake; it breaks at the next step if that was the end of one.
    pub fn toil(&mut self, hours: f64) {
        let torque = NewtonMeters::new(det::pow(self.works, 1.0 / WEARS));
        for _ in 0..100 {
            self.wear(torque, Seconds::new(36.0 * hours));
        }
    }

    /// Tears its joints' boots.
    pub fn tear(&mut self) {
        for worn in &mut self.worn {
            worn.torn = true;
        }
    }

    /// Its two joints' bearings.
    #[must_use]
    pub const fn worn(&self) -> &[WornJoint; 2] {
        &self.worn
    }

    /// Breaks it.
    fn fail(&mut self, line: &mut Driveline) {
        self.state = PtoState::Broken;
        for h in self.joints {
            if let Some(j) = line.get_mut(h) {
                j.part(true);
            }
        }
    }

    /// Puts a shaft pulled apart back on, if the bodies stand where it reaches; whether it is on.
    pub fn put_on(&mut self) -> bool {
        let reaches = (self.spec.closed.value()..=self.spec.open.value()).contains(&self.length);
        if self.state == PtoState::Apart && reaches {
            self.state = PtoState::Whole;
        }
        self.state == PtoState::Whole
    }

    /// Fits a new shaft in place of one that broke, if the bodies stand where it reaches; whether there is a whole one.
    pub fn renew(&mut self) -> bool {
        if self.state == PtoState::Broken {
            (self.state, self.torque) = (PtoState::Apart, 0.0);
            self.worn = [WornJoint::new(self.spec.rating); 2];
        }
        self.put_on()
    }

    /// Where its two joints are in the world, unless a body is gone.
    #[must_use]
    pub fn at(&self, world: &World) -> Option<[DVec3; 2]> {
        Self::held(world, &self.ends).map(|held| held.at)
    }

    /// What has become of it.
    #[must_use]
    pub const fn state(&self) -> PtoState {
        self.state
    }

    /// Its length, joint to joint.
    #[must_use]
    pub const fn length(&self) -> Meters {
        Meters::new(self.length)
    }

    /// The angles its two joints are bent by.
    #[must_use]
    pub const fn angles(&self) -> [Radians; 2] {
        [Radians::new(self.angles[0]), Radians::new(self.angles[1])]
    }

    /// The torque on the implement's input over the last step.
    #[must_use]
    pub const fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.torque)
    }

    /// The force along it over the last step, pushing its ends apart where positive: its bottomed tubes' and its
    /// friction's, through the bearings at both ends.
    #[must_use]
    pub const fn thrust(&self) -> Newtons {
        Newtons::new(self.thrust)
    }
}
