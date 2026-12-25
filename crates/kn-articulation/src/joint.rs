//! Joints: what connects two bodies, and how stiff, limited and rough it is.

use kn_math::{DQuat, DVec3};
use kn_units::{
    Meters, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, NewtonSecondsPerMeter, Newtons,
    NewtonsPerMeter, Radians,
};

use kn_structure::{JointLoad, Member};

/// The kind of joint, with its motion limits.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum JointKind {
    /// No relative motion: a weld or a bolted flange.
    Fixed,
    /// Rotation about the joint frame's x axis.
    Hinge {
        /// The lowest and highest angle allowed, if limited.
        limits: Option<[Radians; 2]>,
    },
    /// Translation along the joint frame's x axis.
    Slider {
        /// The shortest and longest travel allowed, if limited.
        limits: Option<[Meters; 2]>,
    },
    /// Free rotation about the anchor point.
    Ball,
    /// All six motions, each held by its own spring and damper: a rubber or hydraulic mount, a suspension bush
    /// ([`Bushing`]).
    Bushing(Bushing),
    /// A hinge whose pin is loose in its bush: the pin's centre lies anywhere within `clearance` of the bush's, across
    /// the axis, free inside it and stopped at its wall. It is always a loop joint, solved by rows of its own
    /// (`kn-constraint`, `loose.rs`).
    Pin {
        /// The radial clearance.
        clearance: Meters,
    },
    /// A ball loose in its socket, its centre anywhere within `clearance` of the socket's. Always a loop joint.
    Socket {
        /// The radial clearance.
        clearance: Meters,
    },
}

impl JointKind {
    /// How far a loose pin's or ball's centre may stand from its bush's; `None` for a joint without play.
    #[must_use]
    pub const fn clearance(&self) -> Option<Meters> {
        match *self {
            Self::Pin { clearance } | Self::Socket { clearance } => Some(clearance),
            _ => None,
        }
    }
}

/// A bushing's springs and dampers on its six motions, along and about the joint frame's axes: an elastomeric
/// mount's Kelvin-Voigt model, a spring and a viscous damper in parallel on each axis (Yu, Naganathan and
/// Dukkipati, "A literature review of automotive vehicle engine mounting systems", *Mechanism and Machine Theory*
/// 36(1), 2001, section 3), with a snubber beyond each axis's free travel. A body on several mounts hangs from one
/// bushing at their elastic centre, its stiffnesses their sums there (Rivin, *Passive Vibration Isolation*, ASME
/// Press 2003, on mounting systems and their decoupled modes).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bushing {
    /// Stiffness along the joint frame's x, y and z axes.
    pub linear: [NewtonsPerMeter; 3],
    /// Damping along them.
    pub linear_damping: [NewtonSecondsPerMeter; 3],
    /// Stiffness about the joint frame's x, y and z axes (on the rotation vector's parts).
    pub angular: [NewtonMetersPerRadian; 3],
    /// Damping about them.
    pub angular_damping: [NewtonMeterSecondsPerRadian; 3],
    /// The snubbers beyond each axis's free travel (none by default).
    pub snubber: Snubber,
}

/// A bushing's snubbers: past its free travel on an axis the mount meets a stop of rubber, and its stiffness rises by
/// the snubber's (a piecewise-linear spring, as an isolator's snubber is modelled: Rivin, *Passive Vibration
/// Isolation*, ASME Press 2003). A zero stiffness is no snubber on that axis.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Snubber {
    /// The free travel along each axis, either way, before its snubber is met.
    pub travel: [Meters; 3],
    /// The free turn about each axis, either way.
    pub turn: [Radians; 3],
    /// The stiffness each axis's snubber adds past its travel.
    pub linear: [NewtonsPerMeter; 3],
    /// The stiffness each axis's snubber adds past its turn.
    pub angular: [NewtonMetersPerRadian; 3],
}

/// A joint's spring and damper about its rest position (zero angle or travel), for hinges, sliders and balls.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Compliance {
    /// Angular stiffness (hinge, ball).
    pub angular_stiffness: NewtonMetersPerRadian,
    /// Angular damping (hinge, ball).
    pub angular_damping: NewtonMeterSecondsPerRadian,
    /// Linear stiffness (slider).
    pub linear_stiffness: NewtonsPerMeter,
    /// Linear damping (slider).
    pub linear_damping: NewtonSecondsPerMeter,
}

/// Dry (Coulomb) friction in a joint's free motion: the torque or force needed to move it.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct JointFriction {
    /// Breakaway torque for hinges and balls: a ball's whole, about whatever axis it turns.
    pub torque: NewtonMeters,
    /// Breakaway force for sliders.
    pub force: Newtons,
}

/// Where and how a joint connects two bodies.
///
/// Each body carries a joint frame, given in the body's own coordinates: the anchor point and an orientation whose
/// x axis is the hinge axis, the slider's direction, or the member's long axis. In the rest position the two frames
/// coincide in the world.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct JointDesc {
    /// What kind of joint.
    pub kind: JointKind,
    /// The anchor in the first (parent) body's coordinates, in metres.
    pub anchor_parent: DVec3,
    /// The joint frame's orientation in the first body.
    pub frame_parent: DQuat,
    /// The anchor in the second (child) body's coordinates, in metres.
    pub anchor_child: DVec3,
    /// The joint frame's orientation in the second body.
    pub frame_child: DQuat,
    /// Spring and damper about the rest position.
    pub compliance: Compliance,
    /// Dry friction.
    pub friction: JointFriction,
    /// The member it holds, if it reports stress and can break.
    pub member: Option<Member>,
}

impl JointDesc {
    /// A joint of `kind` with both frames at the given anchors and their x axes along `axis` (in each body's
    /// coordinates, both bodies taken unrotated relative to each other), no spring, no friction and no member.
    #[must_use]
    pub fn new(kind: JointKind, anchor_parent: DVec3, anchor_child: DVec3, axis: DVec3) -> Self {
        let frame = DQuat::from_rotation_arc(DVec3::X, axis.normalize_or(DVec3::X));
        Self {
            kind,
            anchor_parent,
            frame_parent: frame,
            anchor_child,
            frame_child: frame,
            compliance: Compliance::default(),
            friction: JointFriction::default(),
            member: None,
        }
    }

    /// The same joint holding a member.
    #[must_use]
    pub fn with_member(mut self, member: Member) -> Self {
        self.member = Some(member);
        self
    }

    /// `load`, what the joint gives its child in its own frame, as its member has it: with a push along it positive and a
    /// pull negative ([`JointLoad::axial`]), whichever way the frame's `x` runs along the member.
    #[must_use]
    pub fn on_member(&self, load: &JointLoad) -> JointLoad {
        // The child stands along `x` from its end of the member, or `x` runs back from it.
        let back = self.anchor_child.dot(self.frame_child * DVec3::X) > 0.0;
        let along = if back { -load.force.x } else { load.force.x };
        JointLoad { force: DVec3::new(along, load.force.y, load.force.z), ..*load }
    }

    /// The same joint with a spring and damper.
    #[must_use]
    pub fn with_compliance(mut self, compliance: Compliance) -> Self {
        self.compliance = compliance;
        self
    }

    /// The same joint with dry friction.
    #[must_use]
    pub fn with_friction(mut self, friction: JointFriction) -> Self {
        self.friction = friction;
        self
    }

    /// The same joint seen from the child's side: frames swapped, limits mirrored.
    #[must_use]
    pub fn reversed(&self) -> Self {
        let kind = match self.kind {
            JointKind::Hinge { limits } => JointKind::Hinge { limits: limits.map(|[lo, hi]| [-hi, -lo]) },
            JointKind::Slider { limits } => JointKind::Slider { limits: limits.map(|[lo, hi]| [-hi, -lo]) },
            k => k,
        };
        Self {
            kind,
            anchor_parent: self.anchor_child,
            frame_parent: self.frame_child,
            anchor_child: self.anchor_parent,
            frame_child: self.frame_parent,
            ..*self
        }
    }

    /// Degrees of freedom.
    pub fn dofs(&self) -> usize {
        match self.kind {
            JointKind::Fixed => 0,
            JointKind::Hinge { .. } | JointKind::Slider { .. } => 1,
            JointKind::Pin { .. } => 1,
            JointKind::Ball | JointKind::Socket { .. } => 3,
            JointKind::Bushing(_) => 6,
        }
    }
}

/// Where a one-axis joint is and how fast it moves.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum JointMotion {
    /// A hinge.
    Turning {
        /// The angle from the joint frames' alignment.
        angle: kn_units::Radians,
        /// The rate of turn.
        rate: kn_units::RadiansPerSecond,
    },
    /// A slider.
    Sliding {
        /// The travel from the joint frames' alignment.
        travel: kn_units::Meters,
        /// The rate of travel.
        rate: kn_units::MetersPerSecond,
    },
}

/// A generalized force on a one-axis joint: a torque on a hinge, a force on a slider.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Effort {
    /// On a hinge.
    Torque(kn_units::NewtonMeters),
    /// On a slider.
    Force(kn_units::Newtons),
}

/// A motor's or an actuator's drive on a one-axis joint: an effort that falls in a straight line with the joint's
/// rate. The line is the network's own linearisation at the start of the step (`kn-net`'s port drive).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Drive {
    /// On a hinge: `τ = torque − damping · ω`.
    Torque {
        /// The torque at zero rate.
        torque: kn_units::NewtonMeters,
        /// The fall in torque per unit of rate.
        damping: kn_units::NewtonMeterSecondsPerRadian,
    },
    /// On a slider: `F = force − damping · v`.
    Force {
        /// The force at zero rate.
        force: kn_units::Newtons,
        /// The fall in force per unit of rate.
        damping: kn_units::NewtonSecondsPerMeter,
    },
}
