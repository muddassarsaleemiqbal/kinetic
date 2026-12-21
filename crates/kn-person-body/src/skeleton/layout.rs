//! The body laid out standing upright, arms hanging, feet flat under the hips: each segment's mass, inertia,
//! collider and place, and each joint's anchor and axis.
//!
//! Heights stack from the ground: the ankle at 0.039 H (Winter 2009, Fig. 4.1, after Drillis & Contini 1966), then
//! the shank, thigh, pelvis, torso and head. de Leva's lengths come from different landmarks and sum to 1.010 H over
//! the ankle, so the stack's lengths are scaled together to end at the vertex, H (`docs/decisions.md` §339). The
//! shoulders sit at 0.818 H (Winter, Fig. 4.1); the arms keep de Leva's lengths.
//!
//! Each segment's local frame has its x axis along its length (down a leg or an arm, up the trunk and head, forward
//! along a foot) and its z axis medio-lateral, so its principal inertia is `m (r L)²` about x (longitudinal), y
//! (transverse) and z (sagittal flexion). A collider is centred on its segment's centre of mass, as the multibody
//! world asks, and sized from `person-body-balance.md` §1.2's table scaled with stature.

use kn_geom::Shape;
use kn_math::{DQuat, DVec3, det};
use kn_units::{KilogramMetersSquared, Kilograms, Meters};

use super::{Joint, JointKind, Segment};
use crate::anthro::{Build, row};

/// The ankle's height over the stature (Winter 2009, Fig. 4.1).
const ANKLE_HEIGHT: f64 = 0.039;
/// The shoulder joints' height over the stature (Winter 2009, Fig. 4.1).
const SHOULDER_HEIGHT: f64 = 0.818;
/// The hip joint centres' spacing over the stature: estimate (`docs/decisions.md` §339).
const HIP_SPAN: f64 = 0.10;
/// The shoulder joint centres' spacing over the stature: estimate (`docs/decisions.md` §339).
const SHOULDER_SPAN: f64 = 0.20;
/// How far the heel lies behind the ankle, over the stature: 5.5 cm at 1.755 m (`prevalidate-person.md` §2.3;
/// estimate).
const HEEL_BEHIND_ANKLE: f64 = 0.0313;
/// The boot's width over the stature: 0.105 m at 1.755 m (`person-body-balance.md` §2.4).
const FOOT_WIDTH: f64 = 0.0598;
/// The reference stature the colliders' sizes are given at.
const REFERENCE_STATURE: f64 = 1.755;

/// Which side of the body.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Side {
    /// The left, towards −z.
    Left,
    /// The right, towards +z.
    Right,
}

impl Side {
    /// −1 for the left, +1 for the right.
    #[must_use]
    pub const fn sign(self) -> f64 {
        match self {
            Self::Left => -1.0,
            Self::Right => 1.0,
        }
    }
}

/// One segment as a rigid body, standing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SegmentBody {
    /// Which segment.
    pub segment: Segment,
    /// Its mass, gear included.
    pub mass: Kilograms,
    /// Its principal moments of inertia about its centre of mass, along its local x, y and z.
    pub inertia: [KilogramMetersSquared; 3],
    /// Its length.
    pub length: Meters,
    /// Its centre of mass, standing, relative to the ground point midway between the feet's ankles.
    pub centre: DVec3,
    /// Its local frame's orientation standing.
    pub rotation: DQuat,
    /// Its collider, centred on its centre of mass, in its local frame.
    pub shape: Shape,
}

/// One joint, standing.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct JointPlace {
    /// Which joint.
    pub joint: Joint,
    /// Ball or hinge.
    pub kind: JointKind,
    /// The anchor, standing, in the layout's frame.
    pub anchor: DVec3,
    /// A hinge's axis, world, with flexion positive about it; the medio-lateral axis for a ball.
    pub axis: DVec3,
}

/// The whole body laid out standing.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Layout {
    /// The build it was made from.
    pub build: Build,
    /// The segments, by [`Segment::index`].
    pub segments: [SegmentBody; 15],
    /// The joints, by [`Joint::index`].
    pub joints: [JointPlace; 14],
}

/// The heights of the stacked landmarks, m.
struct Stack {
    ankle: f64,
    knee: f64,
    hip: f64,
    omphalion: f64,
    cervicale: f64,
    vertex: f64,
    shoulder: f64,
    elbow: f64,
    wrist: f64,
    /// The scale on de Leva's stacked lengths.
    scale: f64,
}

impl Stack {
    fn new(build: &Build) -> Self {
        let h = build.stature().value();
        let len = |s: Segment| row(s).length_ratio * h;
        let ankle = ANKLE_HEIGHT * h;
        let stacked = [Segment::ShankLeft, Segment::ThighLeft, Segment::Pelvis, Segment::Torso, Segment::HeadNeck];
        let sum: f64 = stacked.iter().map(|s| len(*s)).sum();
        let scale = (h - ankle) / sum;
        let knee = ankle + scale * len(Segment::ShankLeft);
        let hip = knee + scale * len(Segment::ThighLeft);
        let omphalion = hip + scale * len(Segment::Pelvis);
        let cervicale = omphalion + scale * len(Segment::Torso);
        let vertex = cervicale + scale * len(Segment::HeadNeck);
        let shoulder = SHOULDER_HEIGHT * h;
        let elbow = shoulder - len(Segment::UpperArmLeft);
        let wrist = elbow - len(Segment::ForearmLeft);
        Self { ankle, knee, hip, omphalion, cervicale, vertex, shoulder, elbow, wrist, scale }
    }
}

/// Local x down the segment.
fn down() -> DQuat {
    DQuat::from_rotation_z(-core::f64::consts::FRAC_PI_2)
}

/// Local x up the segment.
fn up() -> DQuat {
    DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)
}

/// A capsule of overall length `length` and radius `radius` along local x.
fn capsule(length: f64, radius: f64) -> Shape {
    Shape::Capsule { half_length: Meters::new(det::max(0.5 * length - radius, 0.0)), radius: Meters::new(radius) }
}

impl Layout {
    /// `build` standing.
    #[must_use]
    pub fn standing(build: Build) -> Self {
        let st = Stack::new(&build);
        let segments = Segment::ALL.map(|s| segment_body(&build, &st, s));
        let joints = Joint::ALL.map(|j| joint_place(&build, &st, j));
        Self { build, segments, joints }
    }

    /// The segment `segment`.
    #[must_use]
    pub fn segment(&self, segment: Segment) -> Option<&SegmentBody> {
        self.segments.get(segment.index())
    }

    /// The joint `joint`.
    #[must_use]
    pub fn joint(&self, joint: Joint) -> Option<&JointPlace> {
        self.joints.get(joint.index())
    }

    /// The whole mass.
    #[must_use]
    pub fn mass(&self) -> Kilograms {
        Kilograms::new(self.segments.iter().map(|s| s.mass.value()).sum())
    }

    /// The whole body's centre of mass, standing.
    #[must_use]
    pub fn centre_of_mass(&self) -> DVec3 {
        let m = self.mass().value();
        let sum = self.segments.iter().fold(DVec3::ZERO, |acc, s| acc + s.centre * s.mass.value());
        if m > 0.0 { sum / m } else { DVec3::ZERO }
    }

    /// The ankle joints' spacing, m.
    #[must_use]
    pub fn stance_width(&self) -> Meters {
        let z = |j: Joint| self.joint(j).map_or(0.0, |p| p.anchor.z);
        Meters::new(z(Joint::AnkleRight) - z(Joint::AnkleLeft))
    }

    /// This layout with the feet `width` apart (ankle to ankle; the hips' own spacing, [`HIP_SPAN`] of the stature,
    /// when standing): each leg turned out about its hip joint, abducted, so its ankle lands half the width out from
    /// the middle, the foot moved with it and kept flat, and the body above the feet lowered so the ankles stay at
    /// their height. A width that the legs cannot reach (out past a right angle) leaves the layout as it is.
    #[must_use]
    pub fn with_stance(mut self, width: Meters) -> Self {
        for side in [Side::Left, Side::Right] {
            let ([hip, knee, ankle], [thigh, shank, foot]) = match side {
                Side::Left => (
                    [Joint::HipLeft, Joint::KneeLeft, Joint::AnkleLeft],
                    [Segment::ThighLeft, Segment::ShankLeft, Segment::FootLeft],
                ),
                Side::Right => (
                    [Joint::HipRight, Joint::KneeRight, Joint::AnkleRight],
                    [Segment::ThighRight, Segment::ShankRight, Segment::FootRight],
                ),
            };
            let (Some(h), Some(a)) = (self.joint(hip).map(|p| p.anchor), self.joint(ankle).map(|p| p.anchor)) else {
                continue;
            };
            let leg = h.y - a.y;
            let out = side.sign() * 0.5 * width.value() - h.z;
            if leg <= 0.0 || out.abs() >= leg {
                return self;
            }
            // About +x, a turn of α takes the ankle, `leg` below the hip, to `−leg sin α` across.
            let turn = DQuat::from_rotation_x(-det::asin(out / leg));
            for s in &mut self.segments {
                if s.segment == thigh || s.segment == shank {
                    s.centre = h + turn * (s.centre - h);
                    s.rotation = turn * s.rotation;
                }
            }
            let moved = h + turn * (a - h) - a;
            for p in &mut self.joints {
                if p.joint == knee {
                    p.anchor = h + turn * (p.anchor - h);
                    p.axis = turn * p.axis;
                } else if p.joint == ankle {
                    p.anchor += moved;
                }
            }
            for s in &mut self.segments {
                if s.segment == foot {
                    s.centre += DVec3::new(moved.x, 0.0, moved.z);
                }
            }
        }
        // The ankles rose as the legs turned out: lower everything but the feet back onto them.
        let rise =
            self.joint(Joint::AnkleLeft).map_or(0.0, |p| p.anchor.y) - ANKLE_HEIGHT * self.build.stature().value();
        let down = DVec3::new(0.0, rise, 0.0);
        for s in &mut self.segments {
            if !s.segment.is_foot() {
                s.centre -= down;
            }
        }
        for p in &mut self.joints {
            p.anchor -= down;
        }
        self
    }

    /// The boot sole's size: its length (heel to toe) and its width.
    #[must_use]
    pub fn sole(&self) -> (Meters, Meters) {
        let h = self.build.stature().value();
        (Meters::new(row(Segment::FootLeft).length_ratio * h), Meters::new(FOOT_WIDTH * h))
    }

    /// How far the heel lies behind the ankle.
    #[must_use]
    pub fn heel_behind_ankle(&self) -> Meters {
        Meters::new(HEEL_BEHIND_ANKLE * self.build.stature().value())
    }
}

/// The segment's side, if it has one.
fn side_of(segment: Segment) -> Option<Side> {
    match segment {
        Segment::UpperArmLeft
        | Segment::ForearmLeft
        | Segment::HandLeft
        | Segment::ThighLeft
        | Segment::ShankLeft
        | Segment::FootLeft => Some(Side::Left),
        Segment::UpperArmRight
        | Segment::ForearmRight
        | Segment::HandRight
        | Segment::ThighRight
        | Segment::ShankRight
        | Segment::FootRight => Some(Side::Right),
        Segment::Pelvis | Segment::Torso | Segment::HeadNeck => None,
    }
}

fn segment_body(build: &Build, st: &Stack, segment: Segment) -> SegmentBody {
    let h = build.stature().value();
    let k = h / REFERENCE_STATURE;
    let row = row(segment);
    let raw = row.length_ratio * h;
    let z = side_of(segment).map_or(0.0, |s| s.sign());
    let (hip_z, arm_z) = (z * 0.5 * HIP_SPAN * h, z * 0.5 * SHOULDER_SPAN * h);
    let c = row.com_fraction;
    let (length, centre, rotation, shape) = match segment {
        Segment::Pelvis => {
            let l = st.scale * raw;
            let shape = Shape::cuboid(DVec3::new(det::max(l, 0.18 * k), 0.22 * k, 0.34 * k));
            (l, DVec3::new(0.0, st.omphalion - c * l, 0.0), up(), shape)
        }
        Segment::Torso => {
            let l = st.scale * raw;
            (
                l,
                DVec3::new(0.0, st.cervicale - c * l, 0.0),
                up(),
                Shape::cuboid(DVec3::new(0.44 * k, 0.24 * k, 0.38 * k)),
            )
        }
        Segment::HeadNeck => {
            let l = st.scale * raw;
            (l, DVec3::new(0.0, st.vertex - c * l, 0.0), up(), capsule(0.25 * k, 0.095 * k))
        }
        Segment::UpperArmLeft | Segment::UpperArmRight => {
            (raw, DVec3::new(0.0, st.shoulder - c * raw, arm_z), down(), capsule(raw, 0.048 * k))
        }
        Segment::ForearmLeft | Segment::ForearmRight => {
            (raw, DVec3::new(0.0, st.elbow - c * raw, arm_z), down(), capsule(raw, 0.038 * k))
        }
        Segment::HandLeft | Segment::HandRight => {
            let shape = Shape::cuboid(DVec3::new(0.175 * k, 0.085 * k, 0.032 * k));
            (raw, DVec3::new(0.0, st.wrist - c * raw, arm_z), down(), shape)
        }
        Segment::ThighLeft | Segment::ThighRight => {
            let l = st.scale * raw;
            (l, DVec3::new(0.0, st.hip - c * l, hip_z), down(), capsule(l, 0.075 * k))
        }
        Segment::ShankLeft | Segment::ShankRight => {
            let l = st.scale * raw;
            (l, DVec3::new(0.0, st.knee - c * l, hip_z), down(), capsule(l, 0.052 * k))
        }
        Segment::FootLeft | Segment::FootRight => {
            let heel = -HEEL_BEHIND_ANKLE * h;
            let shape = Shape::cuboid(DVec3::new(raw, st.ankle, FOOT_WIDTH * h));
            (raw, DVec3::new(heel + c * raw, 0.5 * st.ankle, hip_z), DQuat::IDENTITY, shape)
        }
    };
    let mass = build.segment_mass(segment);
    let [sag, trans, long] = row.gyration;
    let moment = |r: f64| KilogramMetersSquared::new(mass.value() * (r * length) * (r * length));
    SegmentBody {
        segment,
        mass,
        inertia: [moment(long), moment(trans), moment(sag)],
        length: Meters::new(length),
        centre,
        rotation,
        shape,
    }
}

fn joint_place(build: &Build, st: &Stack, joint: Joint) -> JointPlace {
    let h = build.stature().value();
    let z = side_of(joint.child()).map_or(0.0, |s| s.sign());
    let (hip_z, arm_z) = (z * 0.5 * HIP_SPAN * h, z * 0.5 * SHOULDER_SPAN * h);
    let anchor = match joint {
        Joint::Lumbar => DVec3::new(0.0, st.omphalion, 0.0),
        Joint::Neck => DVec3::new(0.0, st.cervicale, 0.0),
        Joint::ShoulderLeft | Joint::ShoulderRight => DVec3::new(0.0, st.shoulder, arm_z),
        Joint::ElbowLeft | Joint::ElbowRight => DVec3::new(0.0, st.elbow, arm_z),
        Joint::WristLeft | Joint::WristRight => DVec3::new(0.0, st.wrist, arm_z),
        Joint::HipLeft | Joint::HipRight => DVec3::new(0.0, st.hip, hip_z),
        Joint::KneeLeft | Joint::KneeRight => DVec3::new(0.0, st.knee, hip_z),
        Joint::AnkleLeft | Joint::AnkleRight => DVec3::new(0.0, st.ankle, hip_z),
    };
    // Elbow flexion turns the forearm forward, about +z; knee flexion turns the shank back, about −z.
    let axis = match joint {
        Joint::KneeLeft | Joint::KneeRight => DVec3::NEG_Z,
        _ => DVec3::Z,
    };
    JointPlace { joint, kind: joint.kind(), anchor, axis }
}
