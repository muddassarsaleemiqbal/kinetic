//! The fifteen segments as one `kn-physics` tree, rooted at the pelvis, spawned at rest.

mod gains;
mod start;

use kn_math::{DQuat, DVec3, det};
use kn_person_balance::lipm::Stance;
use kn_person_body::{Joint, JointKind as Kind, Layout, Segment};
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, MassProperties, Material, Pose,
    RowSide, World,
};
use kn_units::{CubicMeters, Radians};

pub use gains::Gain;
pub(crate) use gains::is_arm;
pub(crate) use start::{Start, anchor};

use crate::fall::Senses;
use crate::step::{Gait, Landing};
use kn_person_balance::fall::{Fall, Mode, State};

/// A boot's sole on a dry hard floor: its own friction coefficient, so that with a floor of 0.7 the pair is 0.7
/// (`kn-physics` takes the geometric mean): estimate (`docs/decisions.md` §345).
pub const BOOT: Material = Material { friction: 0.7, ..Material::RUBBER };
/// Clothed limbs on the ground: estimate (`docs/decisions.md` §345).
pub const CLOTHED: Material = Material { friction: 0.5, ..Material::RUBBER };
/// How far past the range of motion a hinge's stop stands, so the drive and not the stop holds a straight knee or
/// elbow: 3°.
const STOP_MARGIN: f64 = 3.0 * core::f64::consts::PI / 180.0;

/// Why a person could not be put in the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SpawnError {
    /// The world refused a segment.
    Body,
    /// The world refused a joint or a drive row.
    Joint,
    /// Something solid stands between the hand and what it is put to.
    Blocked,
}

/// A person in the world.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Person {
    pub(crate) layout: Layout,
    pub(crate) bodies: [BodyId; 15],
    pub(crate) joints: [JointId; 14],
    /// Each joint's drive rows: three on a ball (flexion, abduction, twist), one on a hinge.
    pub(crate) rows: [[Option<ExternalRowId>; 3]; 14],
    /// Each joint's child's rotation relative to its parent at the spawn, `R_p⁻¹ R_c`.
    pub(crate) rest: [DQuat; 14],
    /// Each joint's drive axes in its parent's frame: flexion, abduction, twist.
    pub(crate) axes: [[DVec3; 3]; 14],
    pub(crate) gains: [Gain; 14],
    /// Each joint's drive while its leg swings free ([`Gain::swinging`]).
    pub(crate) swing_gains: [Gain; 14],
    /// Each joint's drive while its arm bears the body ([`Gain::bearing`]).
    pub(crate) bearing_gains: [Gain; 14],
    /// Where the person is in a step ([`crate::step`]).
    pub(crate) gait: Gait,
    /// Whether the person steps when the ankles and hips cannot hold the capture point.
    pub(crate) stepping: bool,
    /// The capture steps taken, and the last one's landing.
    pub(crate) steps: u32,
    pub(crate) landing: Option<Landing>,
    /// What each drive row was last set to, so it is set again only when that changes ([`crate::hold`]).
    pub(crate) set: [[Option<RowSet>; 3]; 14],
    /// The ankles' torques as last asked, low-passed ([`crate::stand`]); none before the first ask, which is taken
    /// whole, so a body spawned at rest carries its weight from its first step (`docs/decisions.md` §367).
    pub(crate) ankle_torques: [Option<DVec3>; 2],
    /// The hip strategy's pike: its direction along the heading and the time left of its hold and return, s.
    pub(crate) pike: (f64, f64),
    /// The pelvis's world rotation upright in quiet stance, facing the way the person faces: the spawn's heading,
    /// turned since as they turn ([`crate::walk`]).
    pub(crate) upright: DQuat,
    /// Each segment's world rotation at the spawn, turned since with [`Self::upright`].
    pub(crate) spawned: [DQuat; 15],
    /// The fall machine ([`crate::fall`]) and what its senses keep between steps.
    pub(crate) fall: Fall,
    pub(crate) senses: Senses,
    /// What the body reads its blows by ([`crate::blow`]).
    pub(crate) before: crate::blow::Before,
    /// What lies on their soles.
    #[serde(default)]
    pub(crate) soles: crate::soles::Soles,
    /// The machine's last answer.
    pub(crate) fall_mode: Mode,
    /// The support under the feet ([`crate::support`]).
    pub(crate) support: crate::support::Support,
    /// Each joint's anchor in its parent's frame.
    pub(crate) anchors: [DVec3; 14],
    /// Each foot's stance row, shank against the ground it stands on, and that ground ([`crate::hold`]).
    pub(crate) stance_rows: [Option<(ExternalRowId, BodyId)>; 2],
    /// Where each foot last bore ([`crate::stood`]).
    #[serde(default)]
    pub(crate) stood: [Option<crate::stood::Stood>; 2],
    /// How long they have stood still on both feet ([`crate::stood`]), s.
    #[serde(default)]
    pub(crate) still_for: f64,
    /// The stance knee's return from the dip a capture step's landing leaves it in ([`crate::step`]).
    pub(crate) rise: Option<crate::step::Rise>,
    /// How far the stance knee has brought the hip down for a capture step's foot to reach the ground, m.
    pub(crate) sink: f64,
    /// Each ankle's stop at the end of its dorsiflexion, and its axis as last set ([`crate::stop`]).
    pub(crate) stops: [Option<(ExternalRowId, DVec3)>; 2],
    /// The time since the push-up began, s ([`crate::getup`]).
    pub(crate) getup: Option<f64>,
    /// A climb over an edge under way ([`crate::mantle`]).
    pub(crate) mantle: Option<crate::mantle::Mantle>,
    /// A haul out of the water under way, with the hands' holds on the edge.
    #[serde(default)]
    pub(crate) haul: Option<crate::mantle::Haul>,
    /// Swimming, or treading water ([`crate::swim`]).
    pub(crate) swim: Option<crate::swim::Swim>,
    /// The roll from face up to face down under way, or gone through ([`crate::roll`]).
    pub(crate) roll: Option<crate::roll::Roll>,
    /// A drop's landing under way ([`crate::land`]).
    pub(crate) drop: Option<crate::land::Phase>,
    /// The next capture step is taken out of a landing.
    pub(crate) stumbles: bool,
    /// An item carried in the hands and its mass, kg, counted in the centre of mass the balance laws hold
    /// ([`Person::carry`]).
    pub(crate) carried: Option<(BodyId, f64)>,
    /// What the laws of one posture each ask for, while it is worked out ([`Person::at_one_look`]).
    #[serde(skip)]
    pub(crate) look: Option<Look>,
    /// A walk under way ([`crate::walk`]).
    pub(crate) walk: Option<crate::walk::Walk>,
    /// How low they crouch ([`crate::crouch`]).
    pub(crate) crouch: crate::crouch::Crouch,
    /// A jump asked for or under way ([`crate::leap`]).
    pub(crate) leap: Option<crate::leap::Leap>,
    /// A run under way ([`crate::run`]).
    pub(crate) run: Option<crate::run::Run>,
    /// How far ahead of the quiet-stance point the standing law leans the capture point, m: a walk's launch.
    pub(crate) lean: f64,
    /// The heading of the walk's step under way, or the last one ([`crate::walk`]); none before the first.
    pub(crate) course: Option<DVec3>,
    /// How far a push the hands brace against moves the standing law's equilibrium ahead, m ([`crate::brace`]).
    pub(crate) brace: f64,
    /// And how far to the left, for a load held out to one side ([`crate::haul`]).
    #[serde(default)]
    pub(crate) brace_across: f64,
    /// How far the hips are bent over one's work, and how far that asks for, rad ([`crate::stoop`]).
    #[serde(default)]
    pub(crate) bend: (f64, f64),
    /// How each arm at work was last held, shoulder, elbow and wrist, left then right, and at which of the world's steps ([`crate::stoop`]).
    #[serde(default)]
    pub(crate) worked: ([[Option<DQuat>; 3]; 2], u64),
    /// Each hand's reach trim, world, left then right, and the grip it was last asked for ([`crate::hands`]).
    pub(crate) reach_trim: [(DVec3, Option<DVec3>); 2],
    /// The water last put on the body, and the world's steps taken by then ([`crate::water`]).
    pub(crate) wading: Option<(crate::water::Water, u64)>,
    /// What that water lifts each segment with, N ([`Person::wet`]).
    pub(crate) lifted: [f64; 15],
    /// The way they were asked to face while they were down, for one who has not turned to it since ([`crate::walk`]).
    #[serde(default)]
    pub(crate) rose: Option<DVec3>,
    /// The breath held under water ([`crate::drown`]).
    pub(crate) drowning: crate::drown::Drowning,
}

/// A drive row as last set: its axis (world), its kind's parts, and the error it was set from.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct RowSet {
    pub(crate) axis: DVec3,
    pub(crate) stiffness: f64,
    pub(crate) damping: f64,
    pub(crate) least: f64,
    pub(crate) most: f64,
}

/// A body's pose standing, placed by `at`.
fn placed(at: &Pose, centre: DVec3, rotation: DQuat) -> Pose {
    Pose { position: at.transform_point(centre), rotation: at.rotation * rotation }
}

/// Where every segment of `layout` stands in quiet stance at `at` on a ground of normal `ground_normal`, as [`Person::spawn`] has
/// it; and `at` with the lean about the ankles and their height.
pub(crate) fn stands(layout: &Layout, at: Pose, ground_normal: DVec3) -> ([Pose; 15], (Pose, DQuat, DVec3)) {
    let tilt = DQuat::from_rotation_arc(at.rotation * DVec3::Y, ground_normal.normalize_or(DVec3::Y));
    // Leaned forward about the ankles into quiet stance, so the body spawns at rest where it will stand.
    let stance = Stance::of(layout);
    let lean = DQuat::from_axis_angle(DVec3::Z, -det::atan2(stance.lead.value(), stance.height.value()));
    let pivot = layout.joint(Joint::AnkleLeft).map_or(DVec3::ZERO, |p| DVec3::new(0.0, p.anchor.y, 0.0));
    let mut poses = [Pose::at(DVec3::ZERO); 15];
    for (pose, s) in poses.iter_mut().zip(layout.segments) {
        let (centre, rotation) = if s.segment.is_foot() {
            (s.centre, s.rotation)
        } else {
            (pivot + lean * (s.centre - pivot), lean * s.rotation)
        };
        *pose = placed(&at, centre, rotation);
    }
    for joint in [Joint::AnkleLeft, Joint::AnkleRight] {
        let (Some(place), Some(pose)) = (layout.joint(joint), poses.get_mut(joint.child().index())) else {
            continue;
        };
        let ankle = at.transform_point(place.anchor);
        *pose = Pose { position: ankle + tilt * (pose.position - ankle), rotation: tilt * pose.rotation };
    }
    (poses, (at, lean, pivot))
}

/// What a person's laws ask for again and again while the world stands still.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Look {
    /// The centre of mass and its velocity.
    centre: (DVec3, DVec3),
    /// What the left foot stands on, and the right.
    pub(crate) grounds: [Option<BodyId>; 2],
}

impl Person {
    /// Puts `layout` in `world` standing at rest in quiet stance (leaned forward about the ankles so its centre of
    /// mass stands 4 cm ahead of them, `docs/decisions.md` §341), its ground point between the ankles at `at`'s
    /// position, facing `at`'s rotation of +x. Each foot is turned about its ankle to lie flat on a ground of normal
    /// `ground_normal` (world; `Y` for level ground), the legs kept upright. Its segments are put in collision
    /// group `group`, so they never touch one another.
    ///
    /// # Errors
    ///
    /// A segment or a joint the world refuses.
    pub fn spawn(
        world: &mut World,
        layout: Layout,
        at: Pose,
        ground_normal: DVec3,
        group: u32,
    ) -> Result<Self, SpawnError> {
        Self::spawn_from(world, layout, (at, ground_normal), group, None)
    }

    /// [`Self::spawn`], begun from `start` where one is given: the same body, its joints' rests and its upright where it
    /// would have stood, its segments where `start` has them.
    pub(crate) fn spawn_from(
        world: &mut World,
        layout: Layout,
        (at, ground_normal): (Pose, DVec3),
        group: u32,
        start: Option<&Start>,
    ) -> Result<Self, SpawnError> {
        let (poses, (_, lean, pivot)) = stands(&layout, at, ground_normal);
        let now = start.map_or(poses, |s| s.poses(&layout, &(at, lean, pivot), &poses));
        let mut bodies = Vec::with_capacity(15);
        for (s, pose) in layout.segments.iter().zip(&now) {
            let material = if s.segment.is_foot() { BOOT } else { CLOTHED };
            let mass =
                MassProperties { mass: s.mass, inertia: s.inertia, volume: CubicMeters::new(s.shape.volume().value()) };
            let mut desc = BodyDesc::dynamic(s.shape, material, *pose).with_mass(mass);
            if let Some(start) = start {
                (desc.velocity, desc.angular_velocity) = start.velocity_at(pose.position);
            }
            let id = world.add_body(&desc).map_err(|_| SpawnError::Body)?;
            world.set_group(id, group);
            world.set_push_out(id, Some(crate::soles::PUSHED));
            bodies.push(id);
        }
        let bodies: [BodyId; 15] = bodies.try_into().map_err(|_| SpawnError::Body)?;
        let gains = Joint::ALL.map(|j| Gain::of(&layout, j));
        let swing_gains = Joint::ALL.map(|j| Gain::swinging(&layout, j));
        let bearing_gains = Joint::ALL.map(|j| Gain::bearing(&layout, j));
        let mut joints = Vec::with_capacity(14);
        let (mut rows, mut rest, mut axes) = ([[None; 3]; 14], [DQuat::IDENTITY; 14], [[DVec3::ZERO; 3]; 14]);
        let mut anchors = [DVec3::ZERO; 14];
        for joint in Joint::ALL {
            let i = joint.index();
            let made = join(world, &layout, &bodies, &gains, joint, &(at, lean, pivot), &poses)?;
            joints.push(made.id);
            if let (Some(r), Some(rs), Some(ax), Some(an)) =
                (rows.get_mut(i), rest.get_mut(i), axes.get_mut(i), anchors.get_mut(i))
            {
                *r = made.rows;
                *rs = made.rest;
                *ax = made.axes;
                *an = made.anchor;
            }
        }
        let joints: [JointId; 14] = joints.try_into().map_err(|_| SpawnError::Joint)?;
        let mut person = Self {
            layout,
            bodies,
            joints,
            rows,
            rest,
            axes,
            gains,
            swing_gains,
            bearing_gains,
            gait: Gait::Standing,
            stepping: true,
            steps: 0,
            landing: None,
            set: [[None; 3]; 14],
            ankle_torques: [None; 2],
            pike: (0.0, 0.0),
            upright: poses.first().map_or(DQuat::IDENTITY, |p| p.rotation),
            spawned: poses.map(|p| p.rotation),
            fall: crate::fall::machine(world),
            senses: Senses::default(),
            fall_mode: Mode { state: State::Standing, stiffness: 1.0, damping_ratio: 1.0, stuck: false, limp: false },
            before: crate::blow::Before::default(),
            soles: crate::soles::Soles::default(),
            support: crate::support::Support::default(),
            anchors,
            stance_rows: [None; 2],
            stood: [None; 2],
            still_for: 0.0,
            rise: None,
            sink: 0.0,
            stops: [None; 2],
            getup: None,
            mantle: None,
            haul: None,
            swim: None,
            roll: None,
            drop: None,
            stumbles: false,
            walk: None,
            run: None,
            leap: None,
            crouch: crate::crouch::Crouch::default(),
            lean: 0.0,
            course: None,
            carried: None,
            look: None,
            reach_trim: [(DVec3::ZERO, None); 2],
            brace: 0.0,
            brace_across: 0.0,
            bend: (0.0, 0.0),
            worked: ([[None; 3]; 2], 0),
            wading: None,
            lifted: [0.0; 15],
            rose: None,
            drowning: crate::drown::Drowning::default(),
        };
        person.add_stops(world);
        Ok(person)
    }

    /// How far their trunk is bent forward from standing, rad: what [`crate::stoop`] has set it to.
    #[must_use]
    pub const fn bent(&self) -> f64 {
        self.bend.0
    }

    /// The layout it was made from.
    #[must_use]
    pub fn layout(&self) -> &Layout {
        &self.layout
    }

    /// The segment's body.
    #[must_use]
    pub fn body(&self, segment: Segment) -> Option<BodyId> {
        self.bodies.get(segment.index()).copied()
    }

    /// The joint's world joint.
    #[must_use]
    pub fn joint(&self, joint: Joint) -> Option<JointId> {
        self.joints.get(joint.index()).copied()
    }

    /// The whole body's centre of mass and its velocity, world, with what it carries.
    #[must_use]
    pub fn centre_of_mass(&self, world: &World) -> (DVec3, DVec3) {
        self.look.map_or_else(|| self.centre_of(world, |_| true), |look| look.centre)
    }

    /// Works out what `look` does at `world` as it stands, the centre of mass and what each foot stands on found once for all of it.
    pub(crate) fn at_one_look<T>(&mut self, world: &World, look: impl FnOnce(&mut Self) -> T) -> T {
        let before = self.look;
        let grounds = [Segment::FootLeft, Segment::FootRight].map(|foot| self.ground_under(world, foot));
        self.look = Some(Look { centre: self.centre_of_mass(world), grounds });
        let out = look(self);
        self.look = before;
        out
    }

    /// The centre of mass and velocity of the body above the ankles: what the ankles balance. The feet are left
    /// out: their contact's chatter is in their velocities, not in the body's motion.
    #[must_use]
    pub fn centre_above_ankles(&self, world: &World) -> (DVec3, DVec3) {
        self.centre_of(world, |s| !s.is_foot())
    }

    fn centre_of(&self, world: &World, keep: impl Fn(Segment) -> bool) -> (DVec3, DVec3) {
        let (mut x, mut v, mut m) = (DVec3::ZERO, DVec3::ZERO, 0.0);
        for (s, &b) in self.layout.segments.iter().zip(&self.bodies).filter(|(s, _)| keep(s.segment)) {
            let mass = s.mass.value();
            if let (Some(p), Some((lin, _))) = (world.pose(b), world.velocity(b)) {
                x += p.position * mass;
                v += lin * mass;
                m += mass;
            }
        }
        if let Some((b, mass)) = self.carried
            && let (Some(p), Some((lin, _))) = (world.pose(b), world.velocity(b))
        {
            x += p.position * mass;
            v += lin * mass;
            m += mass;
        }
        if m > 0.0 { (x / m, v / m) } else { (DVec3::ZERO, DVec3::ZERO) }
    }

    /// Counts `item` (a body and its mass) as carried: its mass joins the centre of mass the balance laws hold and
    /// the weight the feet carry (`person-motion-interaction.md` §3.3); none puts it down.
    pub fn carry(&mut self, item: Option<(BodyId, kn_units::Kilograms)>) {
        self.carried = item.map(|(b, m)| (b, m.value()));
    }

    /// The carried item's mass, kg (0 carrying nothing).
    #[must_use]
    pub fn carried_mass(&self) -> f64 {
        self.carried.map_or(0.0, |(_, m)| m)
    }

    /// The whole body's kinetic energy per kilogram, J/kg.
    #[must_use]
    pub fn kinetic_per_kg(&self, world: &World) -> f64 {
        self.kinetic_per_kg_on(world, None)
    }

    /// [`Person::kinetic_per_kg`] over the body `ground` (none: over the world): each segment's velocity less the
    /// ground's at the segment's centre, and its rate of turn less the ground's.
    #[must_use]
    pub fn kinetic_per_kg_on(&self, world: &World, ground: Option<BodyId>) -> f64 {
        let frame = ground.and_then(|g| Some((world.pose(g)?.position, world.velocity(g)?)));
        let (mut e, mut m) = (0.0, 0.0);
        for (s, &b) in self.layout.segments.iter().zip(&self.bodies) {
            let mass = s.mass.value();
            if let (Some(p), Some((lin, ang))) = (world.pose(b), world.velocity(b)) {
                let (lin, ang) = match frame {
                    Some((at, (v, w))) => (lin - v - w.cross(p.position - at), ang - w),
                    None => (lin, ang),
                };
                let local = p.rotation.inverse() * ang;
                let i = s.inertia.map(|x| x.value());
                let [a, b2, c] = i;
                e += 0.5 * mass * lin.length_squared()
                    + 0.5 * (a * local.x * local.x + b2 * local.y * local.y + c * local.z * local.z);
                m += mass;
            }
        }
        if m > 0.0 { e / m } else { 0.0 }
    }
}

/// A joint as joined: its id, drive rows, rest rotation and drive axes.
struct Joined {
    id: JointId,
    anchor: DVec3,
    rows: [Option<ExternalRowId>; 3],
    rest: DQuat,
    axes: [DVec3; 3],
}

/// Joins `joint`'s parent and child where they stand, and adds its drive rows.
fn join(
    world: &mut World,
    layout: &Layout,
    bodies: &[BodyId; 15],
    gains: &[Gain; 14],
    joint: Joint,
    &(at, lean, pivot): &(Pose, DQuat, DVec3),
    poses: &[Pose; 15],
) -> Result<Joined, SpawnError> {
    let i = joint.index();
    let place = layout.joint(joint).copied().ok_or(SpawnError::Joint)?;
    let (p, c) = (joint.parent().index(), joint.child().index());
    let (Some(pp), Some(pc), Some(&bp), Some(&bc)) = (poses.get(p), poses.get(c), bodies.get(p), bodies.get(c)) else {
        return Err(SpawnError::Joint);
    };
    // The ankles sit on the lean's pivot line; every other joint leans with the body.
    let anchor = at.transform_point(pivot + lean * (place.anchor - pivot));
    let axis = at.rotation * (lean * place.axis);
    let kind = match place.kind {
        Kind::Hinge => {
            let r = kn_person_body::limits::range(joint).flexion;
            JointKind::Hinge {
                limits: Some([Radians::new(r[0].value() - STOP_MARGIN), Radians::new(r[1].value() + STOP_MARGIN)]),
            }
        }
        Kind::Ball => JointKind::Ball,
    };
    let frame = DQuat::from_rotation_arc(DVec3::X, axis.normalize_or(DVec3::Z));
    let mut desc = JointDesc::new(kind, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pp.inverse().transform_point(anchor);
    desc.frame_parent = pp.rotation.inverse() * frame;
    desc.anchor_child = pc.inverse().transform_point(anchor);
    desc.frame_child = pc.rotation.inverse() * frame;
    let id = world.add_joint(bp, bc, &desc).map_err(|_| SpawnError::Joint)?;
    let rest = pp.rotation.inverse() * pc.rotation;
    // Flexion about the joint's own axis (the knee's −z, the trunk's −z, the rest's +z), abduction about the
    // forward axis, twist about the vertical, all as they stand, in the parent's frame.
    let flex = match joint {
        Joint::Lumbar | Joint::Neck => -(at.rotation * DVec3::Z),
        _ => axis,
    };
    let axes =
        [flex, at.rotation * (lean * DVec3::X), at.rotation * (lean * DVec3::Y)].map(|a| pp.rotation.inverse() * a);
    let mut rows = [None; 3];
    let count = if matches!(place.kind, Kind::Hinge) { 1 } else { 3 };
    for (k, (slot, a)) in rows.iter_mut().zip(axes).enumerate().take(count) {
        let j = if count == 1 { DVec3::X } else { pp.rotation * a };
        let g = gains.get(i).ok_or(SpawnError::Joint)?;
        let (least, most) = g.caps(k);
        let row = ExternalKind::Compliant { stiffness: g.stiffness, damping: g.damping, position: 0.0, least, most };
        *slot = Some(world.add_external_row(&[RowSide::Joint { joint: id, j }], row).map_err(|_| SpawnError::Joint)?);
    }
    Ok(Joined { id, anchor: desc.anchor_parent, rows, rest, axes })
}
