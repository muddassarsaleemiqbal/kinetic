//! One helicopter of AW3 (`air-water.md` §5.1): a fuselage box carrying a three-bladed articulated main rotor and a
//! two-bladed rigid tail rotor, each a spinning leaf on a hinge stepped by `kn_couple_air_water::RotorMount`
//! (blade-element loads with Pitt–Peters inflow and the blades' flap and lag, `kn_aero_rotor`), the main shaft held at its speed by
//! a governor's torque and the tail's geared to it, so that with the engine cut the air that turns the main rotor turns the
//! tail; the fuselage's six panels in the wind, and a simple autopilot on the swashplate and the pedals.
//!
//! The helicopter is generic, not a built machine (R1): its rotor follows Leishman's light-helicopter examples
//! (*Principles of Helicopter Aerodynamics*, 2nd ed., 2006: `R` 5 m, three blades, NACA 0012, −8° twist, Lock number
//! 8, tip speed 210 m/s), and its autopilot only keeps it flying long enough to be timed.

use kn_aero_rotor::lag::LagHinge;
use kn_aero_rotor::{Blade, Controls, Hub, MEASURED_INDUCED, Rotor, Twist, measured_slope, tip_factor};
use kn_aero_surface::{Section, Shape as AeroShape};
use kn_couple_air_water::{Medium, RotorMount, Wash};
use kn_math::{DMat3, DQuat, DVec3, det};
use kn_physics::{
    BodyDesc, BodyId, Burden, Drive, ExternalKind, JointDesc, JointId, JointKind, MassProperties, Material, Pose,
    RowSide, Shape, World,
};
use kn_units::{
    KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, NewtonMeterSecondsPerRadian, NewtonMeters,
    NewtonMetersPerRadian, Radians,
};

use super::aero::blow_through;

/// The fuselage: its box (length x, height y, width z), m, and its mass, kg.
const FUSELAGE: (DVec3, f64) = (DVec3::new(8.0, 2.0, 2.0), 1_700.0);
/// The main rotor: radius, chord, m, blades, shaft speed, rad/s, and the hub's place on the fuselage.
pub(super) const MAIN: (f64, f64, u32, f64, DVec3) = (5.0, 0.3, 3, 42.0, DVec3::new(0.0, 1.5, 0.0));
/// The main blades' drag hinges and their dampers: a sixth of the blades' own critical damping, this project's figure for a generic one.
pub(super) const DRAGS: LagHinge = LagHinge {
    damper: NewtonMeterSecondsPerRadian::new(2_500.0),
    spring: NewtonMetersPerRadian::new(0.0),
    stop: Radians::new(0.35),
};
/// The tail rotor: radius, chord, m, blades, shaft speed, rad/s, and the hub's place on the fuselage.
const TAIL: (f64, f64, u32, f64, DVec3) = (0.9, 0.15, 2, 210.0, DVec3::new(-6.5, 0.6, 0.0));
/// The governor: N·m per rad/s of droop, and the most torque, N·m, on the main shaft, which drives the tail's too.
const GOVERNOR: (f64, f64) = (3_000.0, 22_000.0);
/// The most torque a tail rotor's gears pass, N·m: more than it ever takes.
const GEARS: f64 = 5_000.0;
/// The trimmed collectives, rad: main rotor and tail rotor.
const TRIM: [f64; 2] = [0.16, 0.10];

/// What a helicopter is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Role {
    /// Flying forward in formation.
    Formation,
    /// Hovering in ground effect.
    Hover,
    /// Descending steeply into its own wake: the vortex ring state.
    Descent,
    /// Its engine cut, autorotating.
    Autorotation,
    /// On the ground with its rotors turning, its controls held still.
    Parked,
}

/// One helicopter.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Helicopter {
    /// What it is doing.
    pub role: Role,
    /// Its main rotor.
    pub main: RotorMount,
    /// Its tail rotor.
    pub tail: RotorMount,
    body: AeroShape,
    /// How far from its origin its fuselage's skin and its hubs reach, where the wash is asked.
    reach: Meters,
    /// The height it holds, m, and its heading, rad.
    hold: (f64, f64),
    /// Whether its engine still runs.
    pub engine: bool,
    /// The speed its governor holds the main shaft at, rad/s.
    pub governed: f64,
}

/// NACA 0012 with a stall at ±14°, for both rotors.
fn naca_0012() -> Section {
    Section {
        lift_slope: 5.73,
        zero_lift: Radians::new(0.0),
        lift_max: 1.4,
        lift_min: -1.4,
        drag_min: 0.01,
        drag_lift: 0.0,
        moment: 0.0,
        thickness: 0.12,
        aspect: 1.0e3,
        reynolds: 2.0e6,
    }
}

/// A rotor of `(radius, chord, blades)` on `hub`, twisted by `twist` rad, of Lock number 8.
fn rotor((radius, chord, count): (f64, f64, u32), twist: f64, hub: Hub) -> Rotor {
    let blade = Blade {
        radius: Meters::new(radius),
        chord: Meters::new(chord),
        count,
        root: 0.15,
        twist: Twist::Linear(Radians::new(twist)),
        section: naca_0012(),
        slope: measured_slope(Meters::new(radius), Meters::new(chord)),
        induced: MEASURED_INDUCED,
    };
    let mut out = Rotor {
        blade,
        hub,
        inertia: KilogramMetersSquared::new(1.0),
        hinge: Meters::ZERO,
        spring: NewtonMetersPerRadian::new(0.0),
        precone: Radians::new(0.0),
        pitch_flap: 0.0,
        stop: Radians::new(0.3),
        tip: tip_factor(count, 0.006),
    };
    out.inertia = KilogramMetersSquared::new(out.lock(KilogramsPerCubicMeter::new(1.225)) / 8.0);
    out
}

/// A dynamic body of `shape` at `pose` with `mass`, principal moments `inertia` and spin `spin`, in collision
/// group `group` so the helicopter's own bodies never touch each other.
fn body(
    world: &mut World,
    (shape, pose): (Shape, Pose),
    (mass, inertia): (f64, [f64; 3]),
    spin: DVec3,
    group: u32,
) -> Option<BodyId> {
    let mut desc = BodyDesc::dynamic(shape, Material::ALUMINIUM, pose);
    desc.mass = Some(MassProperties {
        mass: Kilograms::new(mass),
        inertia: inertia.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    });
    desc.angular_velocity = spin;
    desc.velocity = DVec3::ZERO;
    let id = world.add_body(&desc).ok()?;
    world.set_group(id, group);
    Some(id)
}

/// A hinge from `parent` to `child` about `axis` through `at`, world axes.
pub(super) fn hinge(world: &mut World, bodies: (BodyId, BodyId), at: DVec3, axis: DVec3) -> Option<JointId> {
    let desc = hinge_of(world, bodies, at, axis)?;
    world.add_joint(bodies.0, bodies.1, &desc).ok()
}

/// [`hinge`]'s joint, not yet made.
pub(super) fn hinge_of(world: &World, (parent, child): (BodyId, BodyId), at: DVec3, axis: DVec3) -> Option<JointDesc> {
    let (pp, pc) = (world.pose(parent)?, world.pose(child)?);
    let frame = DQuat::from_rotation_arc(DVec3::X, axis);
    let mut desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
    desc.anchor_parent = pp.inverse().transform_point(at);
    desc.frame_parent = pp.rotation.inverse() * frame;
    desc.anchor_child = pc.inverse().transform_point(at);
    desc.frame_child = pc.rotation.inverse() * frame;
    Some(desc)
}

/// Gears that hold the shaft `tail` at `ratio` of the speed of `main`; false if the world refuses them.
pub(super) fn gear(world: &mut World, main: JointId, tail: JointId, ratio: f64) -> bool {
    let sides = [RowSide::Joint { joint: main, j: DVec3::X * ratio }, RowSide::Joint { joint: tail, j: -DVec3::X }];
    world.add_external_row(&sides, ExternalKind::Bounded { cap: GEARS, slope: 0.0, rate: 0.0 }).is_ok()
}

/// A rotor's leaf of `(mass, polar moment)` spinning at `spin` about `axis` (world) through `at`, hinged to `carrier`.
fn leaf(
    world: &mut World,
    carrier: BodyId,
    (at, axis): (DVec3, DVec3),
    (mass, polar): (f64, f64),
    (spin, group): (f64, u32),
) -> Option<(BodyId, JointId)> {
    let shape = Shape::Cylinder { half_length: Meters::new(0.02), radius: Meters::new(0.3) };
    let pose = Pose::new(at, DQuat::from_rotation_arc(DVec3::X, axis));
    let id = body(world, (shape, pose), (mass, [polar, polar / 2.0, polar / 2.0]), axis * spin, group)?;
    let shaft = hinge(world, (carrier, id), at, axis)?;
    Some((id, shaft))
}

impl Helicopter {
    /// A helicopter doing `role` at `at`, level, heading along x, its rotors turning at speed, in collision group
    /// `group`.
    #[must_use]
    pub fn add(world: &mut World, role: Role, at: DVec3, group: u32) -> Option<Self> {
        Self::turning(world, role, at, group, 1.0)
    }

    /// [`Helicopter::add`]'s, its rotors turning at `share` of their speed and its governor set to hold them there.
    pub(super) fn turning(world: &mut World, role: Role, at: DVec3, group: u32, share: f64) -> Option<Self> {
        let (size, mass) = FUSELAGE;
        let i = |a: f64, b: f64| mass * (a * a + b * b) / 12.0;
        let moments = [i(size.y, size.z), i(size.x, size.z), i(size.x, size.y)];
        let fuselage = body(world, (Shape::cuboid(size), Pose::at(at)), (mass, moments), DVec3::ZERO, group)?;
        let (radius, chord, count, speed, place) = MAIN;
        let mut main_rotor = rotor((radius, chord, count), -8f64.to_radians(), Hub::Articulated);
        // Its flap hinges are a twenty-fifth of the radius out, as articulated heads have them.
        main_rotor.hinge = Meters::new(0.04 * radius);
        let polar = f64::from(count) * main_rotor.inertia.value();
        let (main_leaf, main_shaft) =
            leaf(world, fuselage, (at + place, DVec3::Y), (90.0, polar), (share * speed, group))?;
        // Hub axes: x aft (the fuselage's −x), z up the mast (its +y).
        let up = DQuat::from_mat3(&DMat3::from_cols(-DVec3::X, DVec3::Z, DVec3::Y));
        let main =
            RotorMount::new(main_rotor, fuselage, main_leaf, main_shaft, Pose::new(place, up), Radians::new(0.0))
                .on_drag_hinges(DRAGS);
        let (radius, chord, count, speed, place) = TAIL;
        let tail_rotor = rotor((radius, chord, count), 0.0, Hub::Rigid);
        let polar = f64::from(count) * tail_rotor.inertia.value();
        let (tail_leaf, tail_shaft) =
            leaf(world, fuselage, (at + place, DVec3::Z), (8.0, polar), (share * speed, group))?;
        if !gear(world, main_shaft, tail_shaft, speed / MAIN.3) {
            return None;
        }
        // Hub axes: z to starboard along the shaft, x aft.
        let side = DQuat::from_mat3(&DMat3::from_cols(-DVec3::X, -DVec3::Y, DVec3::Z));
        let tail =
            RotorMount::new(tail_rotor, fuselage, tail_leaf, tail_shaft, Pose::new(place, side), Radians::new(0.0));
        let body = AeroShape::cuboid(size, Meters::new(0.3));
        let reach =
            body.panels.iter().map(|p| p.centroid.length()).fold(MAIN.4.length().max(TAIL.4.length()), det::max);
        let reach = Meters::new(reach);
        Some(Self { role, main, tail, body, reach, hold: (at.y, 0.0), engine: true, governed: share * MAIN.3 })
    }

    /// Its fuselage's body.
    #[must_use]
    pub const fn fuselage(&self) -> BodyId {
        self.main.carrier
    }

    /// Cuts its engine: the governor stops, and the rotors turn on the air alone.
    pub fn cut(&mut self) {
        self.engine = false;
    }

    /// Flies the coming step in `medium` with its own `gust` (world axes, m/s) added to the wind: the autopilot's
    /// controls, the governor's torque, both rotors' loads and the wind on the fuselage. `ground` is the height of
    /// the ground or sea under it, and `wash` every rotor's, with its own main rotor's place there; its tail rotor's
    /// is the next.
    pub fn fly(
        &mut self,
        world: &mut impl Burden,
        medium: &Medium,
        gust: DVec3,
        (ground, (wash, place)): (f64, (&Wash, usize)),
    ) {
        let (Some(pose), Some((v, w))) = (world.pose(self.fuselage()), world.velocity(self.fuselage())) else { return };
        let air = Medium { wind: medium.wind + gust, ..*medium };
        let (main, pedal) = self.autopilot(pose, (v, w));
        let (droop, most) = GOVERNOR;
        let rate = match world.joint_motion(self.main.shaft) {
            Some(kn_physics::JointMotion::Turning { rate, .. }) => rate.value(),
            _ => MAIN.3,
        };
        let torque = if self.engine { det::clamp(droop * (self.governed - rate), 0.0, most) } else { 0.0 };
        let drive = Drive::Torque { torque: NewtonMeters::new(torque), damping: NewtonMeterSecondsPerRadian::new(0.0) };
        world.set_joint_drive(self.main.shaft, drive);
        let hub = pose.position.y + MAIN.4.y - ground;
        let near = (hub < 2.0 * MAIN.0).then_some(Meters::new(hub.max(0.5)));
        let level = Meters::new(ground);
        // Every rotor there is, asked once a step whether it blows on this machine at all.
        let wash = wash.within(pose.position, self.reach, level);
        let through = |own: usize, hub: DVec3| {
            let wind = air.wind + wash.at_rotor(Some(own), pose.transform_point(hub), level);
            Medium { wind, ..air }
        };
        let _ = self.main.load(world, &through(place, MAIN.4), &main, near);
        let _ = self.tail.load(world, &through(place + 1, TAIL.4), &pedal, None);
        let skin = (air.wind, air.density, air.viscosity);
        blow_through(world, self.fuselage(), &self.body, skin, &|at| wash.at(at, level));
    }

    /// The swashplate's and the pedals' settings for its role from its pose and motion `(v, w)`: collective on its
    /// climb rate, cyclic on its attitude toward the speed its role asks for, the tail's collective on its heading.
    /// The cyclic's and the pedal's signs were found by flying it (2026-12-18): with the hub turned as `add` turns it,
    /// positive sine pitches the nose up and positive cosine rolls to port.
    fn autopilot(&self, pose: Pose, (v, w): (DVec3, DVec3)) -> (Controls, Controls) {
        if self.role == Role::Parked {
            return (Controls::default(), Controls::default());
        }
        let back = pose.rotation.inverse();
        let (body_v, body_w) = (back * v, back * w);
        let (height, heading) = self.hold;
        let (climb, ahead) = match self.role {
            Role::Formation => (det::clamp(0.5 * (height - pose.position.y), -3.0, 3.0), 20.0),
            Role::Hover => (det::clamp(0.5 * (height - pose.position.y), -2.0, 2.0), 0.0),
            Role::Descent => (-7.0, 0.0),
            Role::Autorotation | Role::Parked => (-12.0, 15.0),
        };
        let lowest = if self.engine { 0.0 } else { 0.02 };
        let collective = det::clamp(TRIM[0] + 0.05 * (climb - v.y), lowest, 0.30);
        // Pitch nose-down to gather speed, roll level, both damped.
        let forward = pose.rotation * DVec3::X;
        let starboard = pose.rotation * DVec3::Z;
        let pitch = forward.y;
        let roll = -starboard.y;
        let want_pitch = det::clamp(-0.015 * (ahead - body_v.x), -0.2, 0.2);
        let want_roll = det::clamp(-0.05 * body_v.z, -0.25, 0.25);
        let sine = det::clamp(-0.6 * (pitch - want_pitch) - 0.3 * body_w.z, -0.12, 0.12);
        let cosine = det::clamp(0.6 * (roll - want_roll) + 0.3 * body_w.x, -0.12, 0.12);
        let course = det::atan2(-forward.z, forward.x);
        let off = det::atan2(det::sin(course - heading), det::cos(course - heading));
        let pedal = det::clamp(TRIM[1] - 0.8 * off - 0.4 * body_w.y, -0.2, 0.35);
        (
            Controls { collective: Radians::new(collective), cosine: Radians::new(cosine), sine: Radians::new(sine) },
            Controls { collective: Radians::new(pedal), ..Controls::default() },
        )
    }
}
/// The mast its main rotor turns on and the boom out to its tail's, which its collider leaves out, as boxes (size, m, and place), of a helicopter
/// at `pose`.
#[must_use]
pub(super) fn airframe(pose: &Pose) -> [(DVec3, Pose); 2] {
    let (size, hub, tail) = (FUSELAGE.0, MAIN.4, TAIL.4);
    let ends = [DVec3::new(-0.45 * size.x, 0.3 * size.y, 0.0), tail];
    let way = ends[1] - ends[0];
    let boom =
        Pose::new(0.5 * (ends[0] + ends[1]), DQuat::from_rotation_arc(DVec3::NEG_X, way.normalize_or(DVec3::NEG_X)));
    let high = hub.y - 0.5 * size.y;
    let mast = Pose::at(DVec3::new(hub.x, 0.5 * (hub.y + 0.5 * size.y), hub.z));
    [(DVec3::new(way.length(), 0.35, 0.28), pose.compose(&boom)), (DVec3::new(0.16, high, 0.16), pose.compose(&mast))]
}
