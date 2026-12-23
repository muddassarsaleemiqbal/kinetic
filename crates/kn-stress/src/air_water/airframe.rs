//! One light aircraft of AW5 (`air-water.md` §5.1), built as parts: a fuselage box carrying its wings, five control
//! surfaces each a body on its own hinge (two ailerons, the flaps, the elevator and the rudder), and a two-bladed
//! propeller, a spinning leaf on its shaft stepped by `kn_couple_air_water::RotorMount`.
//!
//! The aircraft is generic, not a built machine (R1): a four-seat single's proportions (11 m span, 1.5 m chord, AR
//! 7.3, 1,175 kg, about 135 kW at the shaft; the moments of inertia are a light single's, roll 1,300, pitch 1,850 and
//! yaw 2,700 kg·m², as in Roskam, *Airplane Flight Dynamics*, Part I, 1995, appendix B). Body axes: x ahead, y up, z
//! to starboard. A wing's own axes are x downstream, y along the span and z its lift's side, so the main wing and the
//! tailplane turn by `(−x, z, y)` and the fin by `(−x, y, −z)`.

use kn_aero_rotor::{Blade, Hub, MEASURED_INDUCED, Rotor, Twist, measured_slope, tip_factor};
use kn_aero_surface::{Flap, Section, Spar, Strip, Wing};
use kn_couple_air_water::{Mounted, RotorMount};
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointId, MassProperties, Material, Pose, Shape, World};
use kn_units::{KilogramMetersSquared, Kilograms, Meters, NewtonMetersPerRadian, Radians};

use super::heli::hinge;

/// The fuselage's box (length, height, width), m, and the airframe's mass without its surfaces and propeller, kg.
pub const FUSELAGE: (DVec3, f64) = (DVec3::new(8.0, 1.4, 1.2), 1_100.0);
/// The airframe's principal moments about x, y and z, kg·m².
const MOMENTS: [f64; 3] = [1_300.0, 2_700.0, 1_850.0];
/// The main wing: span, chord, m, strips, its quarter-chord's centre and its rigging incidence, rad.
pub const WING: (f64, f64, u32, DVec3, f64) = (11.0, 1.5, 12, DVec3::new(-0.25, -0.4, 0.0), 0.035);
/// The main wing's spar, each half built in where it leaves the fuselage: 8 kg a metre, bending at 7 Hz and twisting at 25 as a cantilever single's do
/// (estimates: its stiffness is set by those rates), about a line at 0.35 of the chord with its mass at 0.42. It breaks some 0.8 m or 11° out at the tip.
pub const SPAR: (Spar, Meters) = (
    Spar {
        mass: 8.0,
        inertia: 0.98,
        axis: 0.35,
        heavy: 0.42,
        bends: 7.2e5,
        twists: 2.35e5,
        damping: 0.01,
        breaks: [0.8, 0.2],
    },
    Meters::new(FUSELAGE.0.z / 2.0),
);
/// The tailplane: span, chord, m, strips, its quarter-chord's centre and its incidence, rad.
const TAIL: (f64, f64, u32, DVec3, f64) = (3.6, 0.9, 6, DVec3::new(-4.6, 0.2, 0.0), -0.02);
/// The fin: height, chord, m, strips and its quarter-chord's centre.
const FIN: (f64, f64, u32, DVec3) = (1.5, 1.1, 4, DVec3::new(-4.6, 1.45, 0.0));
/// The ailerons' and flaps' chord over the wing's; the elevator's and rudder's over the tail's.
const RATIOS: (f64, f64) = (0.25, 0.35);
/// The elevator's trim tab's chord over the tail's.
const TAB: f64 = 0.05;
/// Where on the half-span (from the centre, m) the flaps end and the ailerons start.
const FLAP_END: f64 = 2.8;
/// A control surface's mass, kg, and its (mass-balanced) moments, kg·m².
const SURFACE: (f64, f64) = (10.0, 0.8);
/// The propeller: radius, chord, m, blades, shaft speed, rad/s, its hub's place and the spinning assembly's polar
/// moment, kg·m² (propeller, spinner and crankshaft).
pub const PROPELLER: (f64, f64, u32, f64, DVec3, f64) = (0.95, 0.15, 2, 250.0, DVec3::new(4.3, 0.0, 0.0), 3.0);

/// The parts of one aircraft as built: the airframe, its wings, its surfaces' bodies and hinges, which strip of
/// which wing each surface moves, and the propeller.
pub struct Parts {
    /// The airframe.
    pub body: BodyId,
    /// The main wing, the tailplane and the fin.
    pub wings: Vec<Mounted>,
    /// Each surface's body and hinge: port aileron, starboard aileron, flaps, elevator, rudder.
    pub surfaces: Vec<(BodyId, JointId)>,
    /// `(wing, strip, surface)` for every strip with a flap.
    pub links: Vec<(usize, usize, usize)>,
    /// The propeller.
    pub propeller: RotorMount,
}

/// A light single's section, NACA 2412-like at a Reynolds number of 3.1 million (NACA TR-824): `a₀` 6.0, zero lift at −2°, stall at 1.6 and −1.2.
fn cambered() -> Section {
    Section {
        lift_slope: 6.0,
        zero_lift: Radians::new(-0.035),
        lift_max: 1.6,
        lift_min: -1.2,
        drag_min: 0.007,
        drag_lift: 0.006,
        moment: -0.05,
        thickness: 0.12,
        aspect: 7.3,
        reynolds: 3.1e6,
    }
}

/// The tail's symmetric section, NACA 0012-like at half of that, a tail's chord.
fn symmetric() -> Section {
    Section {
        zero_lift: Radians::new(0.0),
        lift_max: 1.3,
        lift_min: -1.3,
        moment: 0.0,
        aspect: 3.6,
        reynolds: 1.5e6,
        ..cambered()
    }
}

/// A rectangular wing of `(span, chord, strips)` with its strips' incidence `twist` and a flap of `ratio` on the
/// strips `flapped` picks by their control point's place along the span.
fn wing(
    (span, chord, count): (f64, f64, u32),
    section: Section,
    twist: f64,
    flapped: (f64, &dyn Fn(f64) -> bool),
) -> Wing {
    let plain = Wing::rectangular(Meters::new(span), Meters::new(chord), count, section);
    let strips: Vec<Strip> = plain
        .strips()
        .iter()
        .map(|s| {
            let at = s.start.y + (s.end.y - s.start.y) * s.control;
            let flap = flapped.1(at).then(|| Flap::new(flapped.0));
            Strip { twist: Radians::new(twist), flap, ..*s }
        })
        .collect();
    Wing::new(strips, DVec3::X)
}

/// The surface a main-wing strip at `y` along the span (wing axes, starboard positive) belongs to.
fn wing_surface(y: f64) -> Option<usize> {
    if y.abs() >= FLAP_END + 0.2 {
        Some(if y < 0.0 { 0 } else { 1 })
    } else if y.abs() <= FLAP_END && y.abs() >= 0.7 {
        Some(2)
    } else {
        None
    }
}

/// The three wings, mounted, and which strips the surfaces move.
fn wings() -> (Vec<Mounted>, Vec<(usize, usize, usize)>) {
    let flat = DQuat::from_mat3(&DMat3::from_cols(-DVec3::X, DVec3::Z, DVec3::Y));
    let upright = DQuat::from_mat3(&DMat3::from_cols(-DVec3::X, DVec3::Y, -DVec3::Z));
    let (span, chord, count, at, incidence) = WING;
    let main = wing((span, chord, count), cambered(), incidence, (RATIOS.0, &|y| wing_surface(y).is_some()));
    let (span, chord, count, at_tail, incidence) = TAIL;
    let mut tail = wing((span, chord, count), symmetric(), incidence, (RATIOS.1, &|_| true));
    (0..tail.strips().len()).for_each(|i| tail.fit_tab(i, TAB));
    let (span, chord, count, at_fin) = FIN;
    let fin = wing((span, chord, count), Section { aspect: 1.5, ..symmetric() }, 0.0, (RATIOS.1, &|_| true));
    let mut links = Vec::new();
    for (i, s) in main.strips().iter().enumerate() {
        if let Some(surface) = wing_surface(s.start.y + (s.end.y - s.start.y) * s.control) {
            links.push((0, i, surface));
        }
    }
    links.extend((0..tail.strips().len()).map(|i| (1, i, 3)));
    links.extend((0..fin.strips().len()).map(|i| (2, i, 4)));
    let mounted = vec![
        Mounted { wing: main, origin: at, turn: flat },
        Mounted { wing: tail, origin: at_tail, turn: flat },
        Mounted { wing: fin, origin: at_fin, turn: upright },
    ];
    (mounted, links)
}

/// A dynamic body of `shape` at `pose` with `mass` and principal moments `moments`, moving at `velocity` and
/// turning at `spin`, in collision group `group`.
pub(super) fn part(
    world: &mut World,
    (shape, pose): (Shape, Pose),
    (mass, moments): (f64, [f64; 3]),
    (velocity, spin): (DVec3, DVec3),
    group: u32,
) -> Option<BodyId> {
    let mut desc = BodyDesc::dynamic(shape, Material::ALUMINIUM, pose);
    desc.mass = Some(MassProperties {
        mass: Kilograms::new(mass),
        inertia: moments.map(KilogramMetersSquared::new),
        volume: shape.volume(),
    });
    desc.velocity = velocity;
    desc.angular_velocity = spin;
    let id = world.add_body(&desc).ok()?;
    world.set_group(id, group);
    Some(id)
}

/// The surfaces' hinge lines (a point and an axis, body axes) and their boxes' sizes, in the order of [`Parts`].
pub(super) fn hinges() -> [(DVec3, DVec3, DVec3); 5] {
    let (span, chord, _, at, _) = WING;
    let flap = RATIOS.0 * chord;
    let line = at.x + 0.25 * chord - chord + flap;
    let aileron = DVec3::new(flap, 0.04, span / 2.0 - FLAP_END - 0.2);
    let middle = (span / 2.0 + FLAP_END + 0.2) / 2.0;
    let (t_span, t_chord, _, t_at, _) = TAIL;
    let elevator = RATIOS.1 * t_chord;
    let (f_height, f_chord, _, f_at) = FIN;
    let rudder = RATIOS.1 * f_chord;
    [
        (DVec3::new(line, at.y, -middle), DVec3::Z, aileron),
        (DVec3::new(line, at.y, middle), DVec3::Z, aileron),
        (DVec3::new(line, at.y, 0.0), DVec3::Z, DVec3::new(flap, 0.04, 2.0 * FLAP_END)),
        (
            DVec3::new(t_at.x + 0.25 * t_chord - t_chord + elevator, t_at.y, 0.0),
            DVec3::Z,
            DVec3::new(elevator, 0.03, t_span),
        ),
        (
            DVec3::new(f_at.x + 0.25 * f_chord - f_chord + rudder, f_at.y, 0.0),
            DVec3::Y,
            DVec3::new(rudder, f_height, 0.03),
        ),
    ]
}

/// The propeller: two blades of a light single's, NACA 4412-like, twisted −0.6 rad over the radius.
fn propeller() -> Rotor {
    let (radius, chord, count, ..) = PROPELLER;
    // Measured at what its blades meet at three quarters of their length.
    let section = Section {
        lift_slope: 5.7,
        zero_lift: Radians::new(-0.07),
        lift_max: 1.3,
        aspect: 1.0e3,
        reynolds: 1.8e6,
        ..cambered()
    };
    let blade = Blade {
        radius: Meters::new(radius),
        chord: Meters::new(chord),
        count,
        root: 0.2,
        twist: Twist::Linear(Radians::new(-0.6)),
        section,
        slope: measured_slope(Meters::new(radius), Meters::new(chord)),
        induced: MEASURED_INDUCED,
    };
    Rotor {
        blade,
        hub: Hub::Rigid,
        inertia: KilogramMetersSquared::new(1.0),
        hinge: Meters::ZERO,
        spring: NewtonMetersPerRadian::new(0.0),
        precone: Radians::new(0.0),
        pitch_flap: 0.0,
        stop: Radians::new(0.3),
        tip: tip_factor(count, 0.006),
    }
}

/// The wing, the tailplane and the fin as far back as their surfaces' hinges, as boxes (size, m, and place on the airframe), to draw.
#[must_use]
pub fn planes() -> [(DVec3, DVec3); 3] {
    let fixed = |span: f64, chord: f64, ratio: f64, at: DVec3| {
        let kept = chord * (1.0 - ratio);
        (DVec3::new(kept, 0.1 * chord, span), DVec3::new(at.x + 0.25 * chord - 0.5 * kept, at.y, at.z))
    };
    let (height, chord, _, at) = FIN;
    let (fin, place) = fixed(height, chord, RATIOS.1, at);
    [
        fixed(WING.0, WING.1, RATIOS.0, WING.3),
        fixed(TAIL.0, TAIL.1, RATIOS.1, TAIL.3),
        (DVec3::new(fin.x, fin.z, fin.y), place),
    ]
}

impl Parts {
    /// An aircraft at `pose` moving at `velocity`, its propeller at speed, in collision group `group`.
    #[must_use]
    pub fn add(world: &mut World, pose: Pose, velocity: DVec3, group: u32) -> Option<Self> {
        let (size, mass) = FUSELAGE;
        let body = part(world, (Shape::cuboid(size), pose), (mass, MOMENTS), (velocity, DVec3::ZERO), group)?;
        let mut surfaces = Vec::with_capacity(5);
        for (line, axis, extent) in hinges() {
            let centre = line - DVec3::X * (extent.x / 2.0);
            let place = Pose::new(pose.transform_point(centre), pose.rotation);
            let moments = [SURFACE.1; 3];
            let id = part(world, (Shape::cuboid(extent), place), (SURFACE.0, moments), (velocity, DVec3::ZERO), group)?;
            let joint = hinge(world, (body, id), pose.transform_point(line), pose.rotation * axis)?;
            surfaces.push((id, joint));
        }
        let (.., speed, place, polar) = PROPELLER;
        let ahead = pose.rotation * DVec3::X;
        let at = Pose::new(pose.transform_point(place), pose.rotation);
        let cylinder = Shape::Cylinder { half_length: Meters::new(0.05), radius: Meters::new(0.3) };
        let leaf_pose = Pose::new(at.position, pose.rotation);
        let leaf = part(
            world,
            (cylinder, leaf_pose),
            (25.0, [polar, polar / 2.0, polar / 2.0]),
            (velocity, ahead * speed),
            group,
        )?;
        let shaft = hinge(world, (body, leaf), at.position, ahead)?;
        // Hub axes: z ahead along the shaft, x up.
        let hub = DQuat::from_mat3(&DMat3::from_cols(DVec3::Y, DVec3::Z, DVec3::X));
        let propeller = RotorMount::new(propeller(), body, leaf, shaft, Pose::new(place, hub), Radians::new(0.0));
        let (wings, links) = wings();
        Some(Self { body, wings, surfaces, links, propeller })
    }
}
