//! Goland's wing (Goland, "The flutter of a uniform cantilever wing", *J. Appl. Mech.* 12(4), 1945; Goland and Luke, 15(1), 1948), the published case of a
//! wing that bends and twists.

use kn_aero_surface::{Flap, Ice, Section, Strip, Wing};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{
    BodyDesc, BodyId, Bushing, Compliance, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World,
};
use kn_units::{
    KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMetersPerRadian,
    NewtonsPerMeter, PascalSeconds, Radians,
};

use super::SprungWing;
use crate::Medium;

/// The half span and the chord, m; the mass, kg/m, and its moment about the axis the wing twists about, kg·m; the bending and twisting stiffness,
/// N·m²; and where that axis and the mass's middle lie, shares of the chord.
const SPAN: (f64, f64) = (6.096, 1.8288);
const MASS: (f64, f64) = (35.71, 8.64);
const STIFF: (f64, f64) = (9.77e6, 0.99e6);
const AXIS: (f64, f64) = (0.33, 0.43);

/// Sea-level air in a wind, its sound so fast that it does not press together: neither Goland's nor Theodorsen's does.
fn medium(wind: DVec3) -> Medium {
    Medium {
        wind,
        density: KilogramsPerCubicMeter::new(1.225),
        viscosity: PascalSeconds::new(1.789e-5),
        sound: MetersPerSecond::new(1.0e6),
    }
}

/// Steps the world `count` times by `step`, which gives a place, and from the third part on finds the rate that place swings at, rad/s, and the rate the
/// swings grow at, 1/s.
fn swings(world: &mut World, count: u32, mut step: impl FnMut(&mut World) -> f64) -> (f64, f64) {
    let h = world.settings().step.value();
    let mut peaks: Vec<(f64, f64)> = Vec::new();
    let mut held = [0.0; 3];
    for k in 1..count {
        held = [held[1], held[2], step(world)];
        if k > count / 3 && held[1] > held[0] && held[1] >= held[2] && held[1] > 0.0 {
            // The peak of the parabola through the three.
            let (a, b) = (0.5 * (held[0] + held[2]) - held[1], 0.5 * (held[2] - held[0]));
            peaks.push((h * (f64::from(k) - b / (2.0 * a)), held[1] - b * b / (4.0 * a)));
        }
    }
    let (first, last) = (peaks[0], peaks[peaks.len() - 1]);
    let (over, turns) = (last.0 - first.0, f64::from(u32::try_from(peaks.len() - 1).unwrap()));
    (core::f64::consts::TAU * turns / over, det::ln(last.1 / first.1) / over)
}

/// What the wing's root is on.
#[derive(Clone, Copy, PartialEq)]
enum Root {
    /// Nothing moves it, in a wind.
    Held,
    /// A block of 100 t that flies through still air.
    Flies,
}

/// The wing in eight panels, its chord along x and its span along y, no gravity, nose up by `nose`, in air that passes it at `speed`: strip theory, as
/// Goland took it.
fn goland((speed, root): (f64, Root), substeps: usize, nose: f64) -> (World, SprungWing, Vec<BodyId>, Medium) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, substeps, ..Settings::default() });
    let (span, chord) = SPAN;
    let count = 8_u32;
    let l = span / f64::from(count);
    let velocity = if root == Root::Flies { DVec3::X * -speed } else { DVec3::ZERO };
    let (axis, middle) = ((AXIS.0 - 0.25) * chord, (AXIS.1 - 0.25) * chord);
    let block = Shape::cuboid(DVec3::splat(10.0));
    let heavy = MassProperties {
        mass: Kilograms::new(1.0e5),
        inertia: [KilogramMetersSquared::new(1.0e6); 3],
        volume: block.volume(),
    };
    let pose = Pose::new(DVec3::new(0.0, -5.0, 0.0), DQuat::IDENTITY);
    let mut last = world
        .add_body(&if root == Root::Held {
            BodyDesc::fixed(block, Material::STEEL, pose)
        } else {
            BodyDesc { velocity, ..BodyDesc::dynamic(block, Material::STEEL, pose).with_mass(heavy) }
        })
        .unwrap();
    let mut from = DVec3::new(axis, 5.0, 0.0);
    let (mut bodies, mut strips) = (Vec::new(), Vec::new());
    for i in 0..count {
        let at = l * f64::from(i);
        let shape = Shape::cuboid(DVec3::new(chord, l, 0.1));
        let mass = MASS.0 * l;
        let long = mass * l * l / 12.0;
        let pitch = (MASS.1 - MASS.0 * (middle - axis) * (middle - axis)) * l;
        let pose = Pose::new(DVec3::new(middle, at + 0.5 * l, 0.0), DQuat::IDENTITY);
        let desc = MassProperties {
            mass: Kilograms::new(mass),
            inertia: [long, pitch, pitch + long].map(KilogramMetersSquared::new),
            volume: shape.volume(),
        };
        let desc = BodyDesc { velocity, ..BodyDesc::dynamic(shape, Material::ALUMINIUM, pose).with_mass(desc) };
        let body = world.add_body(&desc).unwrap();
        world.set_group(body, 1);
        // Half a panel's bend and twist at the root, a whole one's between two.
        let share = if i == 0 { 2.0 } else { 1.0 } / l;
        let bushing = Bushing {
            linear: [NewtonsPerMeter::new(1.0e9); 3],
            // The joint's x goes along the span, its y forward and its z up.
            angular: [STIFF.1 * share, STIFF.0 * share, 50.0 * STIFF.0 * share].map(NewtonMetersPerRadian::new),
            ..Bushing::default()
        };
        let to = DVec3::new(axis - middle, -0.5 * l, 0.0);
        world.add_joint(last, body, &JointDesc::new(JointKind::Bushing(bushing), from, to, DVec3::Y)).unwrap();
        strips.push(Strip {
            start: DVec3::Y * at,
            end: DVec3::Y * (at + l),
            control: 0.5,
            chord: Meters::new(chord),
            twist: Radians::new(nose),
            section: Section::thin(0.0),
            flap: None,
            ice: Ice::default(),
        });
        bodies.push(body);
        (last, from) = (body, DVec3::new(axis - middle, 0.5 * l, 0.0));
    }
    let wing = Wing::by_strips(strips, DVec3::X);
    let wing = SprungWing::new(&world, wing, Pose::IDENTITY, &bodies).unwrap();
    let medium = medium(DVec3::X * speed + velocity);
    (world, wing, bodies, medium)
}

/// How far the tip panel's middle is off the wing as rigged, up, m, and how far it is twisted nose up, rad.
fn tip(world: &World, bodies: &[BodyId]) -> (f64, f64) {
    let pose = world.pose(bodies[bodies.len() - 1]).unwrap();
    let nose = pose.rotation * DVec3::NEG_X;
    (pose.position.z, det::asin(nose.z))
}

/// The rate the wing's tip swings at, rad/s, and the rate that grows at, 1/s, struck at the tip and followed from 0.5 to 1.5 s.
fn swing((speed, root): (f64, Root), substeps: usize) -> (f64, f64) {
    let (mut world, mut wing, bodies, medium) = goland((speed, root), substeps, 0.0);
    let end = bodies[bodies.len() - 1];
    world.apply_force(end, DVec3::Z * 2_000.0, world.pose(end).unwrap().position);
    swings(&mut world, 360, |world| {
        wing.load(world, &medium, &|_| DVec3::ZERO);
        world.step();
        tip(world, &bodies).0
    })
}

/// Its swings die at 134 m/s and grow at 141 m/s; between them it flutters at the published 137.2 m/s (Goland and Luke's solution of Theodorsen's
/// equations) to 1 % with four substeps, to 2.5 % with one, whose springs and damping are met a whole step late, and the same where it flies through
/// still air, though the physics then makes far more of the air it moves. It swings then at the published 70.7 rad/s, to 3.5 % and 5.5 %.
#[test]
fn golands_wing_flutters_at_its_published_speed() {
    for (root, substeps, within) in
        [(Root::Held, 4, (0.01, 0.035)), (Root::Held, 1, (0.025, 0.055)), (Root::Flies, 1, (0.025, 0.055))]
    {
        let (slow, fast) = (swing((134.0, root), substeps), swing((141.0, root), substeps));
        assert!(slow.1 < 0.0 && fast.1 > 0.0, "{slow:?} {fast:?}");
        let share = slow.1 / (slow.1 - fast.1);
        let (speed, rate) = (134.0 + 7.0 * share, fast.0);
        assert!((speed / 137.2 - 1.0).abs() < within.0, "{substeps}: {speed} m/s");
        assert!((rate / 70.7 - 1.0).abs() < within.1, "{substeps}: {rate} rad/s");
    }
}

/// Rigged 1° nose up at 80 m/s its lift, 0.08 of the chord ahead of the axis, twists it further until its stiffness holds: by hand
/// `θ(y) = α (cos λy + tan λL sin λy − 1)`, `λ² = q c e 2π / GJ` (Bisplinghoff, Ashley and Halfman, *Aeroelasticity*, 1955, §8-2), 0.1372 of the
/// degree at the tip panel's middle.
#[test]
fn a_lifting_wing_twists_as_its_stiffness_says() {
    let nose = 1.0_f64.to_radians();
    let (mut world, mut wing, bodies, medium) = goland((80.0, Root::Held), 1, nose);
    let mut twist = 0.0;
    for k in 0..480 {
        wing.load(&mut world, &medium, &|_| DVec3::ZERO);
        world.step();
        twist += if k >= 360 { tip(&world, &bodies).1 / 120.0 } else { 0.0 };
    }
    let (span, chord) = SPAN;
    let q = 0.5 * 1.225 * 80.0 * 80.0;
    let lambda = det::sqrt(q * chord * (AXIS.0 - 0.25) * chord * core::f64::consts::TAU / STIFF.1);
    let (root, out) = (lambda * span, lambda * span * 15.0 / 16.0);
    let hand = nose * (det::cos(out) + det::sin(root) / det::cos(root) * det::sin(out) - 1.0);
    assert!((twist / hand - 1.0).abs() < 0.01, "{twist} against {hand}");
}

/// Conner, Tang, Dowell and Virgin's section ("Nonlinear behavior of a typical airfoil section with control surface freeplay", *J. Fluids Struct.* 11(1),
/// 1997), a metre of it but for its span: the half chord and the span, m; the whole mass that heaves, the wing's and the flap's, kg; the static moments
/// about the pitching axis and the flap's hinge, kg·m, and the moments of inertia, kg·m²; and the springs that hold the heave, the pitch and the flap.
/// It pitches about its quarter chord, and the flap is its last quarter.
const SECTION: (f64, f64) = (0.127, 0.52);
const MASSES: [f64; 3] = [3.3843, 1.2090, 0.3576];
const MOMENTS: ([f64; 2], [f64; 2]) = ([0.085_87, 0.003_95], [0.013_47, 0.000_326_4]);
const SPRINGS: [f64; 3] = [2_818.8, 37.3, 3.9];

/// The rate its flap swings at, rad/s, and the rate that grows at, 1/s, in a wind of `speed`.
fn flapping(speed: f64) -> (f64, f64) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let (b, span) = SECTION;
    let ([s_wing, s_flap], [i_wing, i_flap]) = MOMENTS;
    let [all, wing, flap] = MASSES;
    // Where the flap's and the wing's own middles are behind the axis, and their moments of inertia about them.
    let hinge = b;
    let at_flap = hinge + s_flap / flap;
    let own_flap = i_flap - s_flap * s_flap / flap;
    let at_wing = (s_wing - flap * at_flap) / wing;
    let own_wing = i_wing - own_flap - flap * at_flap * at_flap - wing * at_wing * at_wing;
    let mut part = |x: f64, long: f64, mass: f64, inertia: f64| {
        let shape = Shape::cuboid(DVec3::new(long, span, 0.02));
        let props = MassProperties {
            mass: Kilograms::new(mass * span),
            inertia: [0.02, inertia * span, 0.02].map(KilogramMetersSquared::new),
            volume: shape.volume(),
        };
        let pose = Pose::at(DVec3::X * x);
        let body = world.add_body(&BodyDesc::dynamic(shape, Material::ALUMINIUM, pose).with_mass(props)).unwrap();
        world.set_group(body, 1);
        body
    };
    let blocks = part(0.0, 0.05, all - wing - flap, 0.01);
    let body = part(at_wing, 1.5 * b, wing, own_wing);
    let aileron = part(at_flap, 0.5 * b, flap, own_flap);
    let wall = BodyDesc::fixed(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::at(DVec3::Y * 5.0));
    let wall = world.add_body(&wall).unwrap();
    world.set_group(wall, 1);
    let sprung = |stiffness: f64| Compliance {
        linear_stiffness: NewtonsPerMeter::new(stiffness * span),
        angular_stiffness: NewtonMetersPerRadian::new(stiffness * span),
        ..Compliance::default()
    };
    let slide = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Y * -5.0, DVec3::ZERO, DVec3::Z);
    world.add_joint(wall, blocks, &slide.with_compliance(sprung(SPRINGS[0]))).unwrap();
    let pitch = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::X * -at_wing, DVec3::Y);
    world.add_joint(blocks, body, &pitch.with_compliance(sprung(SPRINGS[1]))).unwrap();
    let (from, to) = (DVec3::X * (hinge - at_wing), DVec3::X * (hinge - at_flap));
    let turn = JointDesc::new(JointKind::Hinge { limits: None }, from, to, DVec3::Y);
    world.add_joint(body, aileron, &turn.with_compliance(sprung(SPRINGS[2]))).unwrap();
    let strip = Strip {
        start: DVec3::Y * (-0.5 * span),
        end: DVec3::Y * (0.5 * span),
        control: 0.5,
        chord: Meters::new(2.0 * b),
        twist: Radians::new(0.0),
        section: Section::thin(0.0),
        flap: Some(Flap::new(0.25)),
        ice: Ice::default(),
    };
    let strips = Wing::by_strips(vec![strip], DVec3::X);
    let mut section = SprungWing::new(&world, strips, Pose::IDENTITY, &[body]).unwrap();
    assert!(section.hinge(&world, 0, aileron));
    let medium = medium(DVec3::X * speed);
    world.apply_force(blocks, DVec3::Z * 5.0, DVec3::ZERO);
    swings(&mut world, 720, |world| {
        section.load(world, &medium, &|_| DVec3::ZERO);
        world.step();
        world.pose(body).unwrap().position.z
    })
}

/// With its flap on its spring it flutters between 23 and 24 m/s, within 2 % of the 23.9 m/s and the 6.11 Hz they worked out from Theodorsen's equations
/// (20.6 m/s and 5.47 Hz in their tunnel).
#[test]
fn a_section_with_a_flap_flutters_as_published() {
    let (slow, fast) = (flapping(23.0), flapping(24.0));
    assert!(slow.1 < 0.0 && fast.1 > 0.0, "{slow:?} {fast:?}");
    let speed = 23.0 + slow.1 / (slow.1 - fast.1);
    assert!((speed / 23.9 - 1.0).abs() < 0.02, "{speed} m/s");
    assert!((fast.0 / (core::f64::consts::TAU * 6.112) - 1.0).abs() < 0.02, "{} rad/s", fast.0);
}
