//! A round body rolling on the ground stays on it (the round 8 review's risk 1).

use super::sixtieth;
use kn_math::{DQuat, DVec3};
use kn_units::{Meters, Seconds};

use super::ground;
use crate::{BodyDesc, Material, Pose, Settings, Shape, World};

/// A solid steel sphere of radius `r`, or a disc of radius `r` and 0.2 m thick standing on its rim (`wheel`), rolling
/// without slipping at `speed` along x on level concrete, stepped `steps` sixtieths of a second at the default 240 Hz: its centre's
/// lowest and highest height, its mean vertical speed over the run, and how much its kinetic plus potential energy
/// rose from its mean over steps 20 to 29 to its mean over the last ten, as a fraction of the first.
fn roll(r: f64, speed: f64, steps: u32, wheel: bool) -> (f64, f64, f64, f64) {
    let mut w = World::default();
    ground(&mut w);
    let pi = core::f64::consts::PI;
    let (shape, turn, mass, inertia) = if wheel {
        // The disc's axis (its local x) along world z.
        let m = Material::STEEL.density.value() * pi * r * r * 0.2;
        let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(r) };
        (shape, kn_math::DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2), m, 0.5 * m * r * r)
    } else {
        let m = Material::STEEL.density.value() * 4.0 / 3.0 * pi * r * r * r;
        (Shape::Sphere { radius: Meters::new(r) }, kn_math::DQuat::IDENTITY, m, 0.4 * m * r * r)
    };
    // The wheel starts 0.05 mm into the ground: a cylinder placed exactly touching finds no contact in its first step
    // and falls `½ g h²`, 1.35 mm, a narrow-phase edge case of its own (filed; a box or sphere does not).
    let start = if wheel { r - 5e-5 } else { r };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::new(0.0, start, 0.0), turn));
    desc.velocity = DVec3::new(speed, 0.0, 0.0);
    // Rolling about z: ω × (−r ŷ) = v x̂ needs ω = −v/r ẑ.
    desc.angular_velocity = DVec3::new(0.0, 0.0, -speed / r);
    let ball = w.add_body(&desc).unwrap();
    let energy = |w: &World| {
        let (p, (v, om)) = (w.pose(ball).unwrap().position, w.velocity(ball).unwrap());
        0.5 * mass * v.length_squared() + 0.5 * inertia * om.length_squared() + mass * 9.806_65 * p.y
    };
    let (mut low, mut high, mut energies) = (f64::INFINITY, f64::NEG_INFINITY, Vec::new());
    let start = w.pose(ball).unwrap().position.y;
    for _ in 0..steps {
        sixtieth(&mut w);
        let y = w.pose(ball).unwrap().position.y;
        (low, high) = (low.min(y), high.max(y));
        energies.push(energy(&w));
    }
    // From the first third of a second on, when a start a hair into the ground has been pushed out; means, since a
    // wheel on its two contact points rocks by micrometres from step to step.
    let mean = |e: &[f64]| e.iter().sum::<f64>() / 10.0;
    let (early, late) = (mean(&energies[20..30]), mean(&energies[energies.len() - 10..]));
    let mean_vy = (w.pose(ball).unwrap().position.y - start) / (f64::from(steps) / 60.0);
    (low, high, mean_vy, (late - early) / early)
}

/// A 0.25 m steel sphere, and a 0.35 m steel wheel on its rim, rolling at 3 m/s and 10 m/s (12 to 40 rad/s) on level
/// ground stay on it: each centre within 0.2 mm of its radius below and above, its mean vertical speed under 1 cm/s,
/// and its energy gaining no more than 1e-5 of itself over the run (a rolling body loses energy only to rolling
/// friction, which is none here). The review
/// worked out by hand that above `ω² > 2g/R` (8.9 rad/s here) a contact point found at the step's start rises
/// `R (1 − cos φ)` as the sphere turns `φ`, so the rows read the contact as opening, and the sphere would fall freely
/// for the rest of the step and be lifted back at the next.
#[test]
fn a_rolling_sphere_stays_on_the_ground() {
    for (r, wheel) in [(0.25, false), (0.35, true)] {
        for speed in [3.0, 10.0] {
            let (low, high, mean_vy, rise) = roll(r, speed, 60, wheel);
            let what = if wheel { "wheel" } else { "sphere" };
            assert!(low > r - 2e-4 && high < r + 2e-4, "the {what} at {speed} m/s went from {low} to {high} m");
            assert!(mean_vy.abs() < 0.01, "the {what} at {speed} m/s sank at {mean_vy} m/s");
            assert!(rise < 1e-5, "the {what}'s energy at {speed} m/s rose by {rise} of itself");
        }
    }
}

/// A 1.2 m steel axle bar on two 0.35 m steel wheels hinged to it about z (a three-link general tree), on level
/// concrete (`slope` 0) or a slope of `slope` rad falling along +x, rolling at `speed` m/s with the matching spin,
/// stepped `steps` sixtieths of a second at the default 240 Hz: how far the axle went along the ground, the trapezoid sum of its
/// step-end speeds along it times the step, and the most its kinetic plus potential energy rose from the tenth step on
/// above its energy there.
fn axle(speed: f64, slope: f64, steps: u32) -> (f64, f64, f64, f64, f64) {
    let (went, integral, rise, _, last, change) = crowned_axle(speed, slope, 0.0, steps, false);
    (went, integral, rise, last, change)
}

/// [`axle`] on a road crowned `crown` rad each side of its centre line (0 for level across), its two halves each
/// tilted about the direction of travel: each wheel stands on its half cambered by `crown`; with `lug`, a 40 mm steel
/// block welded to the outer face of one wheel 0.2 m off its axis, touching nothing. Also the most substeps any
/// physics step took, its last speed along the ground less its speed at the tenth step (when its start 0.05 mm into the
/// ground has been pushed out), and its energy's change from the tenth step to the last.
fn crowned_axle(speed: f64, slope: f64, crown: f64, steps: u32, lug: bool) -> (f64, f64, f64, usize, f64, f64) {
    let mut w = World::default();
    let turn = kn_math::DQuat::from_rotation_z(-slope);
    for side in [-1.0, 1.0] {
        // Each half's top face through the centre line, falling away from it.
        let tilt = turn * kn_math::DQuat::from_rotation_x(side * crown);
        let half = Shape::cuboid(DVec3::new(200.0, 1.0, 10.0));
        let at = tilt * DVec3::new(0.0, -0.5, side * 5.0);
        w.add_body(&BodyDesc::fixed(half, Material::CONCRETE, Pose::new(at, tilt))).unwrap();
    }
    let (r, pi) = (0.35, core::f64::consts::PI);
    let along = turn * DVec3::X;
    let up = turn * DVec3::Y;
    // The wheels' centres, level, at the height that sets each 0.05 mm into its half: the rim's lower edge (0.1 m
    // out from the wheel's middle plane, 0.75 m from the centre line) `r cos γ + 0.1 sin γ` from the half's face.
    let (sin, cos) = (crown.sin(), crown.cos());
    let centre = up * ((r * cos + 0.1 * sin - 0.75 * sin - 5e-5) / cos);
    let bar = Shape::cuboid(DVec3::new(0.08, 0.08, 1.2));
    let mut desc = BodyDesc::dynamic(bar, Material::STEEL, Pose::new(centre, turn));
    desc.velocity = along * speed;
    let axle = w.add_body(&desc).unwrap();
    w.set_group(axle, 1);
    let m_bar = Material::STEEL.density.value() * 0.08 * 0.08 * 1.2;
    let m_wheel = Material::STEEL.density.value() * pi * r * r * 0.2;
    let i_wheel = 0.5 * m_wheel * r * r;
    let spin = turn * DVec3::new(0.0, 0.0, -speed / r);
    let mut wheels = Vec::new();
    for z in [-0.75, 0.75] {
        let hub = centre + DVec3::new(0.0, 0.0, z);
        let wheel_turn = turn * kn_math::DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
        let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(r) };
        let mut d = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(hub, wheel_turn));
        d.velocity = along * speed;
        d.angular_velocity = spin;
        let wheel = w.add_body(&d).unwrap();
        w.set_group(wheel, 1);
        let j = super::joint_here(&w, crate::JointKind::Hinge { limits: None }, axle, wheel, hub, DVec3::Z);
        w.add_joint(axle, wheel, &j).unwrap();
        wheels.push(wheel);
        if lug && z > 0.0 {
            let at = hub + turn * DVec3::new(0.0, 0.2, 0.12);
            let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.04)), Material::STEEL, Pose::new(at, turn));
            d.velocity = along * speed + spin.cross(at - hub);
            d.angular_velocity = spin;
            let block = w.add_body(&d).unwrap();
            w.set_group(block, 1);
            let j = super::joint_here(&w, crate::JointKind::Fixed, wheel, block, at - turn * DVec3::Z * 0.02, DVec3::X);
            w.add_joint(wheel, block, &j).unwrap();
        }
    }
    let g = 9.806_65;
    let energy = |w: &World| {
        let (p, (v, _)) = (w.pose(axle).unwrap().position, w.velocity(axle).unwrap());
        let mut e = 0.5 * m_bar * v.length_squared() + m_bar * g * p.y;
        for &wh in &wheels {
            let (p, (v, om)) = (w.pose(wh).unwrap().position, w.velocity(wh).unwrap());
            e += 0.5 * m_wheel * v.length_squared() + 0.5 * i_wheel * om.length_squared() + m_wheel * g * p.y;
        }
        e
    };
    let dt = 1.0 / 60.0;
    let (start, mut settled) = (w.pose(axle).unwrap().position, energy(&w));
    let (mut integral, mut last, mut rise, mut tenth) = (0.0, speed, 0.0_f64, speed);
    // From the tenth step: a start 0.05 mm into the ground is pushed out first.
    let mut substeps = 0;
    for k in 0..steps {
        for _ in 0..4 {
            w.step();
            substeps = substeps.max(w.substeps_last());
        }
        let v = w.velocity(axle).unwrap().0.dot(along);
        integral += 0.5 * (last + v) * dt;
        last = v;
        if k == 9 {
            settled = energy(&w);
            tenth = v;
        }
        if k >= 10 {
            rise = rise.max(energy(&w) - settled);
        }
    }
    let change = energy(&w) - settled;
    ((w.pose(axle).unwrap().position - start).dot(along), integral, rise, substeps, last - tenth, change)
}

/// An axle on two wheels rolling freely at 10 m/s on level ground for 1 s goes as far as its own speed integrates
/// to, within 0.01 mm (measured 2.6 µm), and keeps its speed from the tenth step on to 1e-6 m/s (measured 8.4e-7; the
/// push-out of its start 0.05 mm into the ground is worth up to 3e-5 m/s, `m g δ` over its momentum, and is left
/// out). The round 11b review (finding 1) found the biased pass's friction anchors read a round side at its centre of
/// curvature, which travels with the hub: `c` grew by the hub's travel and the friction braked the hub at its limit
/// in every biased pass. Measured before that fix: 12.2 mm short over the second, and on a 10 % slope at 3 m/s a gain
/// of 19.5 J. Before round 14's (the round 13 review, finding 7), the round slip's start velocity was shifted to
/// where the hub had moved and read the push-out's rise times the spin as slip: 0.37 mm long.
#[test]
fn a_rolling_axle_goes_as_far_as_its_speed_says() {
    let (went, integral, _, change, _) = axle(10.0, 0.0, 60);
    assert!((went - integral).abs() < 1e-5, "went {went} m, its speed integrates to {integral} m");
    // And it keeps its speed: on level ground nothing brakes a free wheel (the round 12 review, finding 11: a brake on
    // the velocity, not the positions, passed the distance alone).
    assert!(change.abs() < 1e-6, "its speed changed {change} m/s from the tenth step");
}

/// Rolling down a 10 % slope from 3 m/s, the same axle keeps its kinetic plus potential energy from its tenth step to
/// its sixtieth: it never rises more than 0.01 J above, and ends within 0.5 J of where it was (measured: never above,
/// 0.13 J below, of 12.8 kJ). Its round contacts' friction holds their slip over each whole substep at zero
/// (`kn-constraint`, `rows.rs`, `round_slip`), positions and all. Holding only the velocity's, the positions moved
/// `h Δv` for the friction's impulse where its force moves them `½ h Δv`, and the axle gained `M g sin θ · ½ a_f h ·
/// t`, 0.68 J here; the braking anchored friction of the round 11b review (finding 1) gained 19.5 J.
#[test]
fn a_rolling_axle_keeps_its_energy_downhill() {
    let slope = 0.1_f64.atan();
    let (_, _, rise, _, change) = axle(3.0, slope, 60);
    assert!(rise < 0.01 && change.abs() < 0.5, "rolling downhill its energy rose {rise} J and ended {change} J off");
}

/// The axle rolling at 10 m/s on a 2 % crowned road, each wheel cambered 20 mrad on its half: it goes as far as its
/// speed integrates to, within 1 mm, in steps of one substep. A cylinder whose contact normal was more than 1 mrad off
/// square to its axis was read as touching on an edge, flat: its friction anchored at the rim's material point, which
/// turns `R (φ − sin φ)` off the contact a substep, and braked the wheel (the round 12 review, finding 1, about 2 cm
/// in 1 s by hand), and its spin, read by the contact, split the step.
#[test]
fn a_rolling_axle_on_a_crowned_road_goes_as_far_as_its_speed_says() {
    let (went, integral, _, substeps, _, _) = crowned_axle(10.0, 0.0, 0.02, 60, false);
    assert!((went - integral).abs() < 1e-3, "went {went} m, its speed integrates to {integral} m");
    assert_eq!(substeps, 1, "its steps were split");
}

/// The same axle at 25 m/s, its wheels at 71 rad/s, past the 60 rad/s at which a turn read by a contact splits a
/// 240 Hz step (`MAX_TURN`, 0.25 rad a substep), every physics step looked at: its cambered wheels' contacts read no
/// angle, so no step splits, and it goes as far as its speed integrates to within 1 mm. With a block welded to a
/// wheel off its axis (no longer a wheel spinning on its own axis), its steps split: the check is live at this speed
/// (the round 13 review, risk 13: the test above ran at 28.6 rad/s, below the split, and looked at one step in four).
#[test]
fn a_fast_axle_on_a_crowned_road_does_not_split_its_steps() {
    let (went, integral, _, substeps, _, _) = crowned_axle(25.0, 0.0, 0.02, 60, false);
    assert!((went - integral).abs() < 1e-3, "went {went} m, its speed integrates to {integral} m");
    assert_eq!(substeps, 1, "its steps were split");
    let (_, _, _, lugged, _, _) = crowned_axle(25.0, 0.0, 0.02, 15, true);
    assert!(lugged > 1, "with a lug off its axis: {lugged} substeps");
}

/// A lone 0.35 m steel disc rolling at 10 m/s on level ground with 2 mrad of camber (the packed solver's), its rim
/// at rest on the ground at the start: it goes as far as its speed integrates to, within 1 mm over a second (measured
/// 19 µm), keeps its speed to 1e-3 m/s (5.5e-6), in steps of one substep (the round 12 review, finding 1). Its spin
/// was once given the wrong way, its rim sliding at 20 m/s, and the test, integrating its own changing speed, passed
/// (the round 13 review, risk 13); given the right way, the packed solver's friction read its rim's material point
/// swinging `R (θ − sin θ)` a substep as slip and it went 10.4 mm short (`Swing::round_at`).
#[test]
fn a_cambered_disc_rolls_as_far_as_its_speed_says() {
    let mut w = World::default();
    ground(&mut w);
    let r = 0.35;
    let camber = 0.002_f64;
    let shape = Shape::Cylinder { half_length: Meters::new(0.1), radius: Meters::new(r) };
    let turn = kn_math::DQuat::from_rotation_x(camber) * kn_math::DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2);
    // Its rim's lower edge 0.05 mm into the ground.
    let height = r * camber.cos() + 0.1 * camber.sin() - 5e-5;
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::new(DVec3::new(0.0, height, 0.0), turn));
    desc.velocity = DVec3::X * 10.0;
    // Rolling along +x on its rim below its centre: `ω × (−r y) = −v x`, so `ω = −(v / r) z`, its axis (local x)
    // along +z.
    desc.angular_velocity = turn * (DVec3::X * (-10.0 / r));
    let slip = desc.velocity + desc.angular_velocity.cross(DVec3::Y * -r);
    assert!(slip.length() < 0.1, "its rim starts sliding at {slip}");
    let disc = w.add_body(&desc).unwrap();
    let start = w.pose(disc).unwrap().position;
    let (mut integral, mut last, mut substeps) = (0.0, 10.0, 0);
    let dt = w.settings().step.value();
    for _ in 0..240 {
        w.step();
        substeps = substeps.max(w.substeps_last());
        let v = w.velocity(disc).unwrap().0.x;
        integral += 0.5 * (last + v) * dt;
        last = v;
    }
    let went = w.pose(disc).unwrap().position.x - start.x;
    assert!((went - integral).abs() < 1e-3, "went {went} m, its speed integrates to {integral} m");
    assert!((last - 10.0).abs() < 1e-3, "its speed went from 10 to {last} m/s");
    assert_eq!(substeps, 1, "its steps were split");
}

/// The round 10a review, finding 11 (#75): the position projection's friction reads material anchors on a rolling
/// body, which could brake it. A 0.25 m steel sphere and a 0.35 m steel wheel rolling at 3 and 10 m/s for 2 s lose
/// under 0.1 % of their energy, the review's bound (a body rolling without slip on a rigid floor loses none; measured:
/// at most 4.2e-6, the sphere at 3 m/s).
#[test]
fn a_rolling_sphere_loses_almost_none_of_its_energy() {
    for (r, wheel) in [(0.25, false), (0.35, true)] {
        for speed in [3.0, 10.0] {
            let (_, _, _, change) = roll(r, speed, 120, wheel);
            let what = if wheel { "wheel" } else { "sphere" };
            assert!(change > -1e-3, "the {what} at {speed} m/s lost {} of its energy", -change);
        }
    }
}

/// A 61 g, 0.36 m cylinder of 9.3 mm radius, as dense as wood, that the fuzzer dropped from 15 m lands across its
/// axis and slides into a roll. Friction spins it up about its axis toward `v / r`, near 280 rad/s, where its inertia
/// is a 250th of that across it. Read at the substep's start inertia, the spin Euler's equations swung with its
/// wobbling axis was a tumble across it with 0.3 % more energy a substep; the rows drove the tumble, which grew until
/// the cylinder threw itself up at 300 rad/s with twice the energy it landed with (#43, decision 162). It ends
/// rolling, its contact still (`ω r = v`, to 2 %), and never holds more energy than it started with (to 1e-9 of it).
#[test]
fn a_thin_cylinder_sliding_into_a_roll_gains_no_energy() {
    let mut world = World::new(Settings { step: Seconds::new(1.0 / 60.0), substeps: 4, ..Settings::default() });
    let _ = ground(&mut world);
    let shape = Shape::Cylinder {
        half_length: Meters::new(0.181_015_373_384_773_2),
        radius: Meters::new(0.009_307_039_772_127_736),
    };
    let density = kn_units::KilogramsPerCubicMeter::new(614.331_191_688_032_7);
    let rotation = DQuat::from_xyzw(0.0, 0.177_910_511_557_524_9, -0.392_965_853_353_075, 0.902_178_301_654_295_9);
    let at = DVec3::new(-3.294_983_081_156_692_7, 0.313_028_806_887_149_9, 8.478_468_876_376_358);
    let pose = Pose::new(at, rotation);
    let rod = world.add_body(&BodyDesc::dynamic(shape, Material { density, ..Material::STEEL }, pose)).unwrap();
    let v = DVec3::new(-2.424_014_608_379_16, -17.662_736_466_279_327, 6.440_021_266_929_454);
    world.teleport(rod, pose, v, DVec3::ZERO).unwrap();
    let m = crate::MassProperties::of(&shape, &world.material(rod).unwrap()).mass.value();
    let energy = |w: &World| m * 9.806_65 * w.pose(rod).unwrap().position.y + w.kinetic_energy().value();
    let e0 = energy(&world);
    let mut most = f64::NEG_INFINITY;
    for _ in 0..60 {
        world.step();
        most = most.max(energy(&world) - e0);
    }
    let (v, w) = world.velocity(rod).unwrap();
    let spin = (world.pose(rod).unwrap().rotation * DVec3::X).dot(w).abs();
    println!(
        "thin cylinder: gained {most:.3e} J of {e0:.3e} J, rolls at {:.3} m/s, spin x r {:.3} m/s",
        v.length(),
        spin * 0.009_307_039_772_127_736
    );
    assert_eq!(world.faults(), 0);
    assert!(most <= 1e-9 * e0, "gained {most:.3e} J of {e0:.3e} J");
    assert!((spin * 0.009_307_039_772_127_736 - v.length()).abs() <= 0.02 * v.length(), "slides: {v} against {w}");
}
