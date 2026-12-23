//! IMP-02 and IMP-08: a car on two front crush zones into a rigid barrier.

use kn_impact::{RateLaw, Tube};
use kn_math::DVec3;
use kn_physics::{BodyDesc, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, Seconds};

use super::{Barrier, Stage, Zone};

/// A square tube of side `side` and wall `wall`, mm, `length` m long, in steel of flow stress `flow`, MPa.
fn stage((side, wall): (f64, f64), length: f64, flow: f64) -> Stage {
    let tube = Tube::Box { a: Meters::new(side / 1e3), b: Meters::new(side / 1e3), wall: Meters::new(wall / 1e3) };
    Stage::new(tube, Meters::new(length), Pascals::new(flow * 1e6))
}

/// What a crash gave.
struct Crash {
    /// The kinetic energy at the start, J.
    start: f64,
    /// The kinetic energy at the end, J.
    end: f64,
    /// The work the tubes took, J.
    crush: f64,
    /// The work the stop took once they bottomed out, J.
    stop: f64,
    /// From the first touch to standing still, s.
    duration: f64,
    /// The greatest deceleration in a step, in g.
    peak: f64,
    /// How deep its zones stay folded, m.
    folded: f64,
}

/// IMP-02's car of 1500 kg, in steel of flow stress 297.5 MPa: each zone an 80 × 80 × 2 mm crash box 0.4 m long, then a
/// 100 × 100 × 3 mm rail 0.7 m long, at 240 Hz.
fn crash(speed: f64) -> Crash {
    into_barrier(1500.0, &[stage((80.0, 2.0), 0.4, 297.5), stage((100.0, 3.0), 0.7, 297.5)], speed, 240.0)
}

/// A 4.5 × 1.8 × 1.4 m car of `mass`, kg, a zone of `stages` at each front corner of its frame, ±0.5 m off its centre
/// line. It runs at `speed` into a barrier 50 mm ahead, no gravity, stepped at `rate` Hz until it stops or two seconds
/// pass.
fn into_barrier(mass: f64, stages: &[Stage], speed: f64, rate: f64) -> Crash {
    let step = Seconds::new(1.0 / rate);
    let mut world = World::new(Settings { gravity: DVec3::ZERO, step, ..Settings::default() });
    let size = DVec3::new(4.5, 1.8, 1.4);
    let shape = Shape::cuboid(size);
    let material =
        Material { density: KilogramsPerCubicMeter::new(mass / (size.x * size.y * size.z)), ..Material::STEEL };
    let mass = MassProperties::of(&shape, &material).mass.value();
    let mut desc = BodyDesc::dynamic(shape, material, Pose::at(DVec3::ZERO));
    desc.velocity = DVec3::X * speed;
    let car = world.add_body(&desc).expect("the car");
    let barrier = Barrier { point: DVec3::X * 2.30, normal: -DVec3::X };
    let mut zones: Vec<Zone> = [0.5, -0.5]
        .iter()
        .map(|&y| Zone::new(car, DVec3::new(2.25, y, 0.0), stages.to_vec(), RateLaw::MILD_STEEL))
        .collect();
    let h = world.settings().step.value();
    let (mut touched, mut stopped, mut peak) = (None, None, 0.0_f64);
    let mut t = 0.0;
    while t < 2.0 && stopped.is_none() {
        let before = world.velocity(car).expect("moving").0.x;
        for zone in &mut zones {
            zone.prepare(&mut world, &barrier).expect("the zone's row");
        }
        world.step();
        for zone in &mut zones {
            zone.account(&world, &barrier);
        }
        t += h;
        let after = world.velocity(car).expect("moving").0.x;
        peak = peak.max((before - after) / h / 9.80665);
        if touched.is_none() && zones.iter().any(|z| z.last_force(&world) > 0.0) {
            touched = Some(t - h);
        }
        if after <= 1e-9 {
            stopped = Some(t);
        }
    }
    let (v, w) = world.velocity(car).expect("the car");
    let [ix, iy, iz] = MassProperties::of(&Shape::cuboid(size), &material).inertia.map(|i| i.value());
    // The car turns hardly at all, so its body axes stand as the world's.
    let end = 0.5 * mass * v.length_squared() + 0.5 * (ix * w.x * w.x + iy * w.y * w.y + iz * w.z * w.z);
    Crash {
        start: 0.5 * mass * speed * speed,
        end,
        crush: zones.iter().map(|z| z.crush_work).sum(),
        stop: zones.iter().map(|z| z.stop_work).sum(),
        duration: stopped.unwrap_or(f64::INFINITY) - touched.unwrap_or(0.0),
        peak,
        folded: zones.iter().map(|z| z.crushed).fold(0.0, f64::max),
    }
}

/// IMP-02 at 10 m/s (75.0 kJ) and 56 km/h (15.6 m/s, 182.5 kJ): the tubes' work, the stop's and what is left moving
/// add to the energy at the start within 1 %; the tubes take it all without bottoming out; and at 56 km/h the pulse
/// lasts 55–110 ms and peaks at 18–40 g (Campbell 1974's barrier band).
#[test]
fn imp_02_a_barrier_crash_keeps_its_energy() {
    for (speed, energy) in [(10.0, 75.0e3), (15.6, 182.5e3)] {
        let c = crash(speed);
        assert!((c.start / energy - 1.0).abs() < 1e-3, "start {}", c.start);
        let sum = c.crush + c.stop + c.end;
        assert!(
            (sum / c.start - 1.0).abs() < 0.01,
            "{speed} m/s: {} + {} + {} against {}",
            c.crush,
            c.stop,
            c.end,
            c.start
        );
        assert!(c.stop.abs() < 1e-6 * c.start, "{speed} m/s: bottomed out, the stop took {}", c.stop);
        if speed > 15.0 {
            assert!((0.055..=0.110).contains(&c.duration), "pulse {} s", c.duration);
            assert!((18.0..=40.0).contains(&c.peak), "peak {} g", c.peak);
        }
    }
}

/// Past what the tubes can take (25 m/s, 469 kJ): they fold all their stroke and bottom out, the rigid stop takes the
/// rest, and the three still add to the energy at the start within 1 %.
#[test]
fn a_crash_past_the_tubes_bottoms_out_and_the_stop_takes_the_rest() {
    let c = crash(25.0);
    assert!(c.stop > 0.0, "never bottomed out: {} {} {} {}", c.crush, c.stop, c.end, c.start);
    let sum = c.crush + c.stop + c.end;
    assert!((sum / c.start - 1.0).abs() < 0.01, "{} + {} + {} against {}", c.crush, c.stop, c.end, c.start);
}

/// IMP-08: a 1,400 kg car at 10 km/h (5.40 kJ) on two 70 × 70 × 1.8 mm crash boxes 0.2 m long of flow stress 280 MPa. By
/// hand, each folds at `13.06 σ₀ b^⅓ t^(5/3)` = 40.1 kN, 1.97 times that at 2.78 m/s (Cowper and Symonds at 34 /s), so the
/// two take the car's energy in 34 mm and somewhat more as it slows: inside Campbell 1974's 15–45 mm. At 240 Hz the
/// crush is the 2,400 Hz one within 5 %, and the energy closes within 1 % at both.
#[test]
fn imp_08_a_low_speed_crush_is_in_campbells_band_at_any_rate() {
    let run = |rate: f64| {
        let c = into_barrier(1400.0, &[stage((70.0, 1.8), 0.2, 280.0)], 10.0 / 3.6, rate);
        println!("{rate} Hz: {:.1} mm, {:.1} g, {:.0} of {:.0} J", c.folded * 1e3, c.peak, c.crush, c.start);
        assert!((0.015..=0.045).contains(&c.folded), "{rate} Hz: folded {} m", c.folded);
        assert!(((c.crush + c.stop + c.end) / c.start - 1.0).abs() < 0.01, "{} of {} J", c.crush, c.start);
        assert!(c.stop.abs() < 1e-6 * c.start, "bottomed out");
        c.folded
    };
    let (coarse, fine) = (run(240.0), run(2_400.0));
    assert!((coarse / fine - 1.0).abs() < 0.05, "{coarse} m against {fine}");
}

/// A 1,000 kg sled on a rail, one 80 × 80 × 2 mm crash box 0.4 m long ahead of it, run at `speed` into a barrier `degrees`
/// off square, its metal minding no speed: how far the tube folds and bends, rad, and how far the sled still runs, m.
fn glancing(degrees: f64, speed: f64) -> (f64, Option<f64>, f64) {
    let step = Seconds::new(1.0 / 960.0);
    let mut world = World::new(Settings { gravity: DVec3::ZERO, step, ..Settings::default() });
    let shape = Shape::cuboid(DVec3::new(1.0, 1.0, 1.0));
    let ground = BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(DVec3::Y * 5.0));
    let ground = world.add_body(&ground).expect("the ground");
    let material = Material { density: KilogramsPerCubicMeter::new(1000.0), ..Material::STEEL };
    let mut desc = BodyDesc::dynamic(shape, material, Pose::at(DVec3::ZERO));
    desc.velocity = DVec3::X * speed;
    let sled = world.add_body(&desc).expect("the sled");
    let rail = JointDesc::new(JointKind::Slider { limits: None }, DVec3::Y * -5.0, DVec3::ZERO, DVec3::X);
    world.add_joint(ground, sled, &rail).expect("its rail");
    let (sin, cos) = degrees.to_radians().sin_cos();
    let barrier = Barrier { point: DVec3::X * 1.0, normal: DVec3::new(-cos, sin, 0.0) };
    let none = RateLaw { d: 0.0, q: 0.0 };
    let mut zone = Zone::new(sled, DVec3::X * 0.9, vec![stage((80.0, 2.0), 0.4, 297.5)], none)
        .along(DVec3::X, Pascals::new(210e9));
    for _ in 0..960 {
        zone.prepare(&mut world, &barrier).expect("the zone's row");
        world.step();
        zone.account(&world, &barrier);
    }
    let run = world.pose(sled).expect("the sled").position.x - 0.1;
    assert!(zone.stop_work.abs() < 1e-3 * zone.crush_work, "it stopped dead: {} J", zone.stop_work);
    let kept = 0.5 * 1000.0 * world.velocity(sled).expect("the sled").0.length_squared();
    assert!(((zone.crush_work + kept) / (500.0 * speed * speed) - 1.0).abs() < 0.01, "{} J", zone.crush_work);
    (zone.crushed, zone.bent().map(kn_units::Radians::value), run)
}

/// A crash box 0.4 m long folds along itself up to 14.3° off square, where its bending moment over the arm, 5.43 kN·m,
/// comes to the push that folds it, 53.2 kN: `tan θ = M / (P l)`. At 10° and 5 m/s it takes the sled's 12.5 kJ in the
/// 235 mm it would square on, to 1 %; at 20° it bends, and the work its fold lines take, `∫ M dφ`, is the sled's, to 2 %.
#[test]
fn a_crash_box_struck_well_off_square_bends_instead_of_folding() {
    let tube = Tube::Box { a: Meters::new(0.08), b: Meters::new(0.08), wall: Meters::new(0.002) };
    let (flow, steel) = (Pascals::new(297.5e6), Pascals::new(210e9));
    let folds = tube.mean_force(flow).value();
    let turns = (tube.most_moment(flow, steel).value() / (folds * 0.4)).atan().to_degrees();
    assert!((turns - 14.3).abs() < 0.1, "{turns} degrees");

    let (folded, bent, run) = glancing(10.0, 5.0);
    assert!(bent.is_none() && (folded / (12_500.0 / folds) - 1.0).abs() < 0.01, "{folded} m, {bent:?}");
    assert!((run / folded - 1.0).abs() < 0.01, "{run} m");

    let (folded, bent, _) = glancing(20.0, 1.5);
    let turn = bent.expect("bent");
    let n = 2000_u32;
    let at = |k: u32| kn_units::Radians::new(turn * (f64::from(k) + 0.5) / f64::from(n));
    let took: f64 = (0..n).map(|k| tube.folded_moment(flow, steel, at(k)).value() * turn / f64::from(n)).sum();
    assert!(folded == 0.0 && (took / 1_125.0 - 1.0).abs() < 0.02, "{folded} m, {turn} rad, {took} J");
}

/// The first fold of a plain tube starts at 1.65 of its mean force and takes the mean's work by its end: at the mean at half its stroke,
/// and as far under it at the end as it was over it at the start. Two side by side bear twice as much.
#[test]
fn the_first_fold_starts_hard_and_takes_the_mean_work() {
    let plain = Stage { peak: Stage::PLAIN, ..stage((100.0, 3.0), 0.7, 297.5) };
    let mean = plain.tube.mean_force(plain.flow).value();
    let first = 0.73 * 2.0 * plain.tube.fold().value();
    let at = |x: f64, run: f64| super::row_of(&[plain], RateLaw::MILD_STEEL, x, (0.0, run)) / mean;
    assert!((at(0.0, 0.0) - 1.65).abs() < 1e-3, "{}", at(0.0, 0.0));
    assert!((at(0.5 * first, 0.0) - 1.0).abs() < 1e-3 && (at(first - 1e-6, 0.0) - 0.35).abs() < 1e-3);
    assert!((at(0.0, first) - 1.0).abs() < 1e-9 && (at(2.0 * first, 0.0) - 1.0).abs() < 1e-9);
    let two = Stage { side_by_side: 2.0, ..plain };
    assert!((super::row_of(&[two], RateLaw::MILD_STEEL, 0.0, (0.0, first)) / mean - 2.0).abs() < 1e-9);
}

/// Into a wall with plain tubes a car stops as deep as with the mean force alone, but for less than a tenth of a fold, and at 10 km/h it is
/// thrown harder: 1.65 times as hard at first.
#[test]
fn a_peak_jolts_more_and_folds_as_deep() {
    let tube = stage((80.0, 2.0), 0.6, 297.5);
    let [mild, hard] =
        [1.0, Stage::PLAIN].map(|peak| into_barrier(1500.0, &[Stage { peak, ..tube }], 10.0 / 3.6, 960.0));
    assert!((hard.crush / hard.start - 1.0).abs() < 0.01, "{} of {}", hard.crush, hard.start);
    assert!((1.4..1.7).contains(&(hard.peak / mild.peak)), "{} {}", hard.peak, mild.peak);
    assert!(hard.folded < mild.folded, "{} {}", hard.folded, mild.folded);
}
