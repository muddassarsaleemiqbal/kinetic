//! IMP-02: a 1500 kg car on two front crush zones into a rigid barrier.

use kn_impact::{RateLaw, Tube};
use kn_math::DVec3;
use kn_physics::{BodyDesc, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals};

use super::{Barrier, Stage, Zone};

/// A square tube of side `side` and wall `wall`, mm, `length` m long, in mild steel of flow stress 297.5 MPa.
fn stage(side: f64, wall: f64, length: f64) -> Stage {
    let tube = Tube::Box { a: Meters::new(side / 1e3), b: Meters::new(side / 1e3), wall: Meters::new(wall / 1e3) };
    Stage { tube, length: Meters::new(length), flow: Pascals::new(297.5e6) }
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
}

/// A 4.5 × 1.8 × 1.4 m car of 1500 kg, its two zones at the front corners of its frame, ±0.5 m off its centre line:
/// each an 80 × 80 × 2 mm crash box 0.4 m long, then a 100 × 100 × 3 mm rail 0.7 m long. It runs at `speed` into a
/// barrier 50 mm ahead, no gravity, until it stops or two seconds pass.
fn crash(speed: f64) -> Crash {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let size = DVec3::new(4.5, 1.8, 1.4);
    let shape = Shape::cuboid(size);
    let material =
        Material { density: KilogramsPerCubicMeter::new(1500.0 / (size.x * size.y * size.z)), ..Material::STEEL };
    let mass = MassProperties::of(&shape, &material).mass.value();
    let mut desc = BodyDesc::dynamic(shape, material, Pose::at(DVec3::ZERO));
    desc.velocity = DVec3::X * speed;
    let car = world.add_body(&desc).expect("the car");
    let barrier = Barrier { point: DVec3::X * 2.30, normal: -DVec3::X };
    let stages = vec![stage(80.0, 2.0, 0.4), stage(100.0, 3.0, 0.7)];
    let mut zones: Vec<Zone> = [0.5, -0.5]
        .iter()
        .map(|&y| Zone::new(car, DVec3::new(2.25, y, 0.0), stages.clone(), RateLaw::MILD_STEEL))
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
