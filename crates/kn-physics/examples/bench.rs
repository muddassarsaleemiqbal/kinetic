//! Step-time benchmark for the decision record: `cargo run --release -p kn-physics --example bench`.
//!
//! Prints the average and worst step time for boxes falling into a pile, a 50-link chain released level, and a
//! driven three-stage gear train.

use std::time::Instant;

use kn_math::DVec3;
use kn_physics::{
    BodyDesc, CouplingDesc, Drive, JointDesc, JointFriction, JointKind, Material, Pose, Settings, Shape, World,
};
use kn_units::{Meters, NewtonMeters};

/// Runs `steps` steps and returns (average, worst) in milliseconds, and prints the average over the steps that
/// had something awake (the settling time, before the scene sleeps).
fn time(world: &mut World, steps: u32) -> (f64, f64) {
    let mut worst: f64 = 0.0;
    let (mut awake_ms, mut awake_steps) = (0.0, 0_u32);
    // `FRAME_MS` waits that long between steps, as the game's frames do, so the pool's threads fall idle between
    // them; the wait is left out of the times.
    let frame = std::env::var("FRAME_MS").ok().and_then(|ms| ms.parse().ok()).map(std::time::Duration::from_millis);
    let mut waited = std::time::Duration::ZERO;
    let start = Instant::now();
    for _ in 0..steps {
        if let Some(frame) = frame {
            let t = Instant::now();
            std::thread::sleep(frame);
            waited += t.elapsed();
        }
        let t = Instant::now();
        world.step();
        let ms = t.elapsed().as_secs_f64() * 1e3;
        worst = worst.max(ms);
        let (_, awake, contacts) = world.counts();
        if awake > 0 {
            awake_ms += ms;
            awake_steps += 1;
        }
        if std::env::var_os("TRACE").is_some() {
            let substeps = world.substeps_last();
            println!("step {:4} {ms:8.2} ms  awake {awake:6} contacts {contacts:6} substeps {substeps}", world.steps());
        }
    }
    let settling = awake_ms / f64::from(awake_steps.max(1));
    println!(
        "  end counts (bodies, awake, contacts) {:?}; {awake_steps} steps awake, {settling:.3} ms average then",
        world.counts()
    );
    ((start.elapsed() - waited).as_secs_f64() * 1e3 / f64::from(steps), worst)
}

/// Prints a run's average and worst step.
fn report(name: &str, (avg, worst): (f64, f64)) {
    println!("{name:<28} avg {avg:7.3} ms  worst {worst:7.3} ms");
}

fn ground(world: &mut World) {
    let _ = world.add_body(&BodyDesc::fixed(
        Shape::cuboid(DVec3::new(400.0, 1.0, 400.0)),
        Material::CONCRETE,
        Pose::at(DVec3::new(0.0, -0.5, 0.0)),
    ));
}

fn boxes(n_side: u32, layers: u32) -> World {
    let mut w = World::default();
    ground(&mut w);
    for y in 0..layers {
        for x in 0..n_side {
            for z in 0..n_side {
                let at = DVec3::new(f64::from(x) * 1.2, 0.5 + f64::from(y) * 1.2, f64::from(z) * 1.2);
                let _ = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::WOOD, Pose::at(at)));
            }
        }
    }
    w
}

/// The Rapier spike's pile: `n` boxes in four loose layers (1.1 m apart, 1.05 m up), for a like-for-like time.
fn pile(n: u32) -> World {
    let mut w = World::default();
    ground(&mut w);
    let per_layer = n.div_ceil(4);
    let mut side = 1;
    while side * side < per_layer {
        side += 1;
    }
    let half = f64::from(side) * 0.55;
    let mut k = 0;
    'fill: for y in 0..4 {
        for i in 0..side {
            for j in 0..side {
                if k == n {
                    break 'fill;
                }
                let at = DVec3::new(f64::from(i) * 1.1 - half, 0.5 + f64::from(y) * 1.05, f64::from(j) * 1.1 - half);
                let _ = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::WOOD, Pose::at(at)));
                k += 1;
            }
        }
    }
    w
}

/// The physics lab's 10,000-box demo exactly: 0.4 m crates in four layers of 50 x 50.
fn lab() -> World {
    let mut w = World::default();
    ground(&mut w);
    for n in 0..10_000_u32 {
        let (i, j, k) = (f64::from(n % 50), f64::from(n / 50 % 50), f64::from(n / 2_500));
        let at = DVec3::new(0.44 * i - 11.0, 0.21 + 0.42 * k, 0.44 * j - 11.0);
        let _ = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::WOOD, Pose::at(at)));
    }
    w
}

/// 1,200 boxes tipped at small angles onto the ground, so they tumble and touch their neighbours.
fn tilted() -> World {
    let mut w = World::default();
    ground(&mut w);
    for k in 0..1_200_u32 {
        let (i, j) = (f64::from(k % 40), f64::from(k / 40));
        let tilt = kn_math::DQuat::from_rotation_z(0.02 * (i - j));
        let pose = Pose { position: DVec3::new(1.1 * i, 0.52, 1.1 * j), rotation: tilt };
        let _ = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::WOOD, pose));
    }
    w
}

fn chain(friction: f64) -> World {
    let mut w = World::default();
    let at = DVec3::new(0.0, 12.0, 0.0);
    let Ok(anchor) = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::at(at)))
    else {
        return w;
    };
    let link = Shape::Capsule { half_length: Meters::new(0.07), radius: Meters::new(0.02) };
    let mut prev = (anchor, DVec3::ZERO);
    for i in 0..50 {
        let centre = at + DVec3::new(0.1 + 0.2 * f64::from(i), 0.0, 0.0);
        let Ok(body) = w.add_body(&BodyDesc::dynamic(link, Material::STEEL, Pose::at(centre))) else { break };
        let joint = JointDesc::new(JointKind::Ball, prev.1, DVec3::new(-0.1, 0.0, 0.0), DVec3::X)
            .with_friction(JointFriction { torque: NewtonMeters::new(friction), ..JointFriction::default() });
        if w.add_joint(prev.0, body, &joint).is_err() {
            break;
        }
        prev = (body, DVec3::new(0.1, 0.0, 0.0));
    }
    w
}

fn gears() -> World {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let Ok(housing) = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY))
    else {
        return w;
    };
    let mut shafts = Vec::new();
    for i in 0..4 {
        let x = 0.2 * f64::from(i);
        let disc = Shape::Capsule { half_length: Meters::new(0.02), radius: Meters::new(0.03 + 0.02 * f64::from(i)) };
        let Ok(body) = w.add_body(&BodyDesc::dynamic(disc, Material::STEEL, Pose::at(DVec3::new(x, 0.0, 0.0)))) else {
            continue;
        };
        let mut joint =
            JointDesc::new(JointKind::Hinge { limits: None }, DVec3::new(x, 0.0, 0.0), DVec3::ZERO, DVec3::X);
        if i == 3 {
            // A viscous load on the output, so the train reaches a steady speed (input about 3,500 rpm).
            joint.compliance.angular_damping = kn_units::NewtonMeterSecondsPerRadian::new(2.0);
        }
        if let Ok(j) = w.add_joint(housing, body, &joint) {
            shafts.push(j);
        }
    }
    for pair in shafts.windows(2) {
        if let [a, b] = *pair {
            let _ = w.add_coupling(&CouplingDesc { terms: vec![(a, 10.0), (b, 30.0)] });
        }
    }
    if let Some(&input) = shafts.first() {
        w.set_joint_drive(
            input,
            Drive::Torque { torque: NewtonMeters::new(1.0), damping: kn_units::NewtonMeterSecondsPerRadian::new(0.0) },
        );
    }
    w
}

/// The cost of one parallel loop on the thread pool.
fn dispatch() {
    // The cost of one parallel loop on the thread pool, with a little work between loops.
    use rayon::prelude::*;
    let data: Vec<std::sync::atomic::AtomicU64> = (0..10_000).map(std::sync::atomic::AtomicU64::new).collect();
    let t = Instant::now();
    for _ in 0..2_000 {
        data.par_chunks(64).for_each(|c| {
            for x in c {
                x.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            }
        });
    }
    println!("one dispatch: {:.1} us", t.elapsed().as_secs_f64() * 1e6 / 2_000.0);
}

/// Columns of one to eight boxes: the step at which each comes to rest.
fn column() {
    // Columns of one to eight boxes placed touching on the ground: the step at which each comes to rest.
    for k in 1..=8_u32 {
        let mut w = World::default();
        ground(&mut w);
        for y in 0..k {
            let at = DVec3::new(0.0, 0.5 + f64::from(y), 0.0);
            let _ = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(1.0)), Material::WOOD, Pose::at(at)));
        }
        let asleep = (1..=600).find(|_| {
            w.step();
            w.counts().1 == 0
        });
        println!("column of {k}: asleep after {asleep:?} steps");
    }
}

/// The pile at rest but awake, and its profile.
fn steady() {
    // The 10,000-box pile (or as many as the next argument says) at rest but awake (steps 16 to 45): the cost
    // of a step once the layers have landed.
    let n = std::env::args().nth(2).and_then(|n| n.parse().ok()).unwrap_or(10_000);
    let mut w = pile(n);
    for _ in 0..15 {
        w.step();
    }
    #[cfg(feature = "profile")]
    drop(kn_physics::profile::take());
    report(&format!("{n} boxes, landed"), time(&mut w, 30));
    #[cfg(feature = "profile")]
    for (name, ms, calls) in kn_physics::profile::take() {
        println!("  {name:<14} {:7.3} ms a step  ({calls} calls)", ms / 30.0);
    }
}

/// The phases of each slow step of the 10,000-box pile.
fn worst() {
    // The phases of each step of the 10,000-box pile's settling that takes over 7 ms.
    let mut w = pile(10_000);
    for _ in 0..50 {
        let t = Instant::now();
        w.step();
        let ms = t.elapsed().as_secs_f64() * 1e3;
        #[cfg(feature = "profile")]
        {
            let phases = kn_physics::profile::take();
            if ms > 7.0 {
                println!("step {} {ms:.2} ms, contacts {}", w.steps(), w.counts().2);
                for (name, ms, _) in phases.iter().filter(|p| p.1 > 0.2) {
                    println!("  {name:<16} {ms:7.3} ms");
                }
            }
        }
        let _ = ms;
    }
}

/// A fingerprint of every pose after the piles settle.
fn hash() {
    // A fingerprint of every pose after the piles settle, to check a change gives the same bits.
    for (name, mut w, steps) in [("pile 10k", pile(10_000), 120), ("lab", lab(), 120), ("tilted", tilted(), 60)] {
        for _ in 0..steps {
            w.step();
        }
        let mut h: u64 = 0xcbf2_9ce4_8422_2325;
        for b in w.bodies().collect::<Vec<_>>() {
            let p = w.pose(b).unwrap_or(Pose::IDENTITY);
            for x in [p.position.x, p.position.y, p.position.z, p.rotation.x, p.rotation.y, p.rotation.z] {
                h = (h ^ x.to_bits()).wrapping_mul(0x0100_0000_01b3);
            }
        }
        println!("{name}: {h:016x}  counts {:?}", w.counts());
    }
}

fn main() {
    let only = std::env::args().nth(1).unwrap_or_default();
    // The thread pool is started before any timing, as the game's is running long before a pile is spawned.
    rayon::broadcast(|_| ());
    let run = |key: &str| only.is_empty() || only == key;
    if run("boxes") {
        report("1,000 boxes (10x10x10)", time(&mut boxes(10, 10), 600));
    }
    if run("pile") {
        report("1,000 boxes, 4 layers", time(&mut pile(1_000), 300));
        report("10,000 boxes, 4 layers", time(&mut pile(10_000), 300));
    }
    if only == "dispatch" {
        dispatch();
    }
    if only == "lab" {
        report("lab demo, 10,000 0.4 m crates", time(&mut lab(), 300));
    }
    if only == "column" {
        column();
    }
    if only == "settle" {
        // The 10,000-box pile's settling alone, five times over (for profiling).
        for _ in 0..5 {
            report("10,000 boxes settling", time(&mut pile(10_000), 52));
            #[cfg(feature = "profile")]
            for (name, ms, calls) in kn_physics::profile::take() {
                println!("  {name:<10} {:7.3} ms a step  ({calls} calls)", ms / 52.0);
            }
        }
    }
    if only == "steady" {
        steady();
    }
    if only == "worst" {
        worst();
    }
    if only == "hash" {
        hash();
    }
    if only == "spawn" {
        // Adding the lab's 10,000 crates, then the first step: the physics' part of the spawn frame.
        for _ in 0..3 {
            let t = Instant::now();
            let mut w = lab();
            let added = t.elapsed().as_secs_f64() * 1e3;
            let t = Instant::now();
            w.step();
            println!("10,000 crates: added in {added:.2} ms, first step {:.2} ms", t.elapsed().as_secs_f64() * 1e3);
            #[cfg(feature = "profile")]
            for (name, ms, _) in kn_physics::profile::take().iter().filter(|p| p.1 > 0.3) {
                println!("  {name:<16} {ms:7.3} ms");
            }
        }
    }
    if run("tenk") {
        report("10,000 boxes, 4 layers", time(&mut pile(10_000), 300));
    }
    if run("many") {
        report("10,000 boxes (25x25x16)", time(&mut boxes(25, 16), 300));
    }
    if run("chain") {
        report("50-link chain, released", time(&mut chain(0.0), 600));
        report("50-link chain, 0.05 N m friction", time(&mut chain(0.05), 600));
    }
    if run("gears") {
        report("3-stage gear train", time(&mut gears(), 600));
    }
}
