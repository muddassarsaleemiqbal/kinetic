//! PER-06 (b) in the world: a seated occupant in a 10 m/s stop at 20 g, belted and unbelted, and with an airbag before them.

use kn_math::DVec3;
use kn_person_body::{Build, Layout, hic15};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Seconds};

use crate::airbag::{Airbag, AirbagSpec, CrashSensor, cushion};
use crate::belt::{LIMITER, PRETENSION, PULLS, SLIP, STRETCH, WEBBING, buckle};

/// A box body of `size` and mass `m`, moving at `speed` along +x.
fn body(world: &mut World, size: DVec3, centre: DVec3, m: f64, material: Material, speed: f64) -> BodyId {
    let i = |a: f64, b: f64| KilogramMetersSquared::new(m * (a * a + b * b) / 12.0);
    let mass = MassProperties {
        mass: Kilograms::new(m),
        inertia: [i(size.y, size.z), i(size.x, size.z), i(size.x, size.y)],
        volume: CubicMeters::new(size.x * size.y * size.z),
    };
    let mut desc = BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(centre)).with_mass(mass);
    desc.velocity = DVec3::X * speed;
    world.add_body(&desc).expect("body")
}

/// What came of the stop.
struct Stopped {
    /// How far the occupant went forward in the cab, m.
    excursion: f64,
    /// Its HIC over 15 ms.
    hic: f64,
    /// Its peak deceleration, g.
    peak: f64,
    /// Whether it struck the dash.
    struck: bool,
    /// The belt's highest webbing force, N.
    webbing: f64,
}

/// A 1,500 kg cab at 10 m/s, its seat, backrest and dash welded on, stopped at 20 g over 50 ms; the reference
/// occupant as one rigid body of its mass on the seat, belted or not.
fn stop(belted: bool, bagged: bool) -> Stopped {
    let mut world = World::new(Settings::default());
    let slick = Material { friction: 0.0, ..Material::STEEL };
    let trim = Material { friction: 0.5, ..Material::RUBBER };
    world
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::new(200.0, 1.0, 4.0)),
            slick,
            Pose::at(DVec3::new(90.0, -0.5, 0.0)),
        ))
        .expect("floor");
    let v = 10.0;
    let cab = body(&mut world, DVec3::new(2.0, 0.3, 1.0), DVec3::new(0.0, 0.15, 0.0), 1_400.0, slick, v);
    let parts = [
        (DVec3::new(0.5, 0.1, 0.5), DVec3::new(0.0, 0.35, 0.0)),
        (DVec3::new(0.1, 0.7, 0.5), DVec3::new(-0.30, 0.75, 0.0)),
        (DVec3::new(0.1, 0.4, 0.8), DVec3::new(0.65, 0.85, 0.0)),
    ];
    let mut fixed = Vec::new();
    for (size, centre) in parts {
        let b = body(&mut world, size, centre, 30.0, trim, v);
        let cab_at = world.pose(cab).expect("cab").position;
        world
            .add_joint(cab, b, &JointDesc::new(JointKind::Fixed, centre - cab_at, DVec3::ZERO, DVec3::X))
            .expect("weld");
        fixed.push(b);
    }
    let dash = fixed[2];
    let m = Layout::standing(Build::REFERENCE).mass().value();
    let size = DVec3::new(0.35, 0.8, 0.45);
    let seated = DVec3::new(-0.06, 0.40 + 0.5 * size.y + 0.002, 0.0);
    let occupant = body(&mut world, size, seated, m, trim, v);
    let belt = belted.then(|| {
        buckle(
            &mut world,
            occupant,
            cab,
            (seated + DVec3::new(0.1, -0.3, 0.0), seated + DVec3::new(0.1, 0.25, 0.0)),
            DVec3::X,
        )
        .expect("belt")
    });
    let (mut bag, mut sensor, mut fast) = (Airbag::new(AirbagSpec::DRIVER), CrashSensor::default(), v);
    let dt = world.settings().step.value();
    let total = 1_400.0 + 3.0 * 30.0;
    let (mut accel, mut last, mut excursion, mut struck, mut webbing) = (Vec::new(), v, 0.0_f64, false, 0.0_f64);
    let start = seated.x - world.pose(cab).expect("cab").position.x;
    let mut touches = Vec::new();
    for k in 0..240 {
        let t = f64::from(k) * dt;
        if (0.1..0.15).contains(&t) {
            let at = world.pose(cab).expect("cab").position;
            world.apply_force(cab, DVec3::NEG_X * (total * 20.0 * 9.806_65), at);
        }
        if bagged {
            // Its housing on the dash's face, its controller on the cab's own deceleration.
            let now = world.velocity(cab).expect("v").0.x;
            if sensor.feel((fast - now) / dt, Seconds::new(dt)) {
                bag.fire();
            }
            fast = now;
            let housing = DVec3::new(0.60, 0.65, 0.0);
            cushion(&mut world, &mut bag, (cab, housing), (occupant, DVec3::X * 0.5 * size.x), Seconds::new(dt));
        }
        world.step();
        let (u, _) = world.velocity(occupant).expect("v");
        accel.push(((u.x - last) / dt).abs() / 9.806_65);
        last = u.x;
        let gap = world.pose(occupant).expect("o").position.x - world.pose(cab).expect("cab").position.x;
        excursion = excursion.max(gap - start);
        world.touches(occupant, &mut touches);
        struck |= touches.iter().any(|t| t.other == dash);
        if let Some(b) = belt {
            webbing = webbing.max(b.forces(&world).iter().map(|f| f.abs()).fold(0.0, f64::max));
        }
    }
    let peak = accel.iter().copied().fold(0.0, f64::max);
    Stopped { excursion, hic: hic15(&accel, Seconds::new(dt)), peak, struck, webbing }
}

/// PER-06 (b): belted, the occupant stays in the seat (forward under 0.3 m, the dash 0.46 m ahead untouched) with
/// HIC₁₅ under 300; unbelted, it slides forward into the dash.
#[test]
fn per06b_belted_and_unbelted() {
    let belted = stop(true, false);
    let free = stop(false, false);
    eprintln!(
        "belted: forward {:.3} m, HIC15 {:.0}, peak {:.1} g, webbing {:.0} N, struck {}; unbelted: forward {:.3} m, HIC15 {:.0}, peak {:.1} g, struck {}",
        belted.excursion,
        belted.hic,
        belted.peak,
        belted.webbing,
        belted.struck,
        free.excursion,
        free.hic,
        free.peak,
        free.struck
    );
    assert!(!belted.struck && belted.excursion < 0.3 && belted.hic < 300.0, "{} {}", belted.excursion, belted.hic);
    assert!(free.struck && free.excursion > belted.excursion);
}

/// The same stop with a driver's airbag on the dash, fired by its own controller: it catches the unbelted occupant before the dash, or lets them down on it
/// at a fraction of the blow, and has less to do with a belted one.
#[test]
fn an_airbag_catches_who_the_belt_does_not() {
    let show = |what: &str, s: &Stopped| {
        eprintln!(
            "{what}: forward {:.3} m, HIC15 {:.0}, peak {:.1} g, webbing {:.0} N, struck {}",
            s.excursion, s.hic, s.peak, s.webbing, s.struck
        );
    };
    let [bare, caught, both] = [(false, false), (false, true), (true, true)].map(|(belt, bag)| stop(belt, bag));
    show("nothing", &bare);
    show("airbag alone", &caught);
    show("both", &both);
    assert!(caught.hic < 0.4 * bare.hic && caught.peak < 0.6 * bare.peak);
    assert!(!both.struck && both.hic < 300.0);
}

/// A cab with a belted occupant and nothing else: the cab fixed to the world so that its own motion is whatever the
/// test gives the occupant, which is what a reel's own tests do on a sled.
fn reel() -> (World, BodyId, crate::belt::Belt) {
    let mut world = World::new(Settings::default());
    // The seat's pan is slick here, so that what holds the occupant back is the belt and nothing else.
    let slick = Material { friction: 0.0, ..Material::STEEL };
    let cab = world
        .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(2.0, 0.3, 1.0)), slick, Pose::at(DVec3::Y * 0.15)))
        .expect("cab");
    let m = Layout::standing(Build::REFERENCE).mass().value();
    let size = DVec3::new(0.35, 0.8, 0.45);
    let seated = DVec3::new(-0.06, 0.3 + 0.5 * size.y + 0.002, 0.0);
    let occupant = body(&mut world, size, seated, m, slick, 0.0);
    let belt = buckle(
        &mut world,
        occupant,
        cab,
        (seated + DVec3::new(0.1, -0.3, 0.0), seated + DVec3::new(0.1, 0.25, 0.0)),
        DVec3::X,
    )
    .expect("belt");
    (world, occupant, belt)
}

/// The reel pays out while they lean forward and holds nothing, and locks the moment the cab slows at the
/// regulation's 0.45 g, after which the webbing takes the load.
#[test]
fn the_reel_pays_out_when_they_lean_and_locks_when_the_cab_brakes() {
    let (mut world, occupant, mut belt) = reel();
    let dt = Seconds::new(world.settings().step.value());
    let lean = |world: &mut World| {
        let at = world.pose(occupant).expect("o").position;
        world.apply_force(occupant, DVec3::X * 200.0, at);
    };
    for _ in 0..120 {
        lean(&mut world);
        belt.step(&mut world, 0.0, dt);
        world.step();
    }
    let leaning = (belt.slack(&world), belt.forces(&world), belt.locked);
    println!("leaning: slack {:.3?} m, webbing {:.0?} N, locked {}", leaning.0, leaning.1, leaning.2);
    assert!(!belt.locked && leaning.0.iter().all(|s| *s > 0.0) && leaning.1.iter().all(|f| f.abs() < 1.0));
    for _ in 0..60 {
        lean(&mut world);
        belt.step(&mut world, 1.0 * 9.806_65, dt);
        world.step();
    }
    println!("the occupant leaned out to {:.3} m while the reel paid out", world.pose(occupant).expect("o").position.x);
    let held = (belt.slack(&world), belt.forces(&world), belt.slipped);
    println!(
        "braking: slack {:.3?} m, webbing {:.0?} N, slipped {:.3} m, locked {}",
        held.0, held.1, held.2, belt.locked
    );
    // Locked, the two webbings carry the lean between them, about half each, and the 25 mm the regulation allows has
    // paid out and no more.
    assert!(belt.locked && held.1.iter().all(|f| f.abs() > 50.0) && held.2 <= SLIP.value() + 1e-9);
}

/// Snatched out fast with the cab steady, the webbing's own acceleration locks it, which is the other half of the
/// regulation's test.
#[test]
fn the_webbing_snatched_out_locks_the_reel_with_the_cab_steady() {
    let (mut world, occupant, mut belt) = reel();
    let dt = Seconds::new(world.settings().step.value());
    for k in 0..60 {
        let at = world.pose(occupant).expect("o").position;
        world.apply_force(occupant, DVec3::X * 20_000.0 * f64::from(k), at);
        belt.step(&mut world, 0.0, dt);
        world.step();
        if belt.locked {
            println!("locked after {} steps, {:.3?} m of slack", k, belt.slack(&world));
            break;
        }
    }
    assert!(belt.locked);
}

/// The pretensioner pulls the slack a leaning occupant left out of the webbing, in the 12 ms it is given, and stops
/// where it stalls at its own 2.5 kN.
#[test]
fn the_pretensioner_pulls_the_slack_out() {
    let (mut world, occupant, mut belt) = reel();
    let dt = Seconds::new(world.settings().step.value());
    for _ in 0..120 {
        let at = world.pose(occupant).expect("o").position;
        world.apply_force(occupant, DVec3::X * 200.0, at);
        belt.step(&mut world, 0.0, dt);
        world.step();
    }
    let before = belt.slack(&world);
    belt.fire();
    for _ in 0..12 {
        belt.step(&mut world, 0.0, dt);
        world.step();
    }
    let after = belt.slack(&world);
    println!(
        "slack {:.3?} m before, {:.3?} after; pulled {:.3} m of its {:.3}, webbing {:.0?} N",
        before,
        after,
        belt.pulled,
        PULLS.value(),
        belt.forces(&world)
    );
    assert!(belt.fired && belt.pulled > 0.0);
    assert!(after.iter().zip(before).all(|(now, was)| *now < was + 1e-9));
    assert!(belt.forces(&world).iter().all(|f| f.abs() <= PRETENSION.value() + LIMITER.value()));
}

/// Drawn out at the load limiter's force and let go, they come back on the webbing's own stretch and no more: what the
/// limiter let out at 4 kN stays out, where a spring would have thrown them back with all that was put into it.
#[test]
fn what_the_load_limiter_lets_out_stays_out() {
    let (mut world, occupant, mut belt) = reel();
    let dt = Seconds::new(world.settings().step.value());
    let m = Layout::standing(Build::REFERENCE).mass().value();
    // Locked, the occupant thrown forward at 6 m/s.
    let at = world.pose(occupant).expect("o");
    world.teleport(occupant, at, DVec3::X * 6.0, DVec3::ZERO).expect("thrown");
    let (mut out, mut back) = (0.0_f64, 0.0_f64);
    for _ in 0..240 {
        belt.step(&mut world, 9.806_65, dt);
        world.step();
        out = belt.drawn(&world).into_iter().fold(out, f64::max);
        back = back.max(-world.velocity(occupant).expect("v").0.x);
    }
    let stretch = STRETCH * WEBBING.value();
    // Both webbings' springs at the limiter's force.
    let held = LIMITER.value() * stretch;
    println!("drawn {out:.3} m, back at {back:.2} m/s, {:.0} J of {held:.0} J", 0.5 * m * back * back);
    assert!(out <= stretch + 6.0 * dt.value() && back > 0.0 && 0.5 * m * back * back < held);
}
