//! PER-06 (b) in the world: a seated occupant in a 10 m/s stop at 20 g, belted and unbelted, and with an airbag before them.

use kn_math::DVec3;
use kn_person_body::{Build, Layout, hic15};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, Seconds};

use crate::airbag::{Airbag, AirbagSpec, CrashSensor, cushion};
use crate::belt::buckle;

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
