use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, Compliance, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, MassProperties, Material,
    Pose, Settings, Shape, World,
};
use kn_suspension::damper::{Damper, Oil, Valve};
use kn_suspension::hands::Grip;
use kn_suspension::leaf::{DRY, Leaf};
use kn_suspension::spring::{AntiRoll, Bar, Coil};
use kn_suspension::steer::{Electric, Helper, Hydraulic, Rack};
use kn_suspension::stop::Stop;
use kn_units::{
    CubicMeters, CubicMetersPerSecond, Kelvin, KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, NewtonMeters,
    NewtonMetersPerRadian, NewtonSecondsPerMeter, Newtons, NewtonsPerMeter, Pascals, Radians, SquareMeters, Watts,
};

mod aired;

use super::*;

const G: f64 = 9.806_65;
const CALM: MetersPerSecond = MetersPerSecond::new(0.0);

fn cool() -> Kelvin {
    Kelvin::new(293.0).unwrap()
}

/// A body of `mass` at `at`, its inertia `spin` about every axis; fixed for no mass.
fn body(w: &mut World, mass: f64, spin: f64, at: DVec3) -> BodyId {
    moving(w, (mass, spin), at, DVec3::ZERO)
}

/// One going at `velocity`.
fn moving(w: &mut World, (mass, spin): (f64, f64), at: DVec3, velocity: DVec3) -> BodyId {
    // As big as steel of its mass.
    let shape = Shape::cuboid(DVec3::splat(libm::cbrt(mass.max(3.0) / 7_850.0)));
    let pose = Pose { position: at, ..Pose::IDENTITY };
    let desc = if mass > 0.0 {
        let inertia = [KilogramMetersSquared::new(spin); 3];
        let props = MassProperties { mass: Kilograms::new(mass), inertia, volume: shape.volume() };
        BodyDesc::dynamic(shape, Material::STEEL, pose).with_mass(props)
    } else {
        BodyDesc::fixed(shape, Material::STEEL, pose)
    };
    let id = w.add_body(&BodyDesc { velocity, ..desc }).unwrap();
    w.set_group(id, 1);
    id
}

fn slide(w: &mut World, parent: BodyId, child: BodyId, at: DVec3, axis: DVec3) -> JointId {
    w.add_joint(parent, child, &JointDesc::new(JointKind::Slider { limits: None }, at, DVec3::ZERO, axis)).unwrap()
}

/// A car's front damper: 36 mm on an 18 mm rod, 25 bar in 100 ml.
fn damper() -> Damper {
    let valve = |crack: f64| Valve { crack: Pascals::new(crack), opens: 1.5e-11, ports: SquareMeters::new(1e-4) };
    Damper {
        bore: Meters::new(0.036),
        rod: Meters::new(0.012),
        pressure: Pascals::new(2.5e6),
        gas: CubicMeters::new(1e-4),
        bleed: SquareMeters::new(2.5e-6),
        rebound: valve(5e5),
        bump: valve(1.5e5),
        foot: None,
        gap: Meters::new(3e-5),
        friction: 20.0,
        body: Meters::new(0.35),
    }
}

/// A quarter of a car: a coil of 25 kN/m or so, its damper and its stops, 0.5 m between their ends as it stands.
fn quarter(mass: f64) -> Parts {
    let [wire, coil, free] = [0.012, 0.11, 0.0].map(Meters::new);
    let coil = Coil { wire, coil, active: 6.0, free, dead: 0.0 };
    let sag = mass * G / coil.rate().value();
    let stop = Stop::foam(SquareMeters::new(1.6e-3), Meters::new(0.05));
    Parts {
        coil: Some((Coil { free: Meters::new(0.3 + sag), ..coil }, Meters::new(0.2))),
        shock: Some(Shock { damper: damper(), oil: Oil::full(cool()), middle: Meters::new(0.5) }),
        bump: Some((stop, Meters::new(0.44))),
        rebound: Some((stop, Meters::new(0.58))),
        ..Parts::default()
    }
}

/// A sprung quarter let fall 50 mm onto its springs follows the same law run at 48 kHz, through its bump stop and back, and
/// comes to rest where its spring and its gas carry it.
#[test]
fn a_sprung_quarter_follows_its_law() {
    let mass = 350.0;
    let mut w = World::new(Settings::default());
    let dt = w.settings().step.value();
    let ground = body(&mut w, 0.0, 0.0, DVec3::ZERO);
    let car = moving(&mut w, (mass, 10.0), DVec3::Y * 0.55, DVec3::Y * -2.0);
    slide(&mut w, ground, car, DVec3::Y * 0.55, DVec3::Y);
    let ends = [ground, car].map(|body| Hitch { body, point: DVec3::ZERO });
    let mut unit = Sprung::new(&mut w, ends, quarter(mass)).unwrap();
    let mut parts = quarter(mass);
    let (mut y, mut v, mut off, mut low) = (0.55_f64, -2.0_f64, 0.0_f64, 1.0_f64);
    let fine = dt / 200.0;
    for _ in 0..720 {
        assert!(unit.prepare(&mut w, (cool(), CALM)));
        w.step();
        for _ in 0..200 {
            let (push, _) = parts.push(Meters::new(y), MetersPerSecond::new(v), Meters::new(-v * fine));
            let stop = parts.stop(Meters::new(y), MetersPerSecond::new(v));
            v += ((push.force + stop.force) / mass - G) * fine;
            y += v * fine;
        }
        low = low.min(y);
        off = off.max((w.pose(car).unwrap().position.y - y).abs());
    }
    println!("lowest {low:.4} m, at most {:.2} mm off, resting at {y:.4} m", off * 1e3);
    assert!(low < 0.44 && off < 4e-3, "{low} {off}");
    assert!((w.pose(car).unwrap().position.y - y).abs() < 2e-4);
    // Its damper took the fall's work.
    assert!(unit.parts.shock.unwrap().oil.temperature.value() > 293.2);
}

/// A truck's corner on ten dry leaves: bounced, it stops on their friction alone, within a share of its load of where a
/// frictionless one would stand, and falls asleep there.
#[test]
fn a_leaf_sprung_corner_stops_on_its_leaves() {
    let mass = 3_000.0;
    let leaf = Leaf {
        length: Meters::new(1.3),
        width: Meters::new(0.08),
        thickness: Meters::new(0.012),
        full: 1.0,
        graded: 9.0,
        friction: DRY,
        held: 0.0,
    };
    let sag = mass * G / leaf.rate().value();
    let mut w = World::new(Settings::default());
    let ground = body(&mut w, 0.0, 0.0, DVec3::ZERO);
    let car = body(&mut w, mass, 100.0, DVec3::Y * 0.45);
    slide(&mut w, ground, car, DVec3::Y * 0.45, DVec3::Y);
    let ends = [ground, car].map(|body| Hitch { body, point: DVec3::ZERO });
    let parts = Parts { leaf: Some((leaf, Meters::new(0.4 + sag))), ..Parts::default() };
    let mut unit = Sprung::new(&mut w, ends, parts).unwrap();
    let mut swings = Vec::new();
    let (mut last, mut was) = (0.45, 0.0);
    for _ in 0..2_400 {
        assert!(unit.prepare(&mut w, (cool(), CALM)));
        w.step();
        let y = w.pose(car).unwrap().position.y;
        if (y - last) * was < 0.0 {
            swings.push(last - 0.4);
        }
        (was, last) = (y - last, y);
    }
    println!(
        "swings {:.1?} mm; rests {:.2} mm off, asleep {}",
        swings.iter().take(8).map(|s| s * 1e3).collect::<Vec<_>>(),
        (last - 0.4) * 1e3,
        w.is_asleep(car)
    );
    // Each half swing loses twice the friction over the rate, 2 × 8.3 % of the sag.
    let lost = 2.0 * leaf.share() * sag;
    let (a, b) = (swings[0].abs(), swings[1].abs());
    assert!((a - b) > 0.6 * lost && (a - b) < 1.4 * lost, "{a} {b} {lost}");
    assert!((last - 0.4).abs() <= leaf.share() * sag * 1.05 && w.is_asleep(car), "{last}");
}

/// A 24 mm bar between two 40 kg carriers on 20 kN/m each: moved together it holds nothing, and apart it adds twice its rate
/// to their hop, 7.6 Hz alone and √(20 + 2 × 33.3) / √20 times that against one another.
#[test]
fn an_anti_roll_bar_holds_its_wheels_together() {
    let bar = AntiRoll { bar: Bar::solid(Meters::new(0.024)), span: Meters::new(1.1), arm: Meters::new(0.25) };
    let swing = |apart: bool, holds| {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        let hull = body(&mut w, 0.0, 0.0, DVec3::Y);
        let spring = Compliance {
            linear_stiffness: NewtonsPerMeter::new(20e3),
            linear_damping: NewtonSecondsPerMeter::new(0.0),
            ..Compliance::default()
        };
        let wheels = [-0.75, 0.75].map(|z| {
            let at = DVec3::new(0.0, 0.0, z);
            let way = if apart && z > 0.0 { -1.0 } else { 1.0 };
            let id = moving(&mut w, (40.0, 1.0), DVec3::Y + at, DVec3::Y * way);
            let desc = JointDesc::new(JointKind::Slider { limits: None }, at, DVec3::ZERO, DVec3::Y);
            w.add_joint(hull, id, &desc.with_compliance(spring)).unwrap();
            id
        });
        let ends = wheels.map(|body| Hitch { body, point: DVec3::ZERO });
        let mut roll = Rolled::bar(&mut w, (hull, DVec3::Y), ends, (bar, 40.0)).unwrap();
        roll.holds = holds;
        let (mut most, mut crossed, mut was) = (0.0_f64, Vec::new(), 0.0);
        for k in 0..240_u32 {
            assert!(roll.prepare(&mut w));
            w.step();
            most = most.max(roll.force(&w).abs());
            let y = w.pose(wheels[0]).unwrap().position.y - 1.0;
            if y * was < 0.0 {
                crossed.push(f64::from(k) - y / (y - was));
            }
            was = y;
        }
        let halves = f64::from(u32::try_from(crossed.len() - 1).unwrap());
        (most, 120.0 * halves / (crossed.last().unwrap() - crossed[0]))
    };
    let ((none, together), (held, apart)) = (swing(false, None), swing(true, None));
    println!("together {together:.3} Hz and {none:.1} N, apart {apart:.3} Hz and {held:.0} N");
    let hand = libm::sqrt(20e3 / 40.0) / core::f64::consts::TAU;
    assert!(none < 1e-6 && (together / hand - 1.0).abs() < 0.03, "{together} {hand}");
    let stiff = libm::sqrt(1.0 + 2.0 * bar.rate().value() / 20e3);
    assert!((apart / (hand * stiff) - 1.0).abs() < 0.05, "{apart} {}", hand * stiff);
    // A link that breaks at half of that lets each go its own way.
    let (last, alone) = swing(true, Some(0.5 * held));
    assert!(last < 0.8 * held && (alone / hand - 1.0).abs() < 0.03, "{last} {alone}");
}

/// A rack against a spring on a fixed beam, and its column turned by a torque.
struct Bench {
    w: World,
    steering: Steering,
    tyres: ExternalRowId,
    load: f64,
}

/// `load` N/m on the rack, as a car's front tyres screw round under it.
fn bench(helper: Helper, load: f64) -> Bench {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let rack = Rack {
        turn: Meters::new(0.05),
        travel: Meters::new(0.075),
        mass: Kilograms::new(3.0),
        friction: Newtons::new(150.0),
        bar: NewtonMetersPerRadian::new(115.0),
        stops: Radians::new(0.12),
        inertia: KilogramMetersSquared::new(0.035),
        drag: NewtonMeters::new(0.3),
    };
    let beam = body(&mut w, 0.0, 0.0, DVec3::ZERO);
    let bar = body(&mut w, 3.0, 0.1, DVec3::ZERO);
    let wheel = body(&mut w, 2.0, 0.035, DVec3::Y);
    let limits = Some([-rack.travel, rack.travel]);
    let slide = JointDesc::new(JointKind::Slider { limits }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
    let slide = w.add_joint(beam, bar, &slide).unwrap();
    let tyres = w.add_external_row(&[RowSide::Joint { joint: slide, j: DVec3::X }], IDLE).unwrap();
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::Y, DVec3::ZERO, DVec3::X);
    let column = w.add_joint(beam, wheel, &hinge).unwrap();
    let steering = Steering::new(&mut w, [slide, column], (rack, helper)).unwrap();
    Bench { w, steering, tyres, load }
}

impl Bench {
    /// Turned by `torque` for `n` steps: the most the rack's helper changed by in a step at the end, N.
    fn turn(&mut self, torque: f64, supply: Supply, speed: f64, n: u32) -> f64 {
        let (mut last, mut shook) = (0.0, 0.0_f64);
        for k in 0..n {
            let grip = Grip::steady(NewtonMeters::new(torque));
            let point = -self.load * self.rack();
            assert!(self.w.set_external_row(self.tyres, about(point, (self.load, 300.0), 0.0)));
            assert!(self.steering.prepare(&mut self.w, grip, supply, MetersPerSecond::new(speed)));
            self.w.step();
            if k + 60 > n {
                shook = shook.max((self.steering.felt.help - last).abs());
            }
            last = self.steering.felt.help;
        }
        shook
    }

    fn rack(&self) -> f64 {
        match self.w.joint_motion(self.steering.slide) {
            Some(JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => 0.0,
        }
    }
}

fn motor() -> Electric {
    Electric {
        most: Newtons::new(9e3),
        power: Watts::new(700.0),
        windings: Watts::new(500.0),
        from: NewtonMeters::new(0.5),
        full: NewtonMeters::new(5.0),
        halves: MetersPerSecond::new(15.0),
        geared: Kilograms::new(250.0),
    }
}

/// The driver's 4 N·m moves the rack by what the bar passes and the helper adds, less its friction, and without the helper by
/// the driver's alone. Neither shakes, though a degree of twist is worth 1.5 kN.
#[test]
fn a_helper_adds_what_the_bar_asks_and_stands_still() {
    let load = 80e3;
    let live = Supply { live: true, ..Supply::default() };
    let pumped = Supply { flow: CubicMetersPerSecond::new(8e-3 / 60.0), ..Supply::default() };
    let oil = Hydraulic {
        piston: SquareMeters::new(8e-4),
        edge: SquareMeters::new(5.9e-6),
        closes: Radians::new(2.7_f64.to_radians()),
        relief: Pascals::new(1e7),
    };
    for (name, helper, supply) in [
        ("none", Helper::None, live),
        ("motor", Helper::Electric(motor()), live),
        ("oil", Helper::Hydraulic(oil), pumped),
    ] {
        let mut b = bench(helper, load);
        let shook = b.turn(4.0, supply, 0.0, 960);
        let (at, f) = (b.rack(), b.steering.felt);
        println!(
            "{name}: rack {:.1} mm, felt {:.2} N·m, help {:.0} N, {shook:.2} N a step",
            at * 1e3,
            f.torque,
            f.help
        );
        assert!(shook < 1.0, "{name} {shook}");
        // Between the friction either way.
        let pushed = f.torque * 125.66 + f.help;
        assert!((load * at - pushed).abs() < 160.0, "{name} {} {pushed}", load * at);
        assert!((3.65..4.35).contains(&f.torque), "{name} {}", f.torque);
    }
    // Its pump stopped, the driver has the rack alone, and its oil to push round.
    let mut dead = bench(Helper::Hydraulic(oil), load);
    dead.turn(4.0, Supply::default(), 0.0, 960);
    let mut own = bench(Helper::None, load);
    own.turn(4.0, Supply::default(), 0.0, 960);
    assert!(
        (dead.rack() - own.rack()).abs() * load < 150.0 && own.rack() * load < 660.0,
        "{} {}",
        dead.rack(),
        own.rack()
    );
}

/// Two knuckles' weight on a pair of tie rods throws a rack from lock to lock, as a hard landing does: on its end stops, its
/// column's and its bar's, with a helper of 9 kN or with none, nothing ever goes faster than the throw and its helper's work allow
/// (decisions §863; a car's column reached 5,000 rad/s).
#[test]
fn a_rack_thrown_at_its_stops_only_loses_speed() {
    for (name, helper) in [("none", Helper::None), ("motor", Helper::Electric(motor()))] {
        for thrown in [2.0, 5.0, 12.0] {
            let mut b = bench(helper, 0.0);
            let arms = moving(&mut b.w, (60.0, 1.0), DVec3::ZERO, DVec3::Z * thrown);
            let beam = body(&mut b.w, 0.0, 0.0, DVec3::X);
            slide(&mut b.w, beam, arms, -DVec3::X, DVec3::Z);
            let (_, rack) = b.w.joint_bodies(b.steering.slide).unwrap();
            let ends = [rack, arms].map(|body| Hitch { body, point: DVec3::ZERO });
            let mut rods = Rolled::new(&mut b.w, (beam, DVec3::Z), ends, (820e3, 30.0)).unwrap();
            let (start, mut most, mut given) = (0.5 * 60.0 * thrown * thrown, 0.0_f64, 0.0);
            for _ in 0..240 {
                assert!(rods.prepare(&mut b.w));
                let live = Supply { live: true, ..Supply::default() };
                assert!(b.steering.prepare(&mut b.w, Grip::default(), live, MetersPerSecond::new(30.0)));
                b.w.step();
                given += b.steering.felt.power / 240.0;
                most = most.max(b.w.kinetic_energy().value() - given);
            }
            println!("{name} at {thrown} m/s: {start:.0} J, at most {most:.0}, its helper {given:.0}");
            assert!(most < 1.05 * start + 5.0, "{name} {thrown}: {most} of {start}");
        }
    }
}

/// A body on a wheel on a tyre, held up by nothing else, comes to rest and stays there: it never moves in a step what its
/// speed does not say, though a row that holds next to nothing stands beside its own (decisions §773).
#[test]
fn a_wheel_under_its_spring_stands_still() {
    let mut w = World::new(Settings::default());
    let dt = w.settings().step.value();
    let car = body(&mut w, 350.0, 10.0, DVec3::Y * 0.78);
    let wheel = body(&mut w, 40.0, 1.0, DVec3::Y * 0.3);
    slide(&mut w, car, wheel, DVec3::Y * -0.48, DVec3::Y);
    let ends = [car, wheel].map(|body| Hitch { body, point: DVec3::ZERO });
    let mut unit = Sprung::new(&mut w, ends, quarter(350.0)).unwrap();
    let side = |w: &World| {
        let at = w.pose(wheel).unwrap().position;
        [RowSide::Body { body: wheel, force: DVec3::Y, point: at, moment: DVec3::ZERO }]
    };
    let sides = side(&w);
    let tyre = w.add_external_row(&sides, IDLE).unwrap();
    let faint = w.add_external_row(&sides, about(0.0, (0.0, 0.0), 0.0)).unwrap();
    let mut most = 0.0_f64;
    for n in 0..2_400 {
        let y = w.pose(wheel).unwrap().position.y;
        let (stiffness, damping) = (2e5, 200.0);
        let kind = ExternalKind::Compliant { stiffness, damping, position: y - 0.32, least: 0.0, most: f64::INFINITY };
        let sides = side(&w);
        assert!(w.set_external_row_sides(tyre, &sides) && w.set_external_row(tyre, kind));
        assert!(w.set_external_row_sides(faint, &sides));
        assert!(unit.prepare(&mut w, (cool(), CALM)));
        let v = |w: &World, b| w.velocity(b).unwrap().0.y;
        let (was, before) = (y, v(&w, wheel));
        w.step();
        let went = (w.pose(wheel).unwrap().position.y - was) / dt - 0.5 * (before + v(&w, wheel));
        if n > 24 {
            most = most.max(went.abs());
        }
    }
    println!("it moves {:.2e} m/s past its speed", most);
    assert!(most < 1e-3, "{most}");
}

/// A bogie's half load on four boxes that stand still: a frame of `mass`, its boxes' springs pressed by `pressed` as it is let go.
fn on_boxes(mass: f64, pressed: f64) -> (World, BodyId, [Boxed; 4]) {
    let mut w = World::new(Settings::default());
    let frame = body(&mut w, mass, mass, DVec3::new(0.0, 1.0, 0.0));
    let boxes = [(0.9, 1.0), (0.9, -1.0), (-0.9, 1.0), (-0.9, -1.0)].map(|(x, z)| {
        let stands = body(&mut w, 0.0, 0.0, DVec3::new(x, 0.6, z));
        let seat = DVec3::new(x, -0.4 - pressed, z);
        let (frame, centre) = (Hitch { body: frame, point: seat }, Hitch { body: stands, point: DVec3::ZERO });
        Boxed::new(&mut w, frame, centre, kn_suspension::axlebox::AxleBox::Y25).unwrap()
    });
    (w, frame, boxes)
}

/// An empty wagon's 7.75 t on four boxes let go 12 mm high of where it would hang: friction of `μ P tan β` stops it, dry,
/// within two swings, and it stands anywhere its faces can hold it, `μ tan β` = 0.17 of 18.7 mm either way of that. The
/// four boxes and their faces carry its weight between them.
#[test]
fn a_bogies_own_load_damps_it() {
    let mass = 4.0 * 19.0e3 / G;
    let (mut w, frame, mut boxes) = on_boxes(mass, 0.006_7);
    let mut turns = 0;
    let mut last = 0.0;
    for k in 0..480 {
        assert!(boxes.iter_mut().all(|b| b.prepare(&mut w)));
        w.step();
        let v = w.velocity(frame).unwrap().0.y;
        turns += u32::from(v * last < 0.0 && v.abs() > 1e-3);
        last = v;
        if k == 240 {
            assert!(v.abs() < 1e-3, "still going at {v}");
        }
    }
    let carried: f64 = boxes.iter().map(|b| b.load(&w).value()).sum();
    let pressed = boxes[0].pressed().value();
    eprintln!("{turns} turns, pressed {:.2} mm, carrying {:.0} N of {:.0}", pressed * 1e3, carried, mass * G);
    assert!(turns <= 4 && (pressed - 0.018_68).abs() < 0.18 * 0.018_68, "{turns} {pressed}");
    assert!((carried / (mass * G) - 1.0).abs() < 0.01, "{carried}");
}

/// Pushed across by less than its faces hold, 3.3 kN a box on the empty wagon, it stays within their give; by five times that
/// it leans on its coils, 13.2 kN a box past its faces' 3.3 at 3.89 MN/m; and let go it swings back to stop, dry, within the 0.85 mm
/// of its middle that they hold.
#[test]
fn a_bogie_sticks_across_until_its_friction_gives() {
    let mass = 4.0 * 19.0e3 / G;
    let (mut w, frame, mut boxes) = on_boxes(mass, 0.018_68);
    let mut held = |push: f64| {
        for _ in 0..240 {
            let at = w.pose(frame).unwrap().position - DVec3::Y * 0.4;
            w.apply_force(frame, DVec3::Z * push, at);
            assert!(boxes.iter_mut().all(|b| b.prepare(&mut w)));
            w.step();
        }
        w.pose(frame).unwrap().position.z
    };
    let (little, much, after) = (held(8e3), held(66e3), held(0.0));
    eprintln!("{:.3} mm at 8 kN, {:.3} at 66, {:.3} left", little * 1e3, much * 1e3, after * 1e3);
    assert!(little < 2e-4 && much > 3.0e-3 && much < 5.1e-3, "{little} {much}");
    assert!(after.abs() < 0.85e-3 && after.abs() > 1e-5, "{after}");
}

/// 8 t on one spring of 430 kN/m and a damper of 20 kN·s/m through a rubber of 6 MN/m bounces at `√(k / m) / 2π` = 1.17 Hz
/// and keeps `e^(−c t / 2m)` of a swing over the next half one of 0.43 s: 0.58.
#[test]
fn a_body_slung_on_springs_bounces_and_settles() {
    let (mass, k, c) = (8_000.0, 4.3e5, 2.0e4);
    let mut w = World::new(Settings::default());
    let hung = mass * G / k;
    let lift = 0.02;
    let carried = body(&mut w, mass, mass, DVec3::new(0.0, 1.0 + lift, 0.0));
    let ground = body(&mut w, 0.0, 0.0, DVec3::ZERO);
    // Its seat is where the ground's point stands with the spring free.
    let ends =
        [Hitch { body: carried, point: DVec3::new(0.0, -1.0 - hung, 0.0) }, Hitch { body: ground, point: DVec3::ZERO }];
    let rates = Rates { springs: [1.6e5, k, 1.6e5], dampers: [0.0, c, 0.0], mounts: [0.0, 6.0e6, 0.0] };
    let mut slung = Slung::new(&mut w, ends[0], ends[1], rates).unwrap();
    let (mut last, mut peaks, mut before) = (lift, Vec::new(), 0.0);
    for k in 0..720 {
        assert!(slung.prepare(&mut w));
        w.step();
        let y = w.pose(carried).unwrap().position.y - 1.0;
        if (y - last) * before < 0.0 {
            peaks.push((f64::from(k) / 240.0, last));
        }
        before = y - last;
        last = y;
    }
    let (first, next) = (peaks[0], peaks[1]);
    let hertz = libm::sqrt(k / mass) / core::f64::consts::TAU;
    let left = libm::exp(-c / (2.0 * mass) * 0.5 / hertz);
    eprintln!(
        "peaks {peaks:?}: {:.3} s a half swing by hand {:.3}, left {:.3} by hand {left:.3}",
        next.0 - first.0,
        0.5 / hertz,
        -next.1 / first.1
    );
    assert!((next.0 - first.0 - 0.5 / hertz).abs() < 0.02 && (-next.1 / first.1 - left).abs() < 0.05);
    assert!((slung.load(&w).value() / (mass * G) - 1.0).abs() < 0.01);
}
