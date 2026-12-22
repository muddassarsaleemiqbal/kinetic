//! Couplings against hand figures, each in the world with its cheeks and pins as shapes that touch.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    Anchor, Assembly, BallLimits, BodyDesc, BodyId, Grip, JointDesc, JointKind, Material, Part, Pose, RopeDesc, Sense,
    Settings, Shape, Sheave, World,
};
use kn_units::{Kilograms, Meters, Newtons, Radians};

use crate::{Breakaway, Coupling, Event, Eye, Grade, Held, Hold, Jaw, Overrun, SheaveLoss, State};

const G: f64 = 9.806_65;
/// Greased plates.
const RUB: f64 = 0.05;

fn m(x: f64) -> Meters {
    Meters::new(x)
}

/// A body of `parts` moving at `velocity`, `mass` heavy, or fixed; and its own pose in the frame they are given in.
fn made(w: &mut World, parts: &[Part], mass: Option<f64>, at: DVec3, velocity: DVec3) -> (BodyId, Pose) {
    let volume: f64 = parts.iter().map(|p| p.shape.volume().value()).sum();
    let density = kn_units::KilogramsPerCubicMeter::new(mass.map_or(7850.0, |m| m / volume));
    let steel = Material { density, friction: RUB, ..Material::STEEL };
    let list: Vec<(Part, Material)> = parts.iter().map(|&p| (p, steel)).collect();
    let (unit, at) = (Shape::cuboid(DVec3::ONE), Pose::at(at));
    let like = if mass.is_some() { BodyDesc::dynamic(unit, steel, at) } else { BodyDesc::fixed(unit, steel, at) };
    w.add_assembly(&Assembly::of(&list).unwrap(), &BodyDesc { velocity, ..like }).unwrap()
}

/// Steps the world and the coupling `n` times with `push` on the eye's body, at the eye: what happened first.
fn run(w: &mut World, c: &mut Coupling, n: usize, push: DVec3) -> Option<Event> {
    (0..n).find_map(|_| {
        let at = w.pose(c.bodies[1]).unwrap().transform_point(c.eye.centre);
        w.apply_force(c.bodies[1], push, at);
        w.step();
        c.step(w).unwrap()
    })
}

/// A fixed fifth wheel's plate, its throat open to the rear (+x), and a 1 t semi-trailer whose kingpin is 0.5 m behind
/// it and `aside` to one side, backed onto it at `speed`.
fn fifth(aside: f64, speed: f64) -> (World, Coupling) {
    let mut w = World::new(Settings::default());
    let jaw = Jaw {
        seat: DVec3::ZERO,
        mouth: DVec3::X,
        up: DVec3::Y,
        ahead: DVec3::NEG_X,
        depth: m(0.35),
        gape: m(0.35),
        catch: m(6e-3),
        tilt: Radians::new(0.05),
    };
    let eye = Eye { centre: DVec3::ZERO, axis: DVec3::Y, ahead: DVec3::NEG_X, radius: m(0.0254) };
    let cheeks = jaw.cheeks(eye.radius, m(0.08), m(0.05));
    assert_eq!(cheeks.len(), 2);
    let (plate, own) = made(&mut w, &cheeks, None, DVec3::ZERO, DVec3::ZERO);
    let jaw = jaw.on(&own);
    // The trailer's deck slides on two rails as high as the plate, the pin hanging down between the cheeks.
    for z in [-0.65, 0.65] {
        let rail = Part::new(Shape::cuboid(DVec3::new(5.0, 0.2, 0.5)), DVec3::new(1.0, -0.06, z));
        made(&mut w, &[rail], None, DVec3::ZERO, DVec3::ZERO);
    }
    let deck = Part::new(Shape::cuboid(DVec3::new(2.0, 0.2, 1.6)), DVec3::new(0.6, 0.14, 0.0));
    let at = DVec3::new(0.5, 0.0, aside);
    let (trailer, own) = made(&mut w, &[deck, eye.pin(m(0.1))], Some(1000.0), at, DVec3::NEG_X * speed);
    (w, Coupling::new([plate, trailer], jaw, eye.on(&own), Hold::Pin, Grade::fifth_wheel(Newtons::new(150e3))))
}

/// Backed on up to 0.15 m off line, the trailer's pin is led home by the cheeks and locked; 0.2 m off it strikes a lip,
/// slides off beside it and is not. Locked, it turns in plan on its pin and nothing else, and is not let go while the rig pulls; let go, it
/// draws off, and latches again when it is backed on again.
#[test]
fn a_fifth_wheel_locks_on_a_kingpin_led_into_its_throat() {
    for aside in [0.0, 0.08, -0.15] {
        let (mut w, mut c) = fifth(aside, 0.3);
        let first = run(&mut w, &mut c, 1200, DVec3::NEG_X * 1000.0);
        assert_eq!(first, Some(Event::Latched), "{aside}");
        assert_eq!(run(&mut w, &mut c, 240, DVec3::X * 2e4), None);
        let pin = w.pose(c.bodies[1]).unwrap().transform_point(c.eye.centre);
        assert!(pin.length() < 7e-3, "{aside}: {pin}");
        let up = w.pose(c.bodies[1]).unwrap().rotation * c.eye.axis;
        assert!(up.dot(DVec3::Y) > 1.0 - 1e-6);
        // 20 kN out holds the lock shut, and is what it says it carries but for the rubbing of its deck.
        let Err(Held(by)) = c.release(&mut w) else { panic!("let go under load") };
        assert!((by.value() - 2e4).abs() < 1.1 * RUB * 1000.0 * G, "{by:?}");
        assert_eq!(run(&mut w, &mut c, 240, DVec3::ZERO), None);
        assert_eq!(c.release(&mut w), Ok(()));
        assert_eq!(run(&mut w, &mut c, 480, DVec3::X * 1500.0), None);
        assert_eq!(c.state(), State::Open { ready: true });
        assert_eq!(w.faults(), 0);
    }
    let (mut w, mut c) = fifth(0.2, 0.3);
    assert_eq!(run(&mut w, &mut c, 600, DVec3::NEG_X * 1000.0), None);
    let pin = w.pose(c.bodies[1]).unwrap().transform_point(c.eye.centre);
    assert!(pin.z > 0.2 && c.state() == State::Open { ready: true }, "{pin}");
}

/// A car's tow ball under a caravan's coupling head: the ball fixed, the head coming down on it at the end of a drawbar
/// `aside` off, 100 kg of it resting on the ball, 1.4 t in all.
fn towed(aside: f64) -> (World, Coupling) {
    let mut w = World::new(Settings::default());
    let eye = Eye { centre: DVec3::ZERO, axis: DVec3::Y, ahead: DVec3::X, radius: m(0.025) };
    let neck = Part::new(Shape::cuboid(DVec3::new(0.02, 0.1, 0.02)), DVec3::Y * -0.07);
    let (car, own) = made(&mut w, &[eye.ball(), neck], None, DVec3::ZERO, DVec3::ZERO);
    let eye = eye.on(&own);
    let jaw = Jaw {
        seat: DVec3::ZERO,
        mouth: DVec3::NEG_Y,
        up: DVec3::Y,
        ahead: DVec3::X,
        depth: m(0.05),
        gape: m(0.11),
        catch: m(3e-3),
        tilt: Radians::new(0.2),
    };
    let mut parts = jaw.cheeks(eye.radius, m(0.08), m(0.01));
    assert_eq!(parts.len(), 4);
    // The drawbar, and the caravan's body on it with its middle over a cross rail it balances on but for its nose.
    parts.push(Part::new(Shape::cuboid(DVec3::new(1.4, 0.06, 0.06)), DVec3::new(-0.8, 0.08, 0.0)));
    parts.push(Part::new(Shape::cuboid(DVec3::new(4.0, 1.0, 2.0)), DVec3::new(-3.5, 0.6, 0.0)));
    let rail = Part::new(Shape::cuboid(DVec3::new(0.02, 0.4, 2.0)), DVec3::new(-3.6, -0.1, 0.0));
    made(&mut w, &[rail], None, DVec3::ZERO, DVec3::ZERO);
    let (caravan, own) = made(&mut w, &parts, Some(1400.0), DVec3::new(0.0, 0.05, aside), DVec3::ZERO);
    let limits = BallLimits { swing: Radians::new(0.35), twist: [Radians::new(-1.57), Radians::new(1.57)] };
    let grade = Grade::ball(Kilograms::new(1500.0), Kilograms::new(1400.0), Kilograms::new(75.0));
    (w, Coupling::new([caravan, car], jaw.on(&own), eye, Hold::Ball(limits), grade))
}

/// Let down over the ball up to 20 mm off it, the head finds it and locks; lifted by less than `g (C + S)`, 14.5 kN, it
/// stays, and by more it is pulled off, and can be coupled again.
#[test]
fn a_coupling_head_drops_on_its_ball_and_holds_what_the_rule_asks() {
    for aside in [0.0, 0.02] {
        let (mut w, mut c) = towed(aside);
        let lift = |w: &mut World, c: &mut Coupling, n: usize, up: f64| {
            (0..n).find_map(|_| {
                let at = w.pose(c.bodies[0]).unwrap().transform_point(c.jaw.seat);
                w.apply_force(c.bodies[0], DVec3::Y * up, at);
                w.step();
                c.step(w).unwrap()
            })
        };
        assert_eq!(lift(&mut w, &mut c, 480, 0.0), Some(Event::Latched), "{aside}");
        assert_eq!(lift(&mut w, &mut c, 240, 0.0), None);
        let nose = -c.load().1.value();
        assert!(nose > 0.0);
        let lock = c.grade.lock.value();
        assert!((lock / 14.46e3 - 1.0).abs() < 1e-3);
        assert_eq!(lift(&mut w, &mut c, 480, 0.95 * (lock + nose)), None, "{aside}");
        let Some(Event::Opened(by)) = lift(&mut w, &mut c, 480, 1.05 * (lock + nose)) else { panic!("held") };
        assert!((by.value() / lock - 1.0).abs() < 0.05, "{by:?}");
        assert_eq!((c.state(), w.faults()), (State::Open { ready: false }, 0));
    }
}

/// A 2 t hook fixed point up, its mouth to one side, and a 1 t load's ring pushed into it, latched and slack.
fn hooked() -> (World, Coupling) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let jaw = Jaw {
        seat: DVec3::ZERO,
        mouth: DVec3::X,
        up: DVec3::Z,
        ahead: DVec3::X,
        depth: m(0.06),
        gape: m(0.08),
        catch: m(3e-3),
        tilt: Radians::new(0.5),
    };
    let eye = Eye { centre: DVec3::ZERO, axis: DVec3::Z, ahead: DVec3::X, radius: m(0.012) };
    let (hook, own) = made(&mut w, &jaw.cheeks(eye.radius, m(0.03), m(0.02)), None, DVec3::ZERO, DVec3::ZERO);
    let jaw = jaw.on(&own);
    let load = Part::new(Shape::cuboid(DVec3::splat(0.5)), DVec3::X * 0.4);
    let (load, own) = made(&mut w, &[eye.pin(m(0.1)), load], Some(1000.0), DVec3::X * 0.08, DVec3::NEG_X * 0.1);
    let grade = Grade::hook(Kilograms::new(2000.0));
    let mut c = Coupling::new([hook, load], jaw, eye.on(&own), Hold::Loose(m(0.02)), grade);
    assert_eq!(run(&mut w, &mut c, 480, DVec3::ZERO), Some(Event::Latched));
    (w, c)
}

/// The ring's latch keeps a slack ring in and opens past a twentieth of the working load; the bowl holds three times the
/// working load laid on it gently, and breaks under a third of that let go through 40 mm of slack: 20 kN carries the
/// tonne over the slack in 63 ms to 1.26 m/s, and its stop is `v √(k m)` = 89 kN on a hook that breaks at 78.
#[test]
fn a_hook_bears_its_load_and_breaks_when_it_is_snatched() {
    let limit = 2000.0 * G;
    let gently = |w: &mut World, c: &mut Coupling, full: DVec3| {
        // Taken up to its wall by a newton, and then loaded over a second.
        assert_eq!(run(w, c, 2400, full.normalize()), None);
        (0..240_u32).find_map(|k| run(w, c, 1, full * (f64::from(k) / 240.0))).or_else(|| run(w, c, 240, full))
    };
    let (mut w, mut c) = hooked();
    assert_eq!(gently(&mut w, &mut c, DVec3::NEG_X * 3.0 * limit), None);
    let borne = c.load().0.value();
    assert!((borne / (3.0 * limit) - 1.0).abs() < 0.01, "{borne}");
    // It is past its proof load of 2.5, and stays 3 to 4 % wider.
    assert_eq!(run(&mut w, &mut c, 240, DVec3::ZERO), None);
    assert!((0.03..0.04).contains(&c.opened()), "{}", c.opened());
    let (mut w, mut c) = hooked();
    assert!(matches!(gently(&mut w, &mut c, DVec3::X * 0.1 * limit), Some(Event::Opened(_))));
    let (mut w, mut c) = hooked();
    assert_eq!(run(&mut w, &mut c, 2400, DVec3::X), None);
    let Some(Event::Broke(by)) = run(&mut w, &mut c, 240, DVec3::NEG_X * 2e4) else { panic!("held") };
    assert!(by.value() > 4.0 * limit && c.state() == State::Failed, "{by:?}");
    assert_eq!(w.faults(), 0);
}

/// 500 kg on one side of a 0.45 m sheave of efficiency 0.98 and a pull on the other: the load stands wherever it is let
/// go for any pull from `η W` to `W / η`, rises past the second and sinks under the first.
#[test]
fn a_rope_loses_its_sheaves_share_of_the_pull() {
    let weight = 500.0 * G;
    let moved = |pull: f64| {
        let mut w = World::new(Settings::default());
        let top = Pose::at(DVec3::Y * 6.0);
        let steel = Material::STEEL;
        let frame = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.1)), steel, top)).unwrap();
        let disc = Shape::Cylinder { half_length: m(0.05), radius: m(0.43) };
        let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        let disc = w.add_body(&BodyDesc::dynamic(disc, steel, Pose::new(top.position, turn))).unwrap();
        w.ignore_contacts(frame, disc);
        let mut desc = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
        desc.frame_parent = turn;
        let hinge = w.add_joint(frame, disc, &desc).unwrap();
        let mut lump = |x: f64, kg: f64| {
            let side = (kg / steel.density.value()).cbrt();
            let at = Pose::at(DVec3::new(x, 3.0, 0.0));
            w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(side)), steel, at)).unwrap()
        };
        let (load, hand) = (lump(0.45, 500.0), lump(-0.45, 5.0));
        let rim = Sheave {
            centre: DVec3::ZERO,
            axis: DVec3::X,
            radius: m(0.45),
            sense: Sense::Negative,
            grip: Grip::Turns,
            turns: 0,
        };
        let rope = RopeDesc {
            start: (hand, Anchor::Point(DVec3::ZERO)),
            sheaves: vec![(disc, rim)],
            end: (load, DVec3::ZERO),
            diameter: m(0.012),
            mass: kn_units::KilogramsPerMeter::new(0.0),
            stiffness: Newtons::new(7e6),
            retardation: kn_units::Seconds::new(0.01),
            tension: Newtons::new(weight),
        };
        let rope = w.add_rope(&rope).unwrap();
        let mut loss = SheaveLoss::new(rope, 0, hinge, m(0.45), crate::sheave::ROLLING);
        let start = w.pose(load).unwrap().position.y;
        for _ in 0..480 {
            loss.step(&mut w);
            let at = w.pose(hand).unwrap().position;
            w.apply_force(hand, DVec3::NEG_Y * (pull - 5.0 * G), at);
            w.step();
        }
        assert_eq!(w.faults(), 0);
        w.pose(load).unwrap().position.y - start
    };
    for share in [0.985, 1.0, 1.015] {
        assert!(moved(share * weight).abs() < 5e-3, "{share}: {}", moved(share * weight));
    }
    // Past it, what is over balance carries both weights and the disc's rim.
    let disc = 7850.0 * core::f64::consts::PI * 0.43_f64.powi(2) * 0.1 / 2.0 * (0.43_f64 / 0.45).powi(2);
    for (share, over) in [(1.06, 1.06 * 0.98 - 1.0), (0.94, 0.94 - 0.98)] {
        let hand = over * weight * 2.0_f64.powi(2) / 2.0 / (505.0 + disc);
        let went = moved(share * weight);
        assert!((went / hand - 1.0).abs() < 0.06, "{share}: {went} m against {hand}");
    }
}

/// A 1.4 t trailer on two wheels of 0.3 m behind a 1.5 t car, at `speed`, sliding on the head's axis: the world, the car,
/// the trailer and its overrun device, its breakaway cable 1 m long.
fn overrun(speed: f64) -> (World, [BodyId; 2], Overrun) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let mut add = |size: DVec3, x: f64, kg: f64| {
        made(&mut w, &[Part::new(Shape::cuboid(size), DVec3::ZERO)], Some(kg), DVec3::X * x, DVec3::X * speed).0
    };
    let car = add(DVec3::new(4.0, 1.4, 1.8), 2.5, 1500.0);
    let trailer = add(DVec3::new(4.0, 1.4, 1.8), -3.0, 1400.0);
    let slide = JointKind::Slider { limits: Some([m(0.0), Overrun::stroke()]) };
    let head = JointDesc::new(slide, DVec3::X * 3.0, DVec3::X * -2.5, DVec3::NEG_X);
    let head = w.add_joint(trailer, car, &head).unwrap();
    let cable = Breakaway { car: (car, DVec3::X * -2.0), trailer: (trailer, DVec3::X * 2.0), length: m(2.0) };
    (w, [car, trailer], Overrun::new(head, Kilograms::new(1400.0), 2, m(0.3)).with_cable(cable))
}

/// Slowed with its car at 0.2 and 0.5 `g` the trailer pushes the head with `D = (m a + β K) / (1 + β)` and brakes itself
/// with the rest, by the rule's own figures: 1.2 kN of 6.9 at half a `g`. Reversed, its brakes catch and then let go within
/// half a radian of its wheels; torn off, its cable draws the hand brake, which would hold it on the rule's 18 % slope.
#[test]
fn a_trailer_brakes_itself_by_its_push() {
    let (mass, radius) = (1400.0, 0.3);
    let weight = mass * G;
    let drive = |w: &mut World, bodies: [BodyId; 2], device: &mut Overrun, on_car: &dyn Fn(f64) -> f64| {
        let speed = w.velocity(bodies[1]).unwrap().0.x;
        let turn = Radians::new(speed / radius / 240.0);
        let brakes = 2.0 * device.step(w, turn).value() / radius * speed.signum();
        for (body, force) in [(bodies[0], on_car(brakes)), (bodies[1], -brakes)] {
            let at = w.pose(body).unwrap().position;
            w.apply_force(body, DVec3::X * force, at);
        }
        w.step();
        brakes
    };
    for a in [0.2, 0.5] {
        let (mut w, bodies, mut device) = overrun(20.0);
        let mut brakes = 0.0;
        for _ in 0..480 {
            brakes = drive(&mut w, bodies, &mut device, &|b| b - 2900.0 * a * G);
        }
        let gain = 0.5 / 0.07;
        let push = weight * (a + gain * 0.03) / (1.0 + gain);
        let hand = gain * (push - 0.03 * weight);
        assert!((brakes / hand - 1.0).abs() < 0.02, "{a}: brakes with {brakes} N against {hand}");
        let borne = w.joint_load(device.slide).unwrap();
        assert!(borne.force.is_finite() && !device.hand_drawn() && w.faults() == 0);
    }
    // Backed up from rest with 3 kN.
    let (mut w, bodies, mut device) = overrun(0.0);
    let force: Vec<f64> = (0..960).map(|_| drive(&mut w, bodies, &mut device, &|_| -3000.0).abs()).collect();
    let most = force.iter().copied().fold(0.0, f64::max);
    assert!(most > 300.0 && force[959] < 0.05 * weight, "{most} N, then {}", force[959]);
    assert!(w.velocity(bodies[1]).unwrap().0.x < -1.0);
    // Torn off at speed.
    let (mut w, bodies, mut device) = overrun(20.0);
    w.break_joint_now(device.slide);
    let mut brakes = 0.0;
    for _ in 0..240 {
        brakes = drive(&mut w, bodies, &mut device, &|_| 4000.0);
    }
    assert!(device.hand_drawn() && brakes > 0.18 * weight && brakes < 0.5 * weight, "{brakes}");
}
