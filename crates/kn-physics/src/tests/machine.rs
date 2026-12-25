//! A machine on the implicit solver against hand calculation: a trapeze's swing and its links' loads, a brake on it, and
//! that its world saves, wakes and goes back to its own solver.

use kn_articulation::{ExternalKind, JointKind};
use kn_math::DVec3;
use kn_units::{KilogramMetersSquared, Kilograms, NewtonMeters, NewtonSecondsPerMeter, NewtonsPerMeter, Seconds};

use crate::{
    AddedInertia, BodyDesc, BodyId, JointDesc, JointFriction, JointId, MachineRefusal, MassProperties, Material,
    PlainBearing, Pose, RowSide, Settings, Shape, World,
};

const LONG: f64 = 2.0;
const BAR: f64 = 40.0;
const LINK: f64 = 1.0;
const G: f64 = 9.806_65;

fn straight(at: DVec3) -> Pose {
    Pose::new(at, kn_math::DQuat::IDENTITY)
}

fn part(world: &mut World, at: Pose, half: DVec3, mass: f64) -> BodyId {
    let shape = Shape::Box { half_extents: half };
    let inertia = [0.01, 0.01, 0.01].map(KilogramMetersSquared::new);
    let mass = MassProperties { mass: Kilograms::new(mass), inertia, volume: shape.volume() };
    let id = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, at).with_mass(mass)).unwrap();
    world.set_group(id, 1);
    id
}

/// A 40 kg bar on two upright links of 2 m and 1 kg, hinged to a beam and to it along z, hanging `aside` rad: three links in
/// a tree and a loop, and its bar goes round without turning. The links' top hinges and the bar.
fn trapeze(aside: f64) -> (World, [JointId; 4], BodyId) {
    let mut world = World::new(Settings::default());
    let (joints, bar) = hang(&mut world, aside);
    (world, joints, bar)
}

/// [`trapeze`] in `world`.
pub(super) fn hang(world: &mut World, aside: f64) -> ([JointId; 4], BodyId) {
    let steel = Material::STEEL;
    let beam = Shape::Box { half_extents: DVec3::new(2.0, 0.05, 0.05) };
    let beam = world.add_body(&BodyDesc::fixed(beam, steel, straight(DVec3::ZERO))).unwrap();
    world.set_group(beam, 1);
    let down = DVec3::new(aside.sin(), -aside.cos(), 0.0) * LONG;
    let bar = part(world, straight(down), DVec3::new(0.8, 0.02, 0.02), BAR);
    let turned = kn_math::DQuat::from_rotation_z(aside);
    let hinge = JointKind::Hinge { limits: None };
    let mut joints = Vec::new();
    for x in [-0.5, 0.5] {
        let top = DVec3::X * x;
        let link = part(world, Pose::new(top + down * 0.5, turned), DVec3::new(0.02, 0.9, 0.02), LINK);
        // Each hinge's axis is z in the link and in the world.
        let desc = |a: DVec3, b: DVec3| JointDesc::new(hinge, a, b, DVec3::Z);
        let mut upper = desc(top, DVec3::Y * (0.5 * LONG));
        upper.frame_child = turned.inverse() * upper.frame_parent;
        let mut lower = desc(-DVec3::Y * (0.5 * LONG), top);
        lower.frame_parent = turned.inverse() * lower.frame_child;
        joints.push(world.add_joint(beam, link, &upper).unwrap());
        joints.push(world.add_joint(link, bar, &lower).unwrap());
    }
    ([joints[0], joints[1], joints[2], joints[3]], bar)
}

/// How far it hangs aside, rad.
fn angle(world: &World, bar: BodyId) -> f64 {
    let p = world.pose(bar).unwrap().position;
    p.x.atan2(-p.y)
}

/// It swings as `θ'' = −(g / L) (M + m) / (M + 2 m / 3 + 2 I / L²) sin θ`, its two links rods of 1 kg turned about their tops
/// (`m L² / 4 + 0.01` each), and at rest each top hinge carries half of all its weight.
#[test]
fn a_trapeze_swings_and_hangs_by_its_laws() {
    let (mut world, joints, bar) = trapeze(0.05);
    world.set_machine_solver(true);
    let turning = BAR * LONG * LONG + 2.0 * (LINK * 0.25 * LONG * LONG + 0.01);
    let pull = (BAR + LINK) * G * LONG;
    let period = core::f64::consts::TAU * (turning / pull).sqrt() * (1.0 + 0.05_f64.powi(2) / 16.0);
    let mut crossings = Vec::new();
    let mut was = angle(&world, bar);
    for k in 1..=4_800 {
        world.step();
        assert!(world.on_machine_solver());
        let now = angle(&world, bar);
        if was < 0.0 && now >= 0.0 {
            crossings.push((f64::from(k) - now / (now - was)) / 240.0);
        }
        was = now;
    }
    let took = (crossings.last().unwrap() - crossings[0]) / f64::from(u32::try_from(crossings.len() - 1).unwrap());
    assert!((took / period - 1.0).abs() < 1e-4, "a swing of {took} s for {period}");
    let (mut still, tops, _) = trapeze(0.0);
    still.set_machine_solver(true);
    for _ in 0..240 {
        still.step();
    }
    for joint in [tops[0], tops[2]] {
        let load = still.joint_load(joint).unwrap().force.length();
        assert!((load - 0.5 * (BAR + 2.0 * LINK) * G).abs() < 1e-2, "a hinge carries {load} N");
    }
    let _ = joints;
}

/// A brake of 50 N·m on one top hinge holds it at 0.05 rad, where its weight turns it back by 40.2 N·m (804 N·m a radian), and slips
/// at 0.15: it swings to where the brake has taken what the weight gave, `804 (cos θ − cos 0.15) = 50 (0.15 + θ)`, `θ` = 0.0254 on the
/// other side, and stays.
#[test]
fn a_brake_holds_it_and_slips() {
    for (aside, rests) in [(0.05, 0.05), (0.15, -0.0254)] {
        let (mut world, joints, bar) = trapeze(aside);
        world.set_machine_solver(true);
        let brake = ExternalKind::Bounded { cap: 50.0, slope: 0.0, rate: 0.0 };
        let row = world.add_external_row(&[RowSide::Joint { joint: joints[0], j: DVec3::X }], brake).unwrap();
        for k in 0..1_200 {
            world.step();
            // Once it stands it sleeps, and no solver steps it.
            assert!(k > 60 || world.on_machine_solver());
        }
        let at = angle(&world, bar);
        let pull = (BAR + LINK) * G * LONG * at.sin().abs();
        assert!((at - rests).abs() < 2e-4, "it hangs at {at}");
        let force = world.external_row_force(row).unwrap().abs();
        assert!((force - pull).abs() < 1e-2, "the brake gives {force} for {pull}");
    }
}

/// Dry friction of 50 N·m in the hinge that closes its loop holds and stops it as a brake on a top hinge does
/// ([`a_brake_holds_it_and_slips`]): the bar does not turn, so each of the four hinges turns by the swing's angle.
#[test]
fn a_hinge_that_closes_its_loop_rubs_too() {
    for (aside, rests) in [(0.05, 0.05), (0.15, -0.0254)] {
        let (mut world, joints, bar) = trapeze(aside);
        world.set_machine_solver(true);
        let rub = JointFriction { torque: NewtonMeters::new(50.0), ..JointFriction::default() };
        world.set_joint_friction(joints[3], rub);
        for k in 0..1_200 {
            world.step();
            assert!(k > 60 || world.on_machine_solver());
        }
        let at = angle(&world, bar);
        assert!((at - rests).abs() < 2e-4, "it hangs at {at}");
    }
}

/// A world saved in the middle of its swing goes on bit for bit, one that is told to goes on with its own solver from where it
/// hung, and one whose bar meets a post stops at it, and stays on the solver.
#[test]
fn it_saves_and_goes_back_to_its_own_solver() {
    let (mut world, _, bar) = trapeze(0.1);
    world.set_machine_solver(true);
    for _ in 0..100 {
        world.step();
    }
    let mut read = World::restore(&world.save().unwrap()).unwrap();
    for _ in 0..100 {
        world.step();
        read.step();
    }
    assert!(read.on_machine_solver());
    assert_eq!(world.save().unwrap(), read.save().unwrap());
    // Two solvers a second apart at most by what each is off the law.
    let mut own = world.clone();
    own.set_machine_solver(false);
    for _ in 0..240 {
        world.step();
        own.step();
    }
    assert!(!own.on_machine_solver());
    assert!((angle(&world, bar) - angle(&own, bar)).abs() < 1e-3);
    let post = Shape::Box { half_extents: DVec3::new(0.1, 0.5, 0.5) };
    let post = BodyDesc::fixed(post, Material::STEEL, straight(DVec3::new(0.95, -LONG, 0.0)));
    world.add_body(&post).unwrap();
    let mut met = 0.0_f64;
    for _ in 0..960 {
        world.step();
        assert!(world.on_machine_solver());
        met = met.max(world.pose(bar).unwrap().position.x);
    }
    // The post's near face is at 0.85 m, the bar's end 0.8 m from its middle.
    assert!((met - 0.05).abs() < 1e-4, "it went to {met}");
}

/// A 40 kg crate on a floor of friction 0.5 pushed sideways: at 180 N, less than its 196 N of grip, it stands where it stood for
/// ten seconds; at 220 N it goes off at (220 − 196.1) / 40 = 0.597 m/s². Two crates, one on the other, press the floor with both
/// weights.
#[test]
fn crates_stand_and_slide_by_coulombs_law() {
    let crate_on = |world: &mut World, y: f64| {
        let shape = Shape::Box { half_extents: DVec3::splat(0.25) };
        let mass = MassProperties {
            mass: Kilograms::new(BAR),
            inertia: [BAR * 0.25 / 6.0; 3].map(KilogramMetersSquared::new),
            volume: shape.volume(),
        };
        let desc = BodyDesc::dynamic(shape, Material { friction: 0.5, ..Material::STEEL }, straight(DVec3::Y * y));
        world.add_body(&desc.with_mass(mass)).unwrap()
    };
    let floor = |world: &mut World| {
        let shape = Shape::Box { half_extents: DVec3::new(20.0, 0.5, 20.0) };
        let material = Material { friction: 0.5, ..Material::STEEL };
        world.add_body(&BodyDesc::fixed(shape, material, straight(DVec3::Y * -0.5))).unwrap()
    };
    let mut world = World::new(Settings::default());
    world.set_machine_solver(true);
    let ground = floor(&mut world);
    let _ = [0.25, 0.75].map(|y| crate_on(&mut world, y));
    for _ in 0..60 {
        world.step();
    }
    assert!(world.on_machine_solver(), "{:?}", world.machine_refusal());
    let mut touches = Vec::new();
    world.touches(ground, &mut touches);
    let carried = touches.iter().map(|t| t.force).sum::<DVec3>().length();
    assert!((carried - 2.0 * BAR * G).abs() < 0.5, "the floor carries {carried} N");
    for (push, a) in [(180.0, 0.0), (220.0, (220.0 - 0.5 * BAR * G) / BAR)] {
        let mut world = World::new(Settings::default());
        world.set_machine_solver(true);
        let _ = floor(&mut world);
        let body = crate_on(&mut world, 0.25);
        let steps = 480;
        for _ in 0..steps {
            let at = world.pose(body).unwrap().position;
            // Low on it, so that it does not tip.
            world.apply_force(body, DVec3::X * push, at - DVec3::Y * 0.2);
            world.step();
            assert!(world.on_machine_solver());
        }
        let (v, w) = world.velocity(body).unwrap();
        let want = a * f64::from(steps) / 240.0;
        assert!((v.x - want).abs() < 0.01 && w.length() < 1e-3, "{v} {w} for {want}");
        if a == 0.0 {
            assert!(world.pose(body).unwrap().position.x.abs() < 1e-4);
        }
    }
}

/// A bar of two halves of 20 kg and 0.8 m welded end to end, hung by a hinge 0.5 m either side of the weld from two links: each
/// link lifts its half's 196.1 N, 0.1 m outside its middle, so the weld carries no force and 19.6 N·m.
#[test]
fn a_weld_carries_what_its_halves_pass() {
    let mut world = World::new(Settings::default());
    let shape = Shape::Box { half_extents: DVec3::new(2.0, 0.05, 0.05) };
    let beam = world.add_body(&BodyDesc::fixed(shape, Material::STEEL, straight(DVec3::ZERO))).unwrap();
    world.set_group(beam, 1);
    let hinge = JointKind::Hinge { limits: None };
    let half = |side: f64| Pose::new(DVec3::new(0.4 * side, -LONG, 0.0), kn_math::DQuat::IDENTITY);
    let halves = [-1.0, 1.0].map(|s| part(&mut world, half(s), DVec3::new(0.4, 0.02, 0.02), 0.5 * BAR));
    let weld = JointDesc::new(JointKind::Fixed, DVec3::X * 0.4, DVec3::X * -0.4, DVec3::X);
    let weld = world.add_joint(halves[0], halves[1], &weld).unwrap();
    for (side, half) in [-1.0, 1.0].into_iter().zip(halves) {
        let (top, up) = (DVec3::X * (0.5 * side), DVec3::Y * (0.5 * LONG));
        let link = part(&mut world, straight(top - up), DVec3::new(0.02, 0.9, 0.02), LINK);
        world.add_joint(beam, link, &JointDesc::new(hinge, top, up, DVec3::Z)).unwrap();
        world.add_joint(link, half, &JointDesc::new(hinge, -up, DVec3::X * (0.1 * side), DVec3::Z)).unwrap();
    }
    world.set_machine_solver(true);
    for _ in 0..30 {
        world.step();
        assert!(world.on_machine_solver());
    }
    let load = world.joint_load(weld).unwrap();
    let want = 0.5 * BAR * G * 0.1;
    assert!(load.force.length() < 0.05, "{load:?}");
    assert!((load.moment.length() - want).abs() < 0.05, "{load:?} for {want}");
}

/// A 10 kg ball at 1 m/s along x with nothing on it, on the machine solver.
fn free_ball() -> (World, BodyId) {
    let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    world.set_machine_solver(true);
    let shape = Shape::Box { half_extents: DVec3::splat(0.05) };
    let inertia = [0.01, 0.01, 0.01].map(KilogramMetersSquared::new);
    let mass = MassProperties { mass: Kilograms::new(10.0), inertia, volume: shape.volume() };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, straight(DVec3::ZERO)).with_mass(mass);
    desc.velocity = DVec3::X;
    let ball = world.add_body(&desc).unwrap();
    (world, ball)
}

/// The same on a spring of `hertz` whose force is its mean over a step (`World::average_external_row`), `gap`
/// from its rest, bounded to `most` pulling.
fn sprung(hertz: f64, gap: f64, most: f64) -> (World, BodyId, f64) {
    let (mut world, ball) = free_ball();
    let omega = 2.0 * core::f64::consts::PI * hertz;
    let kind = ExternalKind::Compliant {
        stiffness: 10.0 * omega * omega,
        damping: 0.0,
        position: -gap,
        least: f64::NEG_INFINITY,
        most,
    };
    let side = RowSide::Body { body: ball, force: DVec3::X, point: DVec3::ZERO, moment: DVec3::ZERO };
    let row = world.add_external_row(&[side], kind).unwrap();
    assert!(world.average_external_row(row, true));
    (world, ball, omega)
}

/// On the spring that takes nothing it swings as far in its tenth second as in its first, at 2, 8 and 30 Hz.
#[test]
fn a_spring_at_its_mean_force_swings_on_in_the_machine() {
    for hertz in [2.0, 8.0, 30.0] {
        let (mut world, ball, omega) = sprung(hertz, 0.0, f64::INFINITY);
        let mut far = [0.0_f64; 2];
        for n in 0..2400 {
            world.step();
            assert!(world.on_machine_solver(), "{:?}", world.machine_refusal());
            let x = world.pose(ball).unwrap().position.x;
            if n < 240 {
                far[0] = far[0].max(x);
            } else if n >= 2160 {
                far[1] = far[1].max(x);
            }
        }
        assert!((far[1] / far[0] - 1.0).abs() < 2e-3, "{hertz} Hz: {far:?} m, by its law {}", 1.0 / omega);
    }
}

/// A damper weighs nothing: a 10 kg ball on a spring of 1.5 Hz damped at 0.3 of critical, by a row and by a slide of its own, dies
/// down at `ζ ω` and swings at `ω √(1 − ζ²)` within 3 % at 30 steps a second, where a damper taken at the step's end is 9 % out. What it does is read off four places in a row, which
/// a linear step carries on as `x₁ = p x₀ − q x₋₁`, `q` the square of what a step leaves of it.
#[test]
fn a_damper_weighs_nothing_in_the_machine() {
    let (share, h) = (0.3, 1.0 / 30.0);
    for on_slide in [false, true] {
        let (mut world, ball) = free_ball();
        assert!(world.set_step(Seconds::new(h)));
        let omega = 3.0 * core::f64::consts::PI;
        let (stiffness, damping) = (10.0 * omega * omega, 20.0 * share * omega);
        if on_slide {
            let mut desc = JointDesc::new(JointKind::Slider { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::X);
            desc.compliance.linear_stiffness = NewtonsPerMeter::new(stiffness);
            desc.compliance.linear_damping = NewtonSecondsPerMeter::new(damping);
            let far = Shape::Box { half_extents: DVec3::splat(0.1) };
            let post = world.add_body(&BodyDesc::fixed(far, Material::STEEL, straight(DVec3::Y))).unwrap();
            desc.anchor_parent = -DVec3::Y;
            world.add_joint(post, ball, &desc).unwrap();
        } else {
            let (least, most) = (f64::NEG_INFINITY, f64::INFINITY);
            let kind = ExternalKind::Compliant { stiffness, damping, position: 0.0, least, most };
            let side = RowSide::Body { body: ball, force: DVec3::X, point: DVec3::ZERO, moment: DVec3::ZERO };
            let row = world.add_external_row(&[side], kind).unwrap();
            assert!(world.average_external_row(row, true));
        }
        let mut x = [0.0; 6];
        for x in &mut x {
            world.step();
            assert!(world.on_machine_solver(), "{:?}", world.machine_refusal());
            *x = world.pose(ball).unwrap().position.x;
        }
        let [_, _, a, b, c, d] = x;
        let det = a * c - b * b;
        let (p, q) = ((a * d - b * c) / det, (b * d - c * c) / det);
        let left = q.sqrt();
        let (dies, swings) = (-left.ln() / h, (p / (2.0 * left)).acos() / h);
        assert!((dies / (share * omega) - 1.0).abs() < 0.03, "dies down at {dies} a second, not {}", share * omega);
        let want = omega * (1.0 - share * share).sqrt();
        assert!((swings / want - 1.0).abs() < 0.03, "swings at {swings} rad/s, not {want}");
    }
}

/// Struck, a spring that only pushes gives back the speed it took.
#[test]
fn a_spring_that_only_pushes_returns_what_it_took_in_the_machine() {
    for (hertz, gap) in [(8.0, 0.030), (8.0, 0.031), (20.0, 0.0322), (3.0, 0.0333)] {
        let (mut world, ball, _) = sprung(hertz, gap, 0.0);
        for _ in 0..120 {
            world.step();
        }
        let v = world.velocity(ball).unwrap().0.x;
        assert!((v + 1.0).abs() < 0.05, "{hertz} Hz, {gap} m off: back at {v} m/s");
    }
}

/// A clutch let go is a row that may bear nothing, and slips by its oil alone the step after, a damper with no bounds: the 10 kg ball it
/// drags at 1 m/s slows by `1 / (1 + a + a² / 2)`, `a = h c / m`, a step from there on (`kn-implicit`, `rows.rs`, `late`).
#[test]
fn a_row_that_loses_its_bounds_leaves_them() {
    let (mut world, ball, _) = sprung(1.0, 10.0, 0.0);
    let side = RowSide::Body { body: ball, force: DVec3::X, point: DVec3::ZERO, moment: DVec3::ZERO };
    let clutch = world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).unwrap();
    let oil = ExternalKind::Compliant {
        stiffness: 0.0,
        damping: 24.0,
        position: 0.0,
        least: f64::NEG_INFINITY,
        most: f64::INFINITY,
    };
    world.step();
    assert!(world.set_external_row(clutch, oil));
    let mut want = 1.0;
    for _ in 0..240 {
        world.step();
        let a = 24.0 / (240.0 * 10.0);
        want /= 1.0 + a + 0.5 * a * a;
        assert!(world.on_machine_solver(), "{:?}", world.machine_refusal());
    }
    let v = world.velocity(ball).unwrap().0.x;
    assert!((v - want).abs() < 1e-9, "{v} m/s against {want}");
}

/// Two trapezes and nothing between them are two machines: each swings as it does alone to the last bit, the second braked at a hinge and the first
/// not (they hang in one place, and are of one group, which does not touch itself). A damper between their bars makes them one, and draws them to one swing.
#[test]
fn machines_apart_swing_as_alone_until_something_ties_them() {
    let sides = [0.3, -0.2];
    let brake = |world: &mut World, joints: [JointId; 4]| {
        let row = [RowSide::Joint { joint: joints[0], j: DVec3::X }];
        world.add_external_row(&row, ExternalKind::Bounded { cap: 20.0, slope: 0.0, rate: 0.0 }).unwrap();
    };
    let mut alone = sides.map(trapeze);
    let mut both = World::new(Settings::default());
    let hung = [hang(&mut both, sides[0]), hang(&mut both, sides[1])];
    brake(&mut alone[1].0, alone[1].1);
    brake(&mut both, hung[1].0);
    both.set_machine_solver(true);
    alone.iter_mut().for_each(|a| a.0.set_machine_solver(true));
    for _ in 0..960 {
        both.step();
        for (a, h) in alone.iter_mut().zip(&hung) {
            a.0.step();
            let (one, two) = (angle(&a.0, a.2), angle(&both, h.1));
            assert_eq!(one.to_bits(), two.to_bits(), "{one} alone, {two} beside another");
        }
    }
    let side =
        |body, along: f64| RowSide::Body { body, force: DVec3::X * along, point: DVec3::ZERO, moment: DVec3::ZERO };
    let damper = ExternalKind::Compliant {
        stiffness: 0.0,
        damping: 200.0,
        position: 0.0,
        least: f64::NEG_INFINITY,
        most: f64::INFINITY,
    };
    both.add_external_row(&[side(hung[0].1, 1.0), side(hung[1].1, -1.0)], damper).unwrap();
    let apart = |world: &World| (world.pose(hung[0].1).unwrap().position - world.pose(hung[1].1).unwrap().position).x;
    let before = apart(&both).abs();
    for _ in 0..2_400 {
        both.step();
        assert!(both.on_machine_solver(), "{:?}", both.machine_refusal());
    }
    assert!(before > 0.05 && apart(&both).abs() < 0.1 * before, "{before} m apart, then {}", apart(&both));
}

/// Two shafts on a wall, the first with its weight 0.1 m off its axis and a rope's 40 N at 0.2 m down its rim, geared 2 to 1 to the
/// second, which a drive of 3 N·m turns: solved in their speeds alone they go as they do
/// where stops far off have them solved as bodies on hinges, and their bearings bear the same. The first's bears
/// its weight and the rope's pull less what its going round takes, `m (α r + ω² r)` across and along the arm.
#[test]
fn shafts_on_a_wall_turn_and_bear_as_bodies_do() {
    let drive = kn_articulation::Drive::Torque {
        torque: kn_units::NewtonMeters::new(3.0),
        damping: kn_units::NewtonMeterSecondsPerRadian::new(0.2),
    };
    let make = |stops: Option<f64>| {
        let mut world = World::new(Settings::default());
        let wall = Shape::Box { half_extents: DVec3::new(0.01, 0.01, 0.01) };
        let wall = world.add_body(&BodyDesc::fixed(wall, Material::STEEL, straight(DVec3::X * 5.0))).unwrap();
        let shafts = [0.1, 0.0].map(|off| {
            let at = DVec3::new(0.0, 4.0 * off - off, 10.0 * off);
            let wheel = part(&mut world, straight(at), DVec3::new(0.05, 0.05, 0.2), 6.0);
            let mut hinge = JointDesc::new(
                JointKind::Hinge { limits: stops.map(|q| [-q, q].map(kn_units::Radians::new)) },
                DVec3::ZERO,
                DVec3::X * -off,
                DVec3::Z,
            );
            hinge.anchor_parent = at - DVec3::X * (off + 5.0);
            (wheel, world.add_joint(wall, wheel, &hinge).unwrap())
        });
        let side = |k: usize, j: f64| RowSide::Joint { joint: shafts[k].1, j: DVec3::X * j };
        let gear = ExternalKind::Bounded { cap: 1e6, slope: 0.0, rate: 0.0 };
        world.add_external_row(&[side(0, 1.0), side(1, -2.0)], gear).unwrap();
        let pull = RowSide::Body {
            body: shafts[0].0,
            force: DVec3::NEG_Y,
            point: DVec3::new(0.1, 0.3, 1.0),
            moment: DVec3::ZERO,
        };
        world.add_external_row(&[pull], ExternalKind::Bounded { cap: 40.0, slope: 0.0, rate: 50.0 }).unwrap();
        world.set_joint_drive(shafts[1].1, drive);
        world.set_machine_solver(true);
        (world, shafts)
    };
    let ((mut one, shafts), (mut whole, others)) = (make(None), make(Some(1e6)));
    let (mut was, mut fastest) = (0.0, 0.0_f64);
    for k in 0..480 {
        for (world, shafts) in [(&mut one, &shafts), (&mut whole, &others)] {
            world.set_joint_drive(shafts[1].1, drive);
            world.step();
        }
        assert!(one.on_machine_solver() && whole.on_machine_solver());
        let Some(crate::JointMotion::Turning { rate, .. }) = one.joint_motion(shafts[0].1) else { panic!("a hinge") };
        let (rate, gain) = (rate.value(), (rate.value() - was) * 240.0);
        (was, fastest) = (rate, fastest.max(rate.abs()));
        if k % 60 == 59 {
            for (a, b) in shafts.iter().zip(&others) {
                let (a, b) = (one.joint_load(a.1).unwrap(), whole.joint_load(b.1).unwrap());
                // To what the shaft turns in the half step that the bodies' speeds and places stand apart, of the 98.8 N on it.
                let (force, moment) = ((a.force - b.force).length(), (a.moment - b.moment).length());
                assert!(force < 0.025 * 98.8 && moment < 0.01, "{a:?} against {b:?}");
            }
            let turn = one.pose(shafts[0].0).unwrap().rotation;
            let arm = turn * DVec3::X * 0.1;
            let want = 6.0 * (DVec3::Z.cross(arm) * gain - arm * rate * rate) + DVec3::Y * (6.0 * G + 40.0);
            let axes = JointDesc::new(JointKind::Ball, DVec3::ZERO, DVec3::ZERO, DVec3::Z).frame_child;
            let force = turn * axes * one.joint_load(shafts[0].1).unwrap().force;
            // To the half step that a rate and a place stand apart, of the 98.8 N that hang on it.
            assert!((force - want).length() < 0.015 * 98.8, "{force} N for {want}");
        }
    }
    // To half of what the half step makes at their fastest, by which the bodies' speeds and places stand apart.
    let turned = |world: &World, body| world.pose(body).unwrap().rotation;
    let near = 0.5 * 0.5 * fastest / 240.0;
    for (a, b) in shafts.iter().zip(&others) {
        let apart = turned(&one, a.0).angle_between(turned(&whole, b.0));
        assert!(apart < near, "{apart} rad apart after two seconds, {near} asked");
    }
}

/// What slows a body as it moves, water or wind, is taken by the speed its step ends with, as the world's own solver takes it: a 40 kg bar on a
/// slide that a drag of 60 N s/m slows goes `1 / (1 + h c / m)` as fast a step, and one with its weight on a hinge and a damping
/// about it and along it, both at once, swings as it does on the world's own solver.
#[test]
fn what_a_wind_slows_is_slowed_alike() {
    let drag = |mass: f64, coupling: f64, inertia: f64| {
        use kn_math::DMat3;
        crate::BodyDamping {
            linear: DMat3::from_diagonal(DVec3::splat(mass)),
            coupling: DMat3::from_cols(DVec3::ZERO, DVec3::Z * coupling, DVec3::NEG_Y * coupling),
            angular: DMat3::from_diagonal(DVec3::splat(inertia)),
        }
    };
    let settings = Settings { gravity: DVec3::ZERO, ..Settings::default() };
    let mut world = World::new(settings);
    let wall = Shape::Box { half_extents: DVec3::splat(0.1) };
    let wall = world.add_body(&BodyDesc::fixed(wall, Material::STEEL, straight(DVec3::ZERO))).unwrap();
    let shape = Shape::Box { half_extents: DVec3::splat(0.1) };
    let inertia = [0.1; 3].map(KilogramMetersSquared::new);
    let mass = MassProperties { mass: Kilograms::new(BAR), inertia, volume: shape.volume() };
    let mut bar = BodyDesc::dynamic(shape, Material::STEEL, straight(DVec3::X * 3.0)).with_mass(mass);
    bar.velocity = DVec3::X * 2.0;
    let bar = world.add_body(&bar).unwrap();
    let slide = JointDesc::new(JointKind::Slider { limits: None }, DVec3::X * 3.0, DVec3::ZERO, DVec3::X);
    world.add_joint(wall, bar, &slide).unwrap();
    assert!(world.set_body_damping(bar, drag(60.0, 0.0, 0.0)));
    world.set_machine_solver(true);
    let mut want = 2.0;
    for _ in 0..240 {
        world.step();
        assert!(world.on_machine_solver(), "{:?}", world.machine_refusal());
        want /= 1.0 + 60.0 / (240.0 * BAR);
    }
    let v = world.velocity(bar).unwrap().0.x;
    assert!((v - want).abs() < 1e-9, "{v} m/s against {want}");

    let mut swings = [true, false].map(|on| {
        let (mut world, joints, _) = trapeze(0.6);
        world.set_machine_solver(on);
        let link = world.joint_bodies(joints[0]).unwrap().1;
        assert!(world.set_body_damping(link, drag(5.0, 1.5, 4.0)));
        (world, joints[0])
    });
    for _ in 0..720 {
        let [one, two] = swings.each_mut().map(|(world, joint)| {
            world.step();
            let Some(crate::JointMotion::Turning { angle, .. }) = world.joint_motion(*joint) else { panic!("a hinge") };
            angle.value()
        });
        assert!((one - two).abs() < 0.005, "{one} against {two} rad");
    }
}

/// Water put on a part between two steps, or a plain bearing on a ball, takes the machine off its solver for as long as it
/// lasts: neither changes how the world is joined, and the solver went on without the one and never came back after the
/// other.
#[test]
fn it_leaves_what_it_has_no_rows_for_and_comes_back() {
    let mut world = World::new(Settings::default());
    let beam = Shape::Box { half_extents: DVec3::splat(0.1) };
    let beam = world.add_body(&BodyDesc::fixed(beam, Material::STEEL, straight(DVec3::ZERO))).unwrap();
    let bar = part(&mut world, straight(DVec3::new(0.3, -1.0, 0.0)), DVec3::splat(0.1), BAR);
    let ball = JointDesc::new(JointKind::Ball, DVec3::ZERO, DVec3::new(-0.3, 1.0, 0.0), DVec3::Z);
    let ball = world.add_joint(beam, bar, &ball).unwrap();
    world.set_machine_solver(true);
    let went = |world: &mut World, why: Option<MachineRefusal>| {
        let mut own = world.clone();
        own.set_machine_solver(false);
        for _ in 0..60 {
            world.step();
            own.step();
            assert_eq!(world.machine_refusal(), why);
        }
        let apart = world.velocity(bar).unwrap().0 - own.velocity(bar).unwrap().0;
        assert!(why.is_none() || apart.length() < 1e-12, "{} m/s apart", apart.length());
    };
    went(&mut world, None);
    let water = kn_math::DMat3::IDENTITY * 80.0;
    assert!(world.set_added_inertia(bar, AddedInertia { mass: water, ..AddedInertia::NONE }));
    went(&mut world, Some(MachineRefusal::Fluid));
    assert!(world.set_added_inertia(bar, AddedInertia::NONE));
    went(&mut world, None);
    let bearing = PlainBearing { radius: kn_units::Meters::new(0.02), friction: 0.1 };
    assert!(world.set_joint_bearing(ball, Some(bearing)));
    went(&mut world, Some(MachineRefusal::Joint));
    assert!(world.set_joint_bearing(ball, None));
    went(&mut world, None);
}

/// 5 kg whose weight is 0.1 m off its hinge goes round at 3, 11 and 50 rad/s with nothing else on it: the hinge pulls `m ω² r` on it, 4.5, 60.5 and
/// 1,250 N, within 1 % on either solver.
#[test]
fn a_weight_off_its_hinge_pulls_as_hard_as_it_goes_round() {
    for machine in [false, true] {
        for turning in [3.0, 11.0, 50.0] {
            let mut world = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
            world.set_machine_solver(machine);
            let post = Shape::Box { half_extents: DVec3::splat(0.01) };
            let post = world.add_body(&BodyDesc::fixed(post, Material::STEEL, straight(DVec3::ZERO))).unwrap();
            world.set_group(post, 1);
            let arm = DVec3::X * 0.1;
            let shape = Shape::Box { half_extents: DVec3::splat(0.05) };
            let inertia = [0.01; 3].map(KilogramMetersSquared::new);
            let mass = MassProperties { mass: Kilograms::new(5.0), inertia, volume: shape.volume() };
            let mut body = BodyDesc::dynamic(shape, Material::STEEL, straight(arm)).with_mass(mass);
            (body.velocity, body.angular_velocity) = (DVec3::Y * (0.1 * turning), DVec3::Z * turning);
            let body = world.add_body(&body).unwrap();
            world.set_group(body, 1);
            let hinge = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, -arm, DVec3::Z);
            let hinge = world.add_joint(post, body, &hinge).unwrap();
            let mut pull = 0.0;
            for step in 0..240 {
                world.step();
                pull += if step < 120 { 0.0 } else { world.joint_load(hinge).unwrap().force.length() / 120.0 };
            }
            let (now, asked) = (world.velocity(body).unwrap().1.z, 5.0 * turning * turning * 0.1);
            println!("machine {machine} {turning} rad/s: {pull} N for {asked}, now {now} rad/s");
            assert!(
                (pull / asked - 1.0).abs() < 0.01 && (now / turning - 1.0).abs() < 0.01,
                "{machine} {turning}: {pull} for {asked}, {now}"
            );
        }
    }
}

/// A motor's line `T − c ω` on a wheel of 0.5 kg m² is taken at the speed each step ends with, by which its network counts the work it
/// did: `I (ω₁ − ω₀) = h (T − c ω₁)` to the last digits, whether the wheel is solved as a shaft or as a body, on its own damper too, which takes
/// `θ ω₁ + (1 − θ) ω₀` as any damper does.
#[test]
fn a_motor_gives_what_its_line_says_at_the_speed_it_reaches() {
    use kn_units::{NewtonMeterSecondsPerRadian, Radians};
    let (inertia, torque, fall, drag) = (0.5, 50.0, 40.0, 6.0);
    for (stops, drag) in [(None, 0.0), (Some(1e6), 0.0), (None, drag), (Some(1e6), drag)] {
        let mut world = World::new(Settings::default());
        let wall = Shape::Box { half_extents: DVec3::splat(0.01) };
        let wall = world.add_body(&BodyDesc::fixed(wall, Material::STEEL, straight(DVec3::ZERO))).unwrap();
        let shape = Shape::Box { half_extents: DVec3::splat(0.1) };
        let mass = MassProperties {
            mass: Kilograms::new(20.0),
            inertia: [inertia; 3].map(KilogramMetersSquared::new),
            volume: shape.volume(),
        };
        let wheel = BodyDesc::dynamic(shape, Material::STEEL, straight(DVec3::ZERO)).with_mass(mass);
        let wheel = world.add_body(&wheel).unwrap();
        world.set_group(wall, 1);
        world.set_group(wheel, 1);
        let limits = stops.map(|q| [-q, q].map(Radians::new));
        let mut hinge = JointDesc::new(JointKind::Hinge { limits }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
        hinge.compliance.angular_damping = NewtonMeterSecondsPerRadian::new(drag);
        let hinge = world.add_joint(wall, wheel, &hinge).unwrap();
        world.set_machine_solver(true);
        let (mut was, h) = (0.0, 1.0 / 240.0);
        for _ in 0..60 {
            let line = kn_articulation::Drive::Torque {
                torque: NewtonMeters::new(torque),
                damping: NewtonMeterSecondsPerRadian::new(fall),
            };
            world.set_joint_drive(hinge, line);
            world.step();
            let now = world.velocity(wheel).unwrap().1.z;
            let a = h * drag / inertia;
            let late = (1.0 + a) / (2.0 + a);
            let gave = torque - fall * now - drag * (late * now + (1.0 - late) * was);
            assert!((inertia * (now - was) / h - gave).abs() < 1e-6 * torque, "{stops:?} {drag}: {was} to {now}");
            was = now;
        }
        assert!(world.on_machine_solver() && (was / (torque / (fall + drag)) - 1.0).abs() < 1e-3, "{was} rad/s");
    }
}
