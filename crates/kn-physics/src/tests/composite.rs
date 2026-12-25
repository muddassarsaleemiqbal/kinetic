//! Composite welded links (`world/composite.rs`): welded bodies ride one link, and the welds' loads are read back
//! by tree statics. Each test runs the same world with composites and without (every weld a fixed joint of its
//! tree, solved link by link), and against a hand calculation where there is one.

use kn_math::DVec3;
use kn_units::Meters;

use super::{ground, joint_here, sixtieth};

use crate::{BodyDesc, BodyId, JointId, JointKind, JointLoad, Material, Member, Pose, Section, Settings, Shape, World};

/// A weld member 40 mm square, steel.
fn member() -> Member {
    Member { section: Section::Rectangle { y: Meters::new(0.04), z: Meters::new(0.04) }, material: Material::STEEL }
}

/// A steel bar from `a` to `b`, 60 mm square.
fn bar(w: &mut World, a: DVec3, b: DVec3) -> BodyId {
    let d = b - a;
    let turn = kn_math::DQuat::from_rotation_arc(DVec3::X, d.normalize());
    let shape = Shape::cuboid(DVec3::new(d.length(), 0.06, 0.06));
    w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::new((a + b) * 0.5, turn))).unwrap()
}

/// A weld holding a member between two bodies as they stand, at `at`.
fn weld(w: &mut World, a: BodyId, b: BodyId, at: DVec3) -> JointId {
    let d = joint_here(w, JointKind::Fixed, a, b, at, DVec3::X).with_member(member());
    w.add_joint(a, b, &d).unwrap()
}

/// A welded arm on a free hinge: a 0.4 m steel head hinged about z to a post, four 0.5 m bars welded end to end
/// out along x from it, a 0.5 m bar welded across from the second's far end along z, and a 0.2 m steel block welded
/// to the tip. Every weld holds a member. Returns the world, its bodies and its welds.
fn arm(composites: bool) -> (World, Vec<BodyId>, Vec<JointId>) {
    let mut w = World::default();
    w.set_composites(composites);
    let pivot = DVec3::new(0.0, 3.0, 0.0);
    let post = w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(pivot)));
    let post = post.unwrap();
    let head_at = pivot + DVec3::X * 0.3;
    let head = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), Material::STEEL, Pose::at(head_at)));
    let head = head.unwrap();
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, post, head, pivot + DVec3::X * 0.1, DVec3::Z);
    w.add_joint(post, head, &hinge).unwrap();
    let (mut bodies, mut welds) = (vec![head], Vec::new());
    let mut prev = head;
    let mut at = head_at + DVec3::X * 0.2;
    for k in 0..4 {
        let b = bar(&mut w, at, at + DVec3::X * 0.5);
        welds.push(weld(&mut w, prev, b, at));
        if k == 1 {
            let across = at + DVec3::X * 0.5;
            let side = bar(&mut w, across, across + DVec3::Z * 0.5);
            welds.push(weld(&mut w, b, side, across));
            bodies.push(side);
        }
        bodies.push(b);
        prev = b;
        at += DVec3::X * 0.5;
    }
    let tip_at = at + DVec3::X * 0.1;
    let tip = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(tip_at)));
    let tip = tip.unwrap();
    welds.push(weld(&mut w, prev, tip, at));
    bodies.push(tip);
    (w, bodies, welds)
}

/// The largest difference between two sets of loads, against the largest load: forces and moments apart.
fn load_error(a: &[JointLoad], b: &[JointLoad]) -> (f64, f64) {
    let biggest = |f: fn(&JointLoad) -> f64| a.iter().chain(b).map(f).fold(0.0, f64::max);
    let (fmax, mmax) = (biggest(|l| l.force.length()), biggest(|l| l.moment.length()));
    let worst = |f: fn(&JointLoad, &JointLoad) -> f64| a.iter().zip(b).map(|(x, y)| f(x, y)).fold(0.0, f64::max);
    (worst(|x, y| (x.force - y.force).length()) / fmax, worst(|x, y| (x.moment - y.moment).length()) / mmax)
}

/// Released level and pushed across its side bar's end each step, the welded arm swings down on its hinge for half a
/// second, its tip falling over a metre. With
/// composites and without, every body stands within 1e-12 m and 1e-12 rad of the other run's, and every weld's
/// force and moment agree within 1e-12 of the largest (measured: 5e-15 and 7e-15, rounding). The two runs solve the
/// same equations of motion (a weld adds no degree of freedom), and the welds' loads are the same tree statics read
/// two ways. With composites the arm is one link; without, a link a body.
#[test]
fn a_composite_moves_and_loads_its_welds_as_its_links_do() {
    let (mut a, bodies, welds) = arm(true);
    let (mut b, _, _) = arm(false);
    let start = a.pose(*bodies.last().unwrap()).unwrap().position;
    let (mut worst_pose, mut worst_load) = (0.0_f64, (0.0_f64, 0.0_f64));
    // Each step a push across the side bar's far end, a rider's own applied force.
    let side = bodies[2];
    let pushed = |w: &mut World| {
        let at = w.pose(side).unwrap().transform_point(DVec3::X * 0.25);
        w.apply_force(side, DVec3::new(0.0, 300.0, -200.0), at);
        w.step();
    };
    for _ in 0..120 {
        pushed(&mut a);
        pushed(&mut b);
        for &body in &bodies {
            let (pa, pb) = (a.pose(body).unwrap(), b.pose(body).unwrap());
            let turn = kn_math::rotation_vector(pa.rotation.inverse() * pb.rotation).length();
            worst_pose = worst_pose.max((pa.position - pb.position).length()).max(turn);
        }
        let la: Vec<JointLoad> = welds.iter().map(|&j| a.joint_load(j).unwrap()).collect();
        let lb: Vec<JointLoad> = welds.iter().map(|&j| b.joint_load(j).unwrap()).collect();
        let e = load_error(&la, &lb);
        worst_load = (worst_load.0.max(e.0), worst_load.1.max(e.1));
    }
    // The arm is one composite link, against a link a body.
    let links = |w: &World| w.trees.iter().map(|t| t.links.len()).sum::<usize>();
    assert_eq!((links(&a), links(&b)), (1, bodies.len()));
    let fell = start.y - a.pose(*bodies.last().unwrap()).unwrap().position.y;
    assert!(fell > 1.0, "the tip fell only {fell} m");
    assert!(a.joint_load(welds[0]).unwrap().moment.length() > 100.0, "the root weld carries nothing");
    assert!(worst_pose < 1e-12, "the runs stood {worst_pose} apart");
    assert!(worst_load.0 < 1e-12 && worst_load.1 < 1e-12, "loads apart by {worst_load:?} of the largest");
    assert_eq!((a.faults(), b.faults()), (0, 0));
}

/// A welded dumbbell spinning in no gravity: two 0.2 m steel blocks (62.8 kg) welded to the ends of a 1 m bar, the
/// bar welded at its middle to a hub, spun about the hub's axis at 10 rad/s. Each end weld pulls its block round
/// with the centripetal force `m ω² r` (r = 0.6 m to the block's centre: 3.77 kN), along the bar. Tolerance 1e-6,
/// both ways.
#[test]
fn a_spinning_composite_pulls_its_ends_round_by_their_welds() {
    for composites in [true, false] {
        let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
        w.set_composites(composites);
        let hub = w.add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), Material::STEEL, Pose::IDENTITY));
        let hub = hub.unwrap();
        let left = bar(&mut w, DVec3::ZERO, DVec3::X * -0.5);
        let right = bar(&mut w, DVec3::ZERO, DVec3::X * 0.5);
        weld(&mut w, hub, left, DVec3::ZERO);
        weld(&mut w, hub, right, DVec3::ZERO);
        let block = |w: &mut World, x: f64| {
            let shape = Shape::cuboid(DVec3::splat(0.2));
            w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::X * x))).unwrap()
        };
        let (a, b) = (block(&mut w, -0.6), block(&mut w, 0.6));
        let ends = [weld(&mut w, left, a, DVec3::X * -0.5), weld(&mut w, right, b, DVec3::X * 0.5)];
        w.teleport(hub, Pose::IDENTITY, DVec3::ZERO, DVec3::Y * 10.0).unwrap();
        for _ in 0..12 {
            sixtieth(&mut w);
        }
        let expected = 7850.0 * 0.008 * 100.0 * 0.6;
        for j in ends {
            let load = w.joint_load(j).unwrap();
            let pull = load.force.length();
            assert!((pull / expected - 1.0).abs() < 1e-6, "composites {composites}: {pull} N, expected {expected}");
            assert!(load.shear().value() < 1e-6 * expected, "composites {composites}: {load:?}");
        }
        assert_eq!(w.faults(), 0);
    }
}

/// A welded bracket standing on the ground on its foot: a 0.8 × 0.2 × 0.8 m steel foot (1 t) welded under a
/// 1 m bar held out level from a 0.2 m block above the foot, the bar carrying a 0.2 m block at its end. The tree is
/// built from the bar down, so the foot is the rider the ground pushes. Its weld carries the rest's weight and
/// moment, whatever the contacts' share between them (`M = m_bar g L/2 + m_end g L` about the weld, and
/// `m g` across it): the ground's push reaches it through the rows' impulses on the foot. Tolerance 1 %, both ways.
#[test]
fn a_rider_on_the_ground_loads_its_weld_through_its_contacts() {
    for composites in [true, false] {
        let mut w = World::default();
        w.set_composites(composites);
        ground(&mut w);
        let block = |w: &mut World, at: DVec3, size: DVec3| {
            w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(at))).unwrap()
        };
        let post = block(&mut w, DVec3::new(0.0, 0.3, 0.0), DVec3::splat(0.2));
        let beam = bar(&mut w, DVec3::new(0.1, 0.3, 0.0), DVec3::new(1.1, 0.3, 0.0));
        let end = block(&mut w, DVec3::new(1.2, 0.3, 0.0), DVec3::splat(0.2));
        let foot = block(&mut w, DVec3::new(0.0, 0.1, 0.0), DVec3::new(0.8, 0.2, 0.8));
        weld(&mut w, beam, post, DVec3::new(0.1, 0.3, 0.0));
        weld(&mut w, beam, end, DVec3::new(1.1, 0.3, 0.0));
        let base = weld(&mut w, post, foot, DVec3::new(0.0, 0.2, 0.0));
        for _ in 0..60 {
            sixtieth(&mut w);
        }
        let g = w.settings().g().value();
        let (m_post, m_bar, m_end) = (7850.0 * 0.008, 7850.0 * 0.0036, 7850.0 * 0.008);
        let weight = (m_post + m_bar + m_end) * g;
        // The moment about the weld's vertical line through the post's centre.
        let moment = m_bar * g * 0.6 + m_end * g * 1.2;
        let load = w.joint_load(base).unwrap();
        let (pushed, bent) = (load.force.length(), load.moment.length());
        assert!((pushed / weight - 1.0).abs() < 0.01, "composites {composites}: {pushed} N, expected {weight}");
        assert!((bent / moment - 1.0).abs() < 0.01, "composites {composites}: {bent} N·m, expected {moment}");
        assert_eq!(w.faults(), 0);
    }
}

/// A beam of two 0.5 m steel bars welded end to end, hinged about z to a wall at its left end and held at its right
/// by a ball joint to a second wall, a loop (round 13 review, finding 5). The hinge is driven by 2 kN·m one way and
/// the other in turn, so each substep's free motion turns the beam before the loop pulls it back. The loop's force,
/// held through the free motion, acts at its anchor fixed in the link: the link's bias force takes it there as the
/// position correction leaves it, and so must the rider that carries the anchor, or the composite's welds read a
/// load the link does not pass (the first weld entry, the link's own joint's, against its transmitted force:
/// before the fix, apart by the held force times the lever's turn). They agree within 1e-9 of the largest.
#[test]
fn a_held_loop_force_loads_the_rider_as_it_loads_the_link() {
    let mut w = World::default();
    let pivot = DVec3::new(0.0, 3.0, 0.0);
    let wall = |w: &mut World, at: DVec3| {
        w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.2)), Material::STEEL, Pose::at(at))).unwrap()
    };
    let left = wall(&mut w, pivot - DVec3::X * 0.1);
    let right = wall(&mut w, pivot + DVec3::X * 1.1);
    let a = bar(&mut w, pivot, pivot + DVec3::X * 0.5);
    let b = bar(&mut w, pivot + DVec3::X * 0.5, pivot + DVec3::X);
    for body in [left, right, a, b] {
        w.set_group(body, 1);
    }
    let hinge = joint_here(&w, JointKind::Hinge { limits: None }, left, a, pivot, DVec3::Z);
    let hinge = w.add_joint(left, a, &hinge).unwrap();
    weld(&mut w, a, b, pivot + DVec3::X * 0.5);
    let ball = joint_here(&w, JointKind::Ball, right, b, pivot + DVec3::X, DVec3::X);
    let ball = w.add_joint(right, b, &ball).unwrap();
    assert!(w.is_loop(ball), "the ball should close a loop");
    let mut worst = 0.0_f64;
    for k in 0..60 {
        let torque = if k % 2 == 0 { 2000.0 } else { -2000.0 };
        let drive = crate::Drive::Torque {
            torque: kn_units::NewtonMeters::new(torque),
            damping: kn_units::NewtonMeterSecondsPerRadian::new(0.0),
        };
        w.set_joint_drive(hinge, drive);
        w.step();
        let h = w.settings().substep_length(w.substeps_last()).value();
        let g = w.settings().gravity;
        let (t, li) = w
            .trees
            .iter()
            .find_map(|t| t.links.iter().position(|l| l.riders.len() == 2).map(|li| (t, li)))
            .expect("the beam is one composite link");
        let l = &t.links[li];
        let first = t.weld_forces(li, g, h, &[])[0];
        let dv = l.dyn_.dv;
        let scale = dv.ang.length().max(dv.lin.length());
        worst = worst.max((first.ang - dv.ang).length().max((first.lin - dv.lin).length()) / scale);
    }
    assert!(worst < 1e-9, "the riders' sum and the link's transmitted force are {worst} of the largest apart");
    assert_eq!(w.faults(), 0);
}

/// Scene G's fragments at rest (#84): two of its members (0.25 m steel bars, 80 mm square) welded end to end lie flat
/// on the ground, and a second such pair lies across them, a composite on a composite. In four seconds both fall
/// asleep and report no velocity. Solved by the general solver's single relaxing sweep, G's resting fragments ended
/// each step at 2.6 mm/s and 22 mrad/s while their positions held, and the pile never slept (decisions §31).
#[test]
fn welded_pairs_resting_on_each_other_fall_asleep() {
    let mut w = World::default();
    ground(&mut w);
    let bar = Shape::cuboid(DVec3::new(0.25, 0.08, 0.08));
    let mut bodies = Vec::new();
    for (k, along) in [(0.0, DVec3::X), (1.0, DVec3::Z)] {
        let y = 0.04 - 1e-4 + k * (0.08 - 1e-4);
        let turn = kn_math::DQuat::from_rotation_arc(DVec3::X, along);
        let at = |s: f64| Pose::new(DVec3::new(0.0, y, 0.0) + along * s, turn);
        let a = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, at(-0.125))).unwrap();
        let b = w.add_body(&BodyDesc::dynamic(bar, Material::STEEL, at(0.125))).unwrap();
        weld(&mut w, a, b, DVec3::new(0.0, y, 0.0));
        bodies.extend([a, b]);
    }
    for _ in 0..240 {
        sixtieth(&mut w);
    }
    for (k, body) in bodies.into_iter().enumerate() {
        let (v, spin) = w.velocity(body).unwrap();
        assert!(w.is_asleep(body), "{body:?} awake at {v} m/s, {spin} rad/s");
        assert_eq!((v, spin), (DVec3::ZERO, DVec3::ZERO), "{body:?} asleep but moving");
        let (stands, want) = (w.pose(body).unwrap().position.y, if k < 2 { 0.04 } else { 0.12 });
        assert!((stands - want).abs() < 2e-3, "{body:?} stands at {stands}");
    }
}

/// A 0.4 m steel cube resting on the ground with a 0.4 m steel bar (0.1 m square) welded out from its side, the bar's
/// centre 0.2 m beyond the weld: the weld carries the bar's weight `m g` as shear and its moment `m g · 0.2 m`
/// (statics). After a second's settling, the weld reads both within 1 %.
#[test]
fn a_resting_composites_weld_reads_its_statics() {
    let mut w = World::default();
    ground(&mut w);
    let cube = Shape::cuboid(DVec3::splat(0.4));
    let base =
        w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::new(0.0, 0.2 - 1e-4, 0.0)))).unwrap();
    let arm = Shape::cuboid(DVec3::new(0.4, 0.1, 0.1));
    let bar = w.add_body(&BodyDesc::dynamic(arm, Material::STEEL, Pose::at(DVec3::new(0.4, 0.3, 0.0)))).unwrap();
    let joint = weld(&mut w, base, bar, DVec3::new(0.2, 0.3, 0.0));
    for _ in 0..60 {
        sixtieth(&mut w);
    }
    let m = Material::STEEL.density.value() * 0.4 * 0.1 * 0.1;
    let g = w.settings().g().value();
    let load = w.joint_load(joint).unwrap();
    let (force, moment) = (load.force.length(), load.moment.length());
    assert!((force / (m * g) - 1.0).abs() < 0.01, "the weld carries {force} N, the bar weighs {} N", m * g);
    assert!((moment / (m * g * 0.2) - 1.0).abs() < 0.01, "the weld's moment {moment} N m, statics {}", m * g * 0.2);
}

/// Two 0.1 m cubes of 1 kg welded face to face at the origin, in no gravity, spun at 24 rad/s about z through their
/// common centre and carried at `boost` m/s along x; with `weak`, their weld's member is 0.1 mm square, so the
/// centripetal pull breaks it on the first step. The world and the two cubes.
fn spun_pair(composites: bool, boost: f64, weak: bool) -> (World, [BodyId; 2], JointId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    w.set_composites(composites);
    let kg = Material { density: kn_units::KilogramsPerCubicMeter::new(1000.0), ..Material::STEEL };
    let spin = DVec3::Z * 24.0;
    let cube = |w: &mut World, x: f64| {
        let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), kg, Pose::at(DVec3::X * x));
        d.velocity = DVec3::X * boost + spin.cross(DVec3::X * x);
        d.angular_velocity = spin;
        w.add_body(&d).unwrap()
    };
    let (a, b) = (cube(&mut w, -0.05), cube(&mut w, 0.05));
    let side = if weak { 1e-4 } else { 0.04 };
    let member = Member { section: Section::Rectangle { y: Meters::new(side), z: Meters::new(side) }, ..member() };
    let d = joint_here(&w, JointKind::Fixed, a, b, DVec3::ZERO, DVec3::X).with_member(member);
    let j = w.add_joint(a, b, &d).unwrap();
    (w, [a, b], j)
}

/// The round 16 review, findings 1 and 3: a welded pair moving as one rigid body keeps its momentum `2 kg × boost`
/// along x and its kinetic energy (`½ M v² + ½ I ω²`, `I = 2 (m a²/6 + m 0.05²)`), each cube's velocity reads its
/// own centre's, and its weld pulls each cube round with `m ω² r` (28.8 N) whatever its speed of travel: a rigid
/// motion's loads do not depend on the frame they are seen from. Broken by that pull, the two pieces keep the
/// pair's momentum. The packed path published the end velocity about the substep's start centre: each cube read
/// 1.2 m/s across, and the weld 28.8 N more per 12 m/s of travel. Tolerances: loads and energy 1e-9 relative;
/// momentum 1e-7 kg m/s over 24 steps (measured: the packed path 7e-16; the tree of two links 9.7e-9, the same with
/// or without the boost, Runge-Kutta's error on a turn of 0.1 rad a step).
#[test]
fn a_welded_pair_keeps_its_momentum_and_loads_in_any_frame() {
    for composites in [true, false] {
        let (omega, r, m) = (24.0, 0.05, 1.0);
        let pull = m * omega * omega * r;
        let mut loads = Vec::new();
        for boost in [0.0, 12.0] {
            let (mut w, cubes, weld) = spun_pair(composites, boost, false);
            let energy = 0.5 * 2.0 * boost * boost + 0.5 * 2.0 * (m * 0.01 / 6.0 + m * r * r) * omega * omega;
            for step in 0..24 {
                w.step();
                let momentum: DVec3 = cubes.iter().map(|&c| w.velocity(c).unwrap().0 * m).sum();
                let off = (momentum - DVec3::X * 2.0 * boost).length();
                assert!(off < 1e-7, "composites {composites}, {boost} m/s, step {step}: {momentum}");
                let e = w.kinetic_energy().value();
                assert!((e / energy - 1.0).abs() < 1e-9, "composites {composites}, {boost} m/s: {e} J, not {energy}");
            }
            let load = w.joint_load(weld).unwrap();
            assert!((load.force.length() / pull - 1.0).abs() < 1e-6, "composites {composites}: {load:?}, not {pull} N");
            loads.push(load.force);
        }
        let apart = (loads[0] - loads[1]).length();
        assert!(apart < 1e-9 * pull, "composites {composites}: the weld reads {:?} and {:?}", loads[0], loads[1]);
        let (mut w, cubes, weld) = spun_pair(composites, 12.0, true);
        w.step();
        w.step();
        assert!(w.is_broken(weld), "composites {composites}: the weak weld held");
        let momentum: DVec3 = cubes.iter().map(|&c| w.velocity(c).unwrap().0 * m).sum();
        assert!((momentum - DVec3::X * 24.0).length() < 1e-9 * 24.0, "composites {composites}: broken, {momentum}");
    }
}

/// The round 16 review, finding 2: a 0.1 m cube of 1 kg welded on top of a 1 kg foot (the foot the weld's child),
/// gliding at 0.1 m/s on a frictionless floor, the foot alone touching it, contacts found every `detect` steps. The
/// world and the weld.
fn glider(detect: usize) -> (World, JointId) {
    glide(detect, 0.1, 0.0, true)
}

/// [`glider`] carried at `speed` along x, on a floor of friction `mu`, composites on or off.
fn glide(detect: usize, speed: f64, mu: f64, composites: bool) -> (World, JointId) {
    glide_on(detect, speed, mu, composites, false)
}

/// [`glide`], on a fixed floor or, `tree`, on a 10 t plate lying on it and hinged to it at its far end: a link of a
/// tree, whose contacts with the pair are rows of the general solver on a shared packed body.
fn glide_on(detect: usize, speed: f64, mu: f64, composites: bool, tree: bool) -> (World, JointId) {
    let mut w = World::new(Settings { detect_steps: detect, ..Settings::default() });
    w.set_composites(composites);
    let ice = Material { friction: mu, ..Material::CONCRETE };
    let floor = Shape::cuboid(DVec3::new(400.0, 1.0, 100.0));
    w.add_body(&BodyDesc::fixed(floor, ice, Pose::at(DVec3::new(0.0, -0.5, 0.0)))).unwrap();
    let lift = if tree {
        let deck = Material { density: kn_units::KilogramsPerCubicMeter::new(1250.0), ..ice };
        let plate = BodyDesc::dynamic(Shape::cuboid(DVec3::new(40.0, 0.1, 2.0)), deck, Pose::at(DVec3::Y * 0.05));
        let plate = w.add_body(&plate).unwrap();
        // Hinged to a post of its own: bodies a joint joins do not touch, and the plate must rest on the floor.
        let post = Shape::cuboid(DVec3::splat(0.1));
        let post = w.add_body(&BodyDesc::fixed(post, ice, Pose::at(DVec3::new(-20.1, 0.05, 0.0)))).unwrap();
        let pivot = DVec3::new(-20.0, 0.05, 0.0);
        let hinge = joint_here(&w, JointKind::Hinge { limits: None }, post, plate, pivot, DVec3::Z);
        w.add_joint(post, plate, &hinge).unwrap();
        0.1
    } else {
        0.0
    };
    let kg = Material { density: kn_units::KilogramsPerCubicMeter::new(1000.0), friction: mu, ..Material::STEEL };
    let cube = |w: &mut World, y: f64| {
        let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.1)), kg, Pose::at(DVec3::Y * y));
        d.velocity = DVec3::X * speed;
        w.add_body(&d).unwrap()
    };
    let (foot, top) = (cube(&mut w, 0.05 + lift), cube(&mut w, 0.15 + lift));
    let d = joint_here(&w, JointKind::Fixed, top, foot, DVec3::Y * (0.1 + lift), DVec3::X).with_member(member());
    let weld = w.add_joint(top, foot, &d).unwrap();
    (w, weld)
}

/// The round 17 review, finding 1: a weld's load does not depend on how fast its pair is carried. The review read
/// the riders' impulses as taken about the substep's start centre and the readout about its end, which would give
/// the weld a moment `(h v) × F` from the floor's load: 0.98 N m about z at 12 m/s. The glider's weld, at rest and
/// carried at 12 m/s, contacts found every step and every fourth, composites on and off: on a frictionless fixed
/// floor its force and moment are the same at every step from the tenth to 1e-9 of that 0.98 N m; on a frictionless
/// 10 t plate hinged to the floor (a tree link, whose contacts with the pair are rows of the general solver on a
/// shared packed body), once settled, its moment about z within 1e-3 of it: a thousandth of what the defect would
/// read, where the pair, at another place on the plate at each speed, feels the plate's rocking on the floor
/// otherwise by about 1e-4.
#[test]
fn a_welds_load_does_not_depend_on_its_speed_of_travel() {
    travel_agrees(0.0, [0.0, 12.0], (false, 1e-9));
    travel_agrees(0.0, [0.0, 12.0], (true, 1e-3));
}

/// [`a_welds_load_does_not_depend_on_its_speed_of_travel`] sliding with friction 0.2 at 3 and at 12 m/s (the same
/// Coulomb load either way, and none across), to 1e-9 of `m g × 0.05`. With one sweep a pass in the general solver
/// and the packed solver's biased pass, and its contacts settled to 0.1 mm/s, a face's four points solved one after
/// another leaned the pair: a sideways force of 4e-6 N packed and 4e-3 N general at 3 m/s, a quarter of that at
/// 12 m/s (#90).
#[test]
fn a_sliding_welds_load_does_not_depend_on_its_speed() {
    travel_agrees(0.2, [3.0, 12.0], (false, 1e-9));
}

/// The glider's weld read at `speeds` on a floor of friction `mu` (or the hinged plate, `tree`) agrees once settled
/// to `share` of `m g × 0.05`: its force and moment on the floor, its moment about z on the plate.
fn travel_agrees(mu: f64, speeds: [f64; 2], (tree, share): (bool, f64)) {
    let scale = 2.0 * Settings::default().g().value() * 0.05;
    let settled = if tree { 60 } else { 10 };
    for detect in [1, 4] {
        for (machine, composites) in [(false, true), (false, false), (true, true)] {
            let (mut slow, weld) = glide_on(detect, speeds[0], mu, composites, tree);
            let (mut fast, _) = glide_on(detect, speeds[1], mu, composites, tree);
            for w in [&mut slow, &mut fast] {
                w.set_machine_solver(machine);
            }
            for step in 0..settled + 60 {
                slow.step();
                fast.step();
                if step < settled {
                    continue;
                }
                let (a, b) = (slow.joint_load(weld).unwrap(), fast.joint_load(weld).unwrap());
                // On the plate, the moment about z: the review's `(h v) × F`, the travel along x across the floor's
                // vertical load; the plate rocks on the floor, and the pair, at another place on it, feels it otherwise.
                let off = if tree {
                    (a.moment.z - b.moment.z).abs()
                } else {
                    (a.force - b.force).length().max((a.moment - b.moment).length())
                };
                assert!(
                    off <= share * scale,
                    "mu {mu}, tree {tree}, every {detect} steps, machine {machine}, composites {composites}, step {step}: {a:?} at {} \
                     m/s, {b:?} at {} m/s",
                    speeds[0],
                    speeds[1]
                );
            }
        }
    }
}

/// Its weld carries the top cube's weight, `m g`, at every step from the tenth, whether contacts are found every
/// step or every fourth (the packing then kept between), and a clone taken after the first step reads the same at
/// every step to the bit. The packed riders' contact impulses were cleared only when the lone bodies were packed
/// again, so on the steps between they summed: `m g − 2 m g`, then `m g − 4 m g`, the weld read three times its
/// load, and a clone, packing anew, read otherwise. Tolerance 1e-6 relative.
#[test]
fn a_weld_reads_its_load_on_every_step_however_often_contacts_are_found() {
    let weight = 1.0 * Settings::default().g().value();
    for detect in [1, 4] {
        let (mut w, weld) = glider(detect);
        w.step();
        let mut twin = w.clone();
        for step in 1..120 {
            w.step();
            twin.step();
            let (load, again) = (w.joint_load(weld).unwrap(), twin.joint_load(weld).unwrap());
            assert_eq!(load, again, "every {detect} steps, step {step}: the clone reads {again:?}, not {load:?}");
            if step >= 10 {
                let off = load.force.length() / weight - 1.0;
                assert!(off.abs() < 1e-6, "every {detect} steps, step {step}: the weld reads {load:?}, not {weight} N");
            }
        }
    }
}

/// The round 16 review, finding 8: a force on a rider of a spinning composite acts at a point of the rider, whose lever
/// turns with it through the step. Two 1 m bars of 10 kg welded end to end at the origin, along x, spinning at 24
/// rad/s about z in no gravity; 100 N along world x through the centre of the bar at +x, 0.5 m out. Its moment is
/// `(R r) × F`, `−50 sin θ` N m as the bar turns by `θ = ω t`: over a 240 Hz step, `−(50/ω)(1 − cos ωh)` = −0.010408
/// N m s of angular momentum about z. The packed path took the lever at the step's start, along the force, and added
/// none. Composites on and off, one substep and four, each within 0.5 % of it (the spin slows 0.03 rad/s in the step),
/// and the two paths within 1e-6 of each other.
#[test]
fn a_force_on_a_spinning_rider_turns_with_it() {
    let (omega, m, h): (f64, f64, f64) = (24.0, 10.0, 1.0 / 240.0);
    let expected = -(50.0 / omega) * (1.0 - (omega * h).cos());
    let mut taken = Vec::new();
    for substeps in [1, 4] {
        for composites in [true, false] {
            let mut w = World::new(Settings { gravity: DVec3::ZERO, substeps, ..Settings::default() });
            w.set_composites(composites);
            let kg = Material { density: kn_units::KilogramsPerCubicMeter::new(1000.0), ..Material::STEEL };
            let spin = DVec3::Z * omega;
            let bar = |w: &mut World, x: f64| {
                let mut d = BodyDesc::dynamic(Shape::cuboid(DVec3::new(1.0, 0.1, 0.1)), kg, Pose::at(DVec3::X * x));
                d.velocity = spin.cross(DVec3::X * x);
                d.angular_velocity = spin;
                w.add_body(&d).unwrap()
            };
            let (a, b) = (bar(&mut w, -0.5), bar(&mut w, 0.5));
            weld(&mut w, a, b, DVec3::ZERO);
            let spin_of = |w: &World| {
                [a, b]
                    .iter()
                    .map(|&id| {
                        let (p, (v, om)) = (w.pose(id).unwrap().position, w.velocity(id).unwrap());
                        m * (1.0 + 0.01) / 12.0 * om.z + m * p.cross(v).z
                    })
                    .sum::<f64>()
            };
            let before = spin_of(&w);
            w.apply_force(b, DVec3::X * 100.0, DVec3::X * 0.5);
            w.step();
            let gained = spin_of(&w) - before;
            assert!(
                (gained / expected - 1.0).abs() < 5e-3,
                "{substeps} substeps, composites {composites}: {gained} N m s about z, expected {expected}"
            );
            taken.push(gained);
        }
    }
    for pair in taken.chunks(2) {
        assert!((pair[0] - pair[1]).abs() < 1e-6 * expected.abs(), "composites on and off: {pair:?}");
    }
}
