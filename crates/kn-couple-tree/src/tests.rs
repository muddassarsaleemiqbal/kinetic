//! Trees against what runs into them, the wind and a saw, each beside its sum by hand.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, ExternalKind, MassProperties, Material, Pose, RowSide, Settings, Shape, World};
use kn_tree::{Bed, Saw, Species, Stem};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, Newtons};

use super::*;

fn ground() -> World {
    let mut w = World::new(Settings::default());
    let slab = Shape::cuboid(DVec3::new(200.0, 1.0, 200.0));
    w.add_body(&BodyDesc::fixed(slab, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).unwrap();
    w
}

fn tree(species: Species, breast: f64, height: f64) -> Tree {
    let stem = Stem::new(species, Meters::new(breast), Meters::new(height));
    let (bed, deep) = (Bed::Mineral, Meters::new(0.6));
    Tree::new(Planted { stem, bed, deep, soaked: 0.0, foot: DVec3::ZERO })
}

/// A 2.2 t vehicle's block, its front 0.8 m high and its middle at 0.5 m, coming at the tree along `x` at `speed` without friction.
fn vehicle(w: &mut World, speed: f64) -> BodyId {
    let shape = Shape::cuboid(DVec3::new(4.6, 0.6, 1.8));
    let mass = MassProperties {
        mass: Kilograms::new(2_200.0),
        inertia: [700.0, 4_400.0, 4_000.0].map(kn_units::KilogramMetersSquared::new),
        volume: shape.volume(),
    };
    let mut desc = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(-3.3, 0.5, 0.0))).with_mass(mass);
    desc.velocity = DVec3::X * speed;
    let body = w.add_body(&desc).unwrap();
    // It rolls: held up and level, free along the ground.
    for (force, moment) in [(DVec3::Y, DVec3::ZERO), (DVec3::ZERO, DVec3::X), (DVec3::ZERO, DVec3::Z)] {
        let side = [RowSide::Body { body, force, point: DVec3::new(-3.3, 0.5, 0.0), moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e7, slope: 0.0, rate: 0.0 }).unwrap();
    }
    body
}

fn step(w: &mut World, tree: &mut Tree, movers: &[Mover], wind: f64) -> Option<How> {
    let air = Air { density: KilogramsPerCubicMeter::new(1.2226), wind: &|_| DVec3::X * wind };
    assert!(tree.before(w, movers, &air));
    w.step();
    tree.after(w)
}

/// What a pickup's front folds at round a post, N: half the 450 kN that 2.2 t stopped from 56 km/h in 0.6 m come to over its whole
/// width.
const BEARS: f64 = 220e3;

/// A pickup at 36 km/h goes through a sapling 6 cm wide and hardly slows: the wood's work is some 0.2 kJ of its 110. A birch 16 cm wide takes
/// 1.26 kJ to break: what is left of the pickup's speed is `√(v² − 2 E / m)` as it does, and
/// the felled stem on its bonnet takes more after. An oak
/// 0.7 m wide, whose stem bears 4 MN there, stands, and the pickup folds round it by `m v² / 2 F`, 0.5 m.
#[test]
fn a_pickup_breaks_a_birch_and_not_an_oak() {
    let hit = |species, breast, height, speed: f64| {
        let (mut w, mut t) = (ground(), tree(species, breast, height));
        let body = vehicle(&mut w, speed);
        let front = Mover { body, front: Some((Newtons::new(BEARS), Meters::new(0.9))) };
        let mut folded = 0.0_f64;
        let (mut how, mut through) = (None, 0.0);
        for _ in 0..480 {
            folded = folded.max(t.folded(body).value());
            if how.is_none() {
                how = step(&mut w, &mut t, &[front], 0.0);
                through = w.velocity(body).unwrap().0.x;
            } else {
                let _ = step(&mut w, &mut t, &[front], 0.0);
            }
        }
        let after = w.velocity(body).unwrap().0.x;
        println!(
            "{species:?} {breast} m at {speed} m/s: {how:?}, {through:.3} m/s then, {after:.3} m/s after 2 s, folded {folded:.3} m"
        );
        (how, through, folded)
    };
    let (how, v, folded) = hit(Species::Birch, 0.06, 6.0, 10.0);
    assert!(how == Some(How::Snapped(Meters::new(0.0))) && v > 9.7 && folded == 0.0, "{v}");
    let (how, v, _) = hit(Species::Birch, 0.16, 15.0, 3.0);
    let by_hand = (9.0 - 2.0 * 1_260.0 / 2_200.0_f64).sqrt();
    assert!(how == Some(How::Snapped(Meters::new(0.0))) && v < by_hand + 0.02 && v > by_hand - 0.15, "{v} {by_hand}");
    let (how, v, _) = hit(Species::Birch, 0.16, 15.0, 0.9);
    assert!(how.is_none() && v.abs() < 0.3, "{how:?} {v}");
    let (how, v, folded) = hit(Species::Oak, 0.7, 20.0, 10.0);
    let by_hand = 2_200.0 * 100.0 / (2.0 * BEARS);
    assert!(how.is_none() && v < 0.5 && (folded / by_hand - 1.0).abs() < 0.1, "{how:?} {v} {folded} {by_hand}");
}

/// A digger's boom, a roller here so that nothing drags on the bark, leans on a birch 1.5 m up, 0.3 kN harder every second. Its
/// roots, half the way to their most, hold four fifths of it (`2 x / (1 + x²)`): there the push's moment and the tree's own
/// weight's come to that. The push is square to a stem that leans `φ`, so its force is `F / cos φ`, and its lever, for a boom
/// `R` thick whose middle goes along `h` over the ball, `h / cos φ − (r + R) tan φ`. Soon after it goes over.
#[test]
fn a_digger_pushes_a_tree_out_by_its_roots() {
    let (mut w, mut t) = (ground(), tree(Species::Birch, 0.16, 14.0));
    let (most, high) = (t.anchorage.roots.most.value(), 1.5);
    let boom = Shape::Cylinder { half_length: Meters::new(0.5), radius: Meters::new(0.2) };
    let at = DVec3::new(-0.4, high, 0.0);
    let boom =
        BodyDesc::dynamic(boom, Material::STEEL, Pose::new(at, DQuat::from_rotation_y(-core::f64::consts::FRAC_PI_2)));
    let boom = w.add_body(&boom).unwrap();
    for (force, moment) in
        [(DVec3::Y, DVec3::ZERO), (DVec3::Z, DVec3::ZERO), (DVec3::ZERO, DVec3::X), (DVec3::ZERO, DVec3::Y)]
    {
        let side = [RowSide::Body { body: boom, force, point: at, moment }];
        w.add_external_row(&side, ExternalKind::Bounded { cap: 1e6, slope: 0.0, rate: 0.0 }).unwrap();
    }
    let heft = t.planted.stem.heft();
    let weight = (heft.stem.value() + heft.crown.value()) * 9.806_65 * heft.centre.value();
    let (mut half, mut how) = (None, None);
    for n in 0..60 * 240 {
        let push = 1_000.0 + 300.0 * f64::from(n) / 240.0;
        w.apply_force(boom, DVec3::X * push, w.pose(boom).unwrap().position);
        how = step(&mut w, &mut t, &[Mover::hard(boom)], 0.0);
        let leans = -t.lean(&w)[1];
        if half.is_none() && t.anchorage.roots.turned() >= 0.5 {
            let ball = 0.5 * t.planted.stem.foot.value();
            let lever = (high - ball) / leans.cos() - (0.08 + 0.2) * leans.tan();
            half = Some(push / leans.cos() * lever + weight * (1.0 - ball / heft.centre.value()) * leans.sin());
            println!(
                "half way: a push of {push:.0} N, {leans:.3} rad over, {:.1} kN·m of {:.1}",
                half.unwrap() / 1e3,
                most / 1e3
            );
        }
        if how.is_some() || leans > 1.0 {
            break;
        }
    }
    println!("{how:?} at {:.3?}", t.lean(&w));
    assert!((half.unwrap() / (0.8 * most) - 1.0).abs() < 0.05 && t.lean(&w)[1] < -0.9, "{half:?} of {most}");
}

/// A spruce 0.3 m wide and 23 m tall stands in a gale of 30 m/s, a little crooked after, and is put away again when it drops;
/// a hurricane's 46 m/s takes it, out by its roots or broken some way up.
#[test]
fn a_gale_leaves_it_and_a_hurricane_does_not() {
    let (mut w, mut t) = (ground(), tree(Species::Spruce, 0.3, 23.0));
    assert!(step(&mut w, &mut t, &[], 0.0).is_none() && t.body().is_none());
    for n in 0..60 * 240 {
        let wind = 30.0 * (f64::from(n) / 2_400.0).min(1.0);
        assert!(step(&mut w, &mut t, &[], wind).is_none(), "step {n}");
    }
    let lean = t.lean(&w);
    for _ in 0..240 * 240 {
        let _ = step(&mut w, &mut t, &[], 0.0);
        if t.body().is_none() {
            break;
        }
    }
    println!("leant {lean:.3?} rad in it, {:.4?} after", t.anchorage.set);
    assert!(
        t.body().is_none() && t.anchorage.set[1] < 0.0 && t.anchorage.set[1] > 0.5 * lean[1],
        "{:?}",
        t.anchorage.set
    );
    let mut how = None;
    for n in 0..120 * 240 {
        let wind = 46.0 * (f64::from(n) / 2_400.0).min(1.0);
        how = how.or(step(&mut w, &mut t, &[], wind));
        if n % 2400 == 0 {
            println!("{wind:.1} lean {:.3?} turned {:.3} {how:?}", t.lean(&w), t.anchorage.roots.turned());
        }
    }
    println!("{how:?}");
    assert!(how.is_some());
    let log = t.down().unwrap().log;
    assert!(w.pose(log).unwrap().position.y < 1.0, "{:?}", w.pose(log));
}

/// The same pine sent across three wires 8 m up, of one tension and 10 kN strong, hung 30 m to each side: their most, `4 H d / L`, is far short of
/// what brings it down, so each parts as it is pushed down to where it is as tight as that, one tree's fall apart at most.
#[test]
fn a_tree_across_a_line_takes_it_down() {
    let (mut w, mut t) = (ground(), tree(Species::Pine, 0.3, 20.0));
    // A stiff wire: 5 MN of it by its area and modulus, strung at 3 kN.
    let pull = |more: Meters| Newtons::new((3_000.0 + 5.0e6 * more.value() / 60.0).max(0.0));
    let hangs = Hangs { sag: Meters::new(0.9), pull: &pull };
    let wire = |z: f64| Wire::new([DVec3::new(-30.0, 8.0, z), DVec3::new(30.0, 8.0, z)], Newtons::new(10_000.0));
    let mut wires = [13.0, 13.8, 14.6].map(wire);
    assert!(t.fell(&mut w, Meters::new(0.5), DVec3::Z));
    let mut parted = Vec::new();
    for n in 0..8 * 240 {
        let _ = step(&mut w, &mut t, &[], 0.0);
        for (k, wire) in wires.iter_mut().enumerate() {
            assert!(wire.before(&mut w, &t, &hangs));
            let bent = wire.bent;
            if wire.after(&mut w) {
                parted.push((k, f64::from(n) / 240.0, bent.unwrap().1));
            }
        }
    }
    println!("{parted:.3?}, {:?}", wires.map(|w| w.tension));
    // By hand: 7 kN more stretches it 84 mm, `√(30² + d²)` 42 mm over its 30.014 m, so `d` is 1.81 m.
    let deep = (30.0_f64 + 0.9 * 0.9 / 60.0 + 0.042).powi(2) - 900.0;
    assert!(
        parted.len() == 3 && parted.iter().all(|p| (p.2 / deep.sqrt() - 1.0).abs() < 0.05),
        "{parted:?} {}",
        deep.sqrt()
    );
}

/// Sawn half a metre up and wedged, a pine goes over its hinge towards its notch, comes off it as that closes and lies along the
/// way it was sent, its stump standing. A rod its height, falling from upright, takes as long as a tree does: 3 to 6 s.
#[test]
fn a_sawn_tree_falls_where_it_is_sent() {
    let (mut w, mut t) = (ground(), tree(Species::Pine, 0.3, 20.0));
    let way = DVec3::new(0.6, 0.0, 0.8);
    assert!(t.fell(&mut w, Meters::new(0.5), way));
    let down = *t.down().unwrap();
    let mut took = None;
    for n in 0..15 * 240 {
        let _ = step(&mut w, &mut t, &[], 0.0);
        if took.is_none() && w.pose(down.log).unwrap().position.y < 0.8 {
            took = Some(f64::from(n) / 240.0);
        }
    }
    let at = w.pose(down.log).unwrap().position;
    let off = at.dot(DVec3::new(-0.8, 0.0, 0.6));
    println!("down after {took:?} s, its middle at {at:.2?}, {off:.3} m off its line");
    assert!(took.is_some_and(|t| (2.0..12.0).contains(&t)) && off.abs() < 0.5 && at.dot(way) > 5.0, "{at:?}");
    assert!(w.pose(down.stump.unwrap()).is_some() && t.hinge.is_none());
}

/// A spruce 0.3 m thick that leans `lean` degrees towards `+z`, sawn 0.4 m up with a notch `notch` of its thickness deep until it goes; how, and where its butt went highest and furthest back.
fn felled(lean: f64, notch: f64) -> (How, [f64; 2], World, Tree) {
    let (mut w, mut t) = (ground(), tree(Species::Spruce, 0.3, 18.0));
    t.anchorage.set = [lean.to_radians(), 0.0];
    let up = Meters::new(0.4);
    let notch = t.planted.stem.width(up) * notch;
    let mut feller = Feller::new(&t, up, DVec3::Z, [notch, Meters::new(0.0)]).unwrap();
    let (mut how, mut butt) = (None, [0.0_f64; 2]);
    for _ in 0..25 * 240 {
        how = feller.before(&mut w, &mut t, Work::Saws(&Saw::FORESTER)).or(how);
        let _ = step(&mut w, &mut t, &[], 0.0);
        if let Some(down) = t.down()
            && let Some(pose) = w.pose(down.log)
        {
            let at = pose.transform_point(down.axes.transform_point(DVec3::Y * up.value()));
            butt = [butt[0].max(at.y), butt[1].min(at.z)];
        }
    }
    (how.unwrap(), butt, w, t)
}

/// Leaning 6° with a proper notch it goes over its hinge, its butt no higher than a man's knee. With none it splits, and its butt comes up at whoever sawed, higher than a man is tall.
#[test]
fn a_leaning_tree_with_no_notch_kicks_back() {
    let (how, sent, w, t) = felled(6.0, 0.25);
    let lies = w.pose(t.down().unwrap().log).unwrap().position;
    println!("{how:?}: butt up to {:.2} m, back to {:.2} m, lies at {lies:.2?}", sent[0], sent[1]);
    assert!(matches!(how, How::Sawn(_)) && sent[0] < 1.0 && lies.z > 4.0 && lies.y < 1.0);
    let (how, kicked, w, t) = felled(6.0, 0.0);
    let lies = w.pose(t.down().unwrap().log).unwrap().position;
    println!("{how:?}: butt up to {:.2} m, back to {:.2} m, lies at {lies:.2?}", kicked[0], kicked[1]);
    let How::Split(_, far) = how else { panic!("{how:?}") };
    assert!(far.value() > 1.0 && kicked[0] > 1.8 && kicked[1] < -1.0 && lies.y < 2.0);
}
