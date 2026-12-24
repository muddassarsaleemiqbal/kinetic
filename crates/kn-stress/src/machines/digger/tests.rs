use kn_math::DVec3;
use kn_physics::Material;

use super::build::{FOOT, HOUSE_AT};
use super::geometry::{self as arm, BOOM_RANGE, STICK_RANGE};
use super::{Hands, Scene};

/// The pins' own geometry: an arm at any angles in its range is found again from where it puts the bucket's pin, and a
/// ram's lever is its joint's moment arm, the pin line's distance from the joint.
#[test]
fn the_arm_reaches_back_to_its_angles() {
    let [b0, b1] = BOOM_RANGE;
    let [s0, s1] = STICK_RANGE;
    for (u, v) in [(0.1, 0.2), (0.5, 0.5), (0.9, 0.8), (0.3, 0.95)] {
        let at = [b0 + u * (b1 - b0), s0 + v * (s1 - s0)];
        let got = arm::reach(arm::pin(at));
        assert!((got[0] - at[0]).abs() < 1e-9 && (got[1] - at[1]).abs() < 1e-9, "{at:?} came back {got:?}");
        let [foot, head] = arm::BOOM_RAM;
        let h = arm::turned(head, at[0]);
        let moment = (foot[0] * h[1] - foot[1] * h[0]).abs() / arm::apart(foot, h);
        assert!((arm::lever(arm::boom_ram, at[0]) - moment).abs() < 1e-6);
    }
}

/// The weight and its moment about the boom's foot of what the boom carries, N and N m: the parts by their masses, the
/// rams and the linkage by their steel, and `load`, kg of soil on the bucket's floor.
fn carried(scene: &Scene, load: f64) -> f64 {
    let (world, frame) = (&scene.site.world, &scene.cabs.frames()[0]);
    let b = frame.bodies;
    let house = world.pose(b.house).unwrap();
    let foot = house.transform_point(FOOT - HOUSE_AT);
    let ahead = house.rotation * DVec3::X;
    let mut moment = 0.0;
    for &id in &frame.carried {
        let mass = match id {
            i if i == b.boom => 1750.0,
            i if i == b.stick => 950.0,
            i if i == b.bucket => 800.0 + load,
            _ => world.shape(id).unwrap().volume().value() * Material::STEEL.density.value(),
        };
        moment += mass * 9.81 * (world.pose(id).unwrap().position - foot).dot(ahead);
    }
    moment
}

/// Its levers let go, the digger's boom rams hold its arm out by statics: their force is the arm's weight's moment about
/// the boom's foot over the rams' own lever (to 4 %, the rams' own halves and the pin's friction left out), and the arm does not sink.
#[test]
fn let_go_the_boom_rams_hold_the_arm_by_statics() {
    let mut scene = Scene::new(1).unwrap();
    scene.cabs.take(0, Some(Hands::default()));
    let (mut rams, mut statics, mut angles) = (0.0, 0.0, Vec::new());
    for step in 0..960 {
        let _ = scene.site.step();
        if step >= 720 {
            let r = scene.cabs.readings().remove(0);
            rams += (r.rams[0] + r.rams[1]) / 240.0;
            statics += carried(&scene, 0.0) / arm::lever(arm::boom_ram, r.angles[1]) / 240.0;
            angles.push(r.angles[1]);
        }
    }
    assert!(((rams - statics) / statics).abs() < 0.04, "the rams push {rams} N, statics {statics}");
    let sunk = angles[0] - angles[angles.len() - 1];
    assert!(sunk.abs() < 1e-3, "sank {sunk} rad in a second");
}

/// The digger driven off along its trench by hand and given back to its operator: it comes back to its place on its
/// tracks, digs its first bucketful, carries it and tips it on the spoil line, by its engine and its oil alone. The soil
/// is all accounted for, the machine stands on its tracks, its engine never lugs under three quarters of its rated speed
/// (the ground decides by how much: 1,560 to 1,630 rpm for a hair of change in its air), and the pump asks it for no more than
/// its limiter lets it.
#[test]
fn a_digger_digs_a_bucketful_by_its_own_oil() {
    let mut scene = Scene::new(1).unwrap();
    let (mut most, mut left, mut off) = (0.0_f64, f64::INFINITY, 0.0_f64);
    let place = scene.site.world.pose(scene.cabs.frames()[0].bodies.chassis).unwrap().position.x;
    for step in 0..8000 {
        match step {
            240 => scene.cabs.take(0, Some(Hands { tracks: [1.0, 0.0], ..Hands::default() })),
            960 => scene.cabs.take(0, None),
            _ => {}
        }
        let _ = scene.site.step();
        let r = scene.cabs.readings().remove(0);
        off = off.max(r.at.x - place);
        assert!(r.unsolved == 0 && r.rpm > 1500.0 && r.torque < 1.01 * 420.0, "{step}: {r:?}");
        assert!(r.tilt < 0.05, "{step}: {r:?}");
        left = scene.site.carried();
        most = most.max(left);
        if most > 0.0 && left == 0.0 {
            break;
        }
    }
    assert!(scene.site.balanced(), "the soil's ledger");
    assert!(off > 1.5, "went {off} m");
    assert!(most > 600.0 && left == 0.0, "dug {most} kg, {left} kg left");
}

/// A digger saved as it is let down goes on bit for bit from its save, read back into one never stepped: its engine, its
/// oil, its operator and its tracks.
#[test]
fn a_digger_goes_on_bit_for_bit_from_a_save() {
    let site = || Scene::new(1).unwrap().site;
    let r = crate::save::go_on(site(), site(), 20, 20).unwrap();
    assert_eq!(r.after[0], r.after[1], "{r:?}");
}

/// Its centre joint worked two seasons with sand on it: the top seal is gone in the first, so the left track's line ahead
/// weeps on the ground, and the one under it in the second, so that line leaks into its line back. Driven straight ahead
/// the left sprocket falls 4 % behind and the machine pulls left; sound, it goes straight. The oil that gets by is what the narrow gap
/// lets through at the line's pressure, and by the pump's torque both tracks have to share what is left.
#[test]
fn a_worn_centre_joint_starves_one_track() {
    let drive = |seasons: u32| {
        let mut scene = Scene::new(1).unwrap();
        for _ in 0..seasons {
            scene.cabs.season(0);
            let _ = scene.site.step();
        }
        let before = hold(&mut scene, [0.0; 4], [1.0, 0.0], 240).hubs;
        let last = hold(&mut scene, [0.0; 4], [1.0, 0.0], 240);
        let [left, right] = [0, 1].map(|k| (last.hubs[k] - before[k]).abs());
        let chassis = scene.site.world.pose(scene.cabs.frames()[0].bodies.chassis).unwrap();
        println!("{seasons}: left {left}, right {right}, {:?}", last.passes);
        ([left, right], last, -(chassis.rotation * DVec3::X).z)
    };
    let ([left, right], sound, yaw) = drive(0);
    assert!((right / left - 1.0).abs() < 0.01 && yaw.abs() < 0.01, "{left} and {right} rad, {yaw}");
    assert!(sound.passes.iter().all(|q| *q == 0.0), "{:?}", sound.passes);
    let ([left, right], worn, yaw) = drive(2);
    assert!(left < 0.97 * right && yaw > 0.01, "{left} and {right} rad, {yaw}");
    let [top, second, rest @ ..] = worn.passes.as_slice() else { panic!("{worn:?}") };
    assert!(*top < -10.0 && *second > 10.0 && rest.iter().all(|q| *q == 0.0), "{:?}", worn.passes);
}

/// The levers held as `arm` and `tracks` for so many steps, and the readings after them.
fn hold(scene: &mut Scene, arm: [f64; 4], tracks: [f64; 2], steps: u32) -> super::Reading {
    scene.cabs.take(0, Some(Hands { arm, tracks, ..Hands::default() }));
    for _ in 0..steps {
        let _ = scene.site.step();
    }
    let r = scene.cabs.readings().remove(0);
    assert!(r.unsolved == 0 && r.rpm > 1200.0, "{r:?}");
    r
}

/// A person works it by its levers alone, on fresh ground beside the trench: with the teeth down the boom presses the
/// bucket into the ground and, once its floor bears, lifts the near track off it by its own weight; the stick and the
/// bucket drag it full; opened high up, it lets the soil go. They leave it askew off its line with a coat of soil in the
/// bucket, and its operator brings it back to its line, square to the trench, and digs the pass they were on. The soil is
/// all accounted for.
#[test]
fn a_person_digs_with_it_and_its_operator_takes_over_again() {
    let mut scene = Scene::new(1).unwrap();
    let (none, stay) = ([0.0; 4], [0.0; 2]);
    hold(&mut scene, none, stay, 360);
    hold(&mut scene, [1.0, 0.0, 0.0, 0.0], stay, 360);
    hold(&mut scene, none, stay, 240);
    hold(&mut scene, [0.0, 0.0, 0.0, 1.0], stay, 144);
    let r = hold(&mut scene, [0.0, -1.0, 0.0, 0.0], stay, 240);
    assert!(r.floor > 30e3 && r.teeth.y < -0.3, "the ground bears {} N, teeth at {}", r.floor, r.teeth.y);
    let r = hold(&mut scene, [0.0, 0.0, -1.0, -0.3], stay, 240);
    assert!(r.tilt > 0.05, "leans {} rad", r.tilt);
    hold(&mut scene, [0.0, 0.2, -1.0, -1.0], stay, 480);
    hold(&mut scene, [0.0, 1.0, 0.0, -0.3], stay, 360);
    let dug = scene.site.carried();
    assert!(dug > 300.0, "dug {dug} kg");
    hold(&mut scene, [1.0, 0.0, 0.0, 0.0], stay, 240);
    hold(&mut scene, [0.0, 0.0, 0.0, 1.0], stay, 840);
    let left = scene.site.carried();
    assert!(left < 0.25 * dug, "{left} kg of {dug} left in it");
    hold(&mut scene, none, [0.3, 1.0], 600);
    let r = hold(&mut scene, none, [1.0, 0.0], 600);
    assert!(r.at.z < -0.32, "driven to {}", r.at);
    scene.cabs.take(0, None);
    let digs = (0..12_000).any(|_| {
        let _ = scene.site.step();
        scene.site.carried() > left + 300.0
    });
    let pose = scene.site.world.pose(scene.cabs.frames()[0].bodies.chassis).unwrap();
    assert!(digs && pose.position.z.abs() < 0.15 && (pose.rotation * DVec3::X).z.abs() < 0.06, "{digs}, at {pose:?}");
    assert!(scene.site.balanced(), "the soil's ledger");
}

/// Left out over a frosty weekend and slewed at once: its pump churns at oil 70 times as thick, so its engine has that on top of all the limiter lets the
/// pump ask and lugs as it never does warm, and its oil warms by what that churning loses.
#[test]
fn a_cold_digger_lugs_its_engine_until_it_has_worked_itself_warm() {
    let slews = |site: Option<super::Left>| {
        let mut scene = Scene::new(1).unwrap();
        if let Some(site) = site {
            scene.cabs.leave(0, site);
        }
        let mut hold = |arm, steps| {
            scene.cabs.take(0, Some(Hands { arm, ..Hands::default() }));
            for _ in 0..steps {
                let _ = scene.site.step();
            }
            let r = scene.cabs.readings().remove(0);
            println!(
                "{site:?} {arm:?}: {:.2?} rad, {:.0} rpm, {:.0} bar, {:.0} L/min, {:.0} N m, {:.1?}, {} unsolved",
                r.angles, r.rpm, r.bar, r.flow, r.torque, r.oil, r.unsolved
            );
            r
        };
        [hold([0.0; 4], 360), hold([1.0, 0.0, 0.0, 0.0], 480)]
    };
    let [[still, turns], [churns, lugs]] = [None, Some(super::Left::Frost)].map(slews);
    assert!(still.torque < 20.0 && churns.torque > 200.0);
    assert!(turns.rpm > 1_950.0 && lugs.rpm < turns.rpm - 200.0 && lugs.unsolved == 0);
    assert!(lugs.oil.0 > churns.oil.0 + 0.1);
    // Taken from its work, its oil is as cold as one that stood: its pump's losses stop with its engine.
    let mut scene = Scene::new(1).unwrap();
    hold(&mut scene, [1.0, 0.0, 0.0, 0.0], [0.0; 2], 60);
    scene.cabs.leave(0, super::Left::Frost);
    let left = hold(&mut scene, [0.0; 4], [0.0; 2], 1);
    assert!((-17.0..-13.0).contains(&left.oil.0), "{:?}", left.oil);
}

/// Its slewing ring, which the fitter measures: digging on its own, the house's own slewing wears the raceways and the
/// teeth, so a dial gauge at the rim reads a little more than the 0.25 mm a new ring stands at. Worked out, it reads
/// past the 1.2 mm its maker condemns it at, its teeth have worn a lash of a quarter of a degree, and on past that its bolts
/// begin to break. At its slewing speeds the lash costs the house only a hundredth of a second at each reversal, so
/// what shows is the gauge, not the feel.
#[test]
fn its_slewing_ring_wears_as_it_digs_and_is_condemned_by_the_gauge() {
    let Some(mut scene) = Scene::new(1) else { panic!("no digger") };
    scene.cabs.take(0, None);
    for _ in 0..1_200 {
        let _ = scene.site.step();
    }
    let new = scene.cabs.readings().remove(0).ring;
    assert!(new.0 > 0.25 && new.0 < 0.26 && !new.3, "after a pass the gauge reads {:.4} mm", new.0);
    scene.cabs.wear_ring(0, 12_000.0);
    let _ = hold(&mut scene, [0.0; 4], [0.0; 2], 2);
    let worn = scene.cabs.readings().remove(0).ring;
    assert!(worn.3 && worn.0 > 1.2, "worked out, the gauge reads only {:.2} mm", worn.0);
    assert!(worn.1 > 0.2 && worn.2 == 0, "its lash is {:.2} degrees with {} bolts gone", worn.1, worn.2);
    scene.cabs.wear_ring(0, 20_000.0);
    let _ = hold(&mut scene, [0.0; 4], [0.0; 2], 2);
    let gone = scene.cabs.readings().remove(0).ring;
    assert!(gone.2 > 0, "worked on past that, no bolt has broken yet");
}

/// A season with no grease wears its pins by Archard's law, `15 k · p · ½ D θ`: 2.2 mm at the bucket's, and they stand loose; greased every day
/// they stay under twice the clearance they had new, and tight. Its bucket lifted and let down by hand then wags by its pin's whole play and
/// more, where a tight one gives by its oil alone; and the arm hangs on its worn pins without a fault.
#[test]
fn a_season_without_grease_leaves_its_bucket_wagging() {
    let wag = |seasons: u32| {
        let mut scene = Scene::new(1).unwrap();
        for _ in 0..seasons {
            scene.cabs.season(0);
            let _ = scene.site.step();
        }
        let bucket = scene.cabs.frames()[0].bodies.bucket;
        let mut at = [0.0; 2];
        for (push, at) in [40e3, 0.0].into_iter().zip(&mut at) {
            for _ in 0..480 {
                let p = scene.site.world.pose(bucket).unwrap().position;
                scene.site.world.apply_force(bucket, DVec3::Y * push, p);
                let _ = hold(&mut scene, [0.0; 4], [0.0; 2], 1);
            }
            *at = scene.site.world.pose(bucket).unwrap().position.y;
        }
        let r = scene.cabs.readings().remove(0);
        println!("{seasons}: wags {} m, {:?}, {} faults", at[0] - at[1], r.plays, scene.site.world.faults());
        (at[0] - at[1], r.plays, scene.site.world.faults())
    };
    let (tight, plays, _) = wag(0);
    assert!(plays.iter().all(|p| *p == 0.0), "{plays:?}");
    let (loose, plays, faults) = wag(1);
    let hand = 15.0 * 3e-16 * 80e3 / (0.08 * 0.1) * 0.04 * 2.0 * 2.0 * 300e3 + 1.5e-4;
    assert!((plays[1] / hand - 1.0).abs() < 0.01, "{plays:?} against {hand}");
    assert!(loose - tight > 2.0 * plays[1] && faults == 0, "{loose} against {tight}, {plays:?}");
    let mut pins = super::pins::new(Scene::new(1).unwrap().cabs.frames()[0].wears);
    super::pins::season(&mut pins, true);
    assert!(pins.iter().all(|p| p.bush.clearance_now().value() < 3e-4));
}

/// Two and more of its four pins 2 mm loose and rubbing, its bucket pushed up by 40 kN for a second: every pin stays within its play to 1 mm, and nothing is thrown. Two loose pins that hold one light part
/// were each taken aside by the other's push, and with one step refused and only half taken back its bucket was thrown 300 m.
#[test]
fn loose_pins_hold_a_bucket_that_is_pushed() {
    for mask in [12_u32, 14, 15] {
        let mut scene = Scene::new(1).unwrap();
        let f = scene.cabs.frames()[0].clone();
        let _ = hold(&mut scene, [0.0; 4], [0.0; 2], 60);
        for (_, j) in f.wears.into_iter().enumerate().filter(|(k, _)| mask >> k & 1 == 1) {
            let world = &mut scene.site.world;
            assert!(world.set_joint_clearance(j, kn_units::Meters::new(2e-3)));
            let rubs = kn_physics::PlainBearing { radius: kn_units::Meters::new(0.04), friction: 0.1 };
            world.set_joint_bearing(j, Some(rubs));
        }
        let (mut widest, mut fastest) = (0.0_f64, 0.0_f64);
        for _ in 0..240 {
            let at = scene.site.world.pose(f.bodies.bucket).unwrap().position;
            scene.site.world.apply_force(f.bodies.bucket, DVec3::Y * 40e3, at);
            let _ = hold(&mut scene, [0.0; 4], [0.0; 2], 1);
            let world = &scene.site.world;
            widest = widest.max(world.worst_loop_gap().map_or(0.0, |(_, gap)| gap.value()));
            fastest = fastest.max(world.velocity(f.bodies.bucket).unwrap().0.length());
        }
        println!("pins {mask:04b}: open by {:.3} mm at most, the bucket at {fastest:.2} m/s", 1e3 * widest);
        assert!(widest < 1e-3 && fastest < 5.0, "pins {mask:04b}: {widest} m, {fastest} m/s");
    }
}
