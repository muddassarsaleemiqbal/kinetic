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
    let (world, frame) = (&scene.site.world, &scene.frames()[0]);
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
/// the boom's foot over the rams' own lever (to 3 %, the rams' own halves left out), and the arm does not sink.
#[test]
fn let_go_the_boom_rams_hold_the_arm_by_statics() {
    let mut scene = Scene::new(1).unwrap();
    scene.take(0, Some(Hands::default()));
    let (mut rams, mut statics, mut angles) = (0.0, 0.0, Vec::new());
    for step in 0..960 {
        let _ = scene.site.step();
        if step >= 720 {
            let r = scene.readings().remove(0);
            rams += (r.rams[0] + r.rams[1]) / 240.0;
            statics += carried(&scene, 0.0) / arm::lever(arm::boom_ram, r.angles[1]) / 240.0;
            angles.push(r.angles[1]);
        }
    }
    assert!(((rams - statics) / statics).abs() < 0.03, "the rams push {rams} N, statics {statics}");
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
    let place = scene.site.world.pose(scene.frames()[0].bodies.chassis).unwrap().position.x;
    for step in 0..8000 {
        match step {
            240 => scene.take(0, Some(Hands { arm: [0.0; 4], tracks: [1.0, 0.0] })),
            960 => scene.take(0, None),
            _ => {}
        }
        let _ = scene.site.step();
        let r = scene.readings().remove(0);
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
