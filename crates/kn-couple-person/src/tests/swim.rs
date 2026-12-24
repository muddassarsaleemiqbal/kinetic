//! Swimming (`docs/decisions.md` §960): out of their depth a person treads water, swims along, and stands up in the shallows.

use kn_math::{DQuat, DVec3};
use kn_person_balance::water::{BODY_DENSITY, FRESH_WATER, Piece};
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::MetersPerSecond;

use crate::Person;
use crate::water::Water;

/// A pool `deep` m deep, its surface at 0, whose bottom comes up by 1 in 10 from x = `bank` on to 0.4 m over the water.
#[derive(Clone, Copy, Debug)]
struct Pool {
    deep: f64,
    bank: f64,
    rise: f64,
}

const RISE: f64 = 0.1;

impl Pool {
    fn bottom(self, x: f64) -> f64 {
        (self.rise * (x - self.bank)).clamp(0.0, self.deep + 0.4) - self.deep
    }

    fn build(self, world: &mut World) {
        let top = self.bank + (self.deep + 0.4) / self.rise;
        for (a, b) in [(-20.0, self.bank), (self.bank, top), (top, top + 20.0)] {
            let [p, q] = [a, b].map(|x| DVec3::new(x, self.bottom(x), 0.0));
            let along = q - p;
            let normal = DVec3::new(-along.y, along.x, 0.0).normalize();
            let shape = Shape::cuboid(DVec3::new(along.length(), 1.0, 40.0));
            let rotation = DQuat::from_rotation_arc(DVec3::Y, normal);
            let material = Material { friction: 0.7, ..Material::CONCRETE };
            let pose = Pose { position: (p + q) * 0.5 - normal * 0.5, rotation };
            world.add_body(&BodyDesc::fixed(shape, material, pose)).expect("pool");
        }
    }
}

/// A person let into `pool` at x = 0, their pelvis `under` m under the water, turned from upright by `turned`.
fn let_in(pool: Pool, under: f64, turned: DQuat) -> (World, Person) {
    let mut world = World::new(Settings::default());
    let layout = Layout::standing(Build::REFERENCE);
    let person = Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), DVec3::Y, 1).expect("spawn");
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    let upright = world.pose(pelvis).expect("pose").rotation;
    let pose = Pose { position: DVec3::NEG_Y * under, rotation: turned * upright };
    world.teleport(pelvis, pose, DVec3::ZERO, DVec3::ZERO).expect("let in");
    pool.build(&mut world);
    (world, person)
}

/// Moves on a step, asked to go along `heading` at `speed`.
fn go(world: &mut World, person: &mut Person, pool: Pool, (heading, speed): (DVec3, f64)) {
    let ground = move |x: f64, _: f64| pool.bottom(x);
    let posture = person.walking_posture(world, heading, MetersPerSecond::new(speed), &ground);
    person.hold(world, &posture);
    person.wet(world, &Water { level: 0.0, density: FRESH_WATER, current: DVec3::ZERO, jacket: 0.0 });
    world.step();
}

/// How far the mouth, the front of the head at its centre, is over the water, m.
fn mouth(world: &World, person: &Person) -> f64 {
    let laid = person.layout().segment(Segment::HeadNeck).copied().expect("head");
    let pose = world.pose(person.body(Segment::HeadNeck).expect("head")).expect("pose");
    let radius = Piece::of(&laid, pose.position, pose.rotation, BODY_DENSITY).radius;
    let up = pose.rotation * DVec3::X;
    let ahead = pose.rotation * (laid.rotation.inverse() * DVec3::X);
    let ahead = (ahead - up * ahead.dot(up)).normalize_or(DVec3::ZERO);
    (pose.position + ahead * radius).y
}

/// Left in deep water, upright or tipped 60° to 170° any way, they come up within 8 s, and tread water where they are, the mouth
/// never under for longer than a breath is held.
#[test]
fn treads_water() {
    let pool = Pool { deep: 3.0, bank: 20.0, rise: RISE };
    for (tipped, about) in [(0.0, DVec3::X), (1.0, DVec3::Z), (-1.0, DVec3::Z), (1.0, DVec3::X), (3.0, DVec3::Z)] {
        let (mut world, mut person) = let_in(pool, 0.5, DQuat::from_axis_angle(about, tipped));
        let (mut under, mut longest) = (0.0_f64, 0.0_f64);
        for n in 0..30 * 240 {
            go(&mut world, &mut person, pool, (DVec3::X, 0.0));
            if n > 8 * 240 {
                under = if mouth(&world, &person) < 0.0 { under + 1.0 / 240.0 } else { 0.0 };
                longest = longest.max(under);
            }
        }
        let off = person.centre_of_mass(&world).0.with_y(0.0).length();
        eprintln!("tipped {tipped} rad about {about}: under for {longest:.2} s at most, {off:.1} m off");
        assert!(person.is_swimming() && longest < 2.0 && off < 6.0, "{tipped} about {about}: {longest}, {off}");
    }
}

/// Asked to walk out of deep water they swim to the bank, stand up in the shallows and walk out of it.
#[test]
fn swims_to_the_bank_and_walks_out() {
    let pool = Pool { deep: 1.8, bank: 2.0, rise: RISE };
    let (mut world, mut person) = let_in(pool, 0.5, DQuat::IDENTITY);
    let (mut from, mut swum, mut stood, mut out) = (0.0, None, None, None);
    for n in 0_u32..90 * 240 {
        let t = f64::from(n) / 240.0;
        let x = person.centre_of_mass(&world).0.x;
        from = if t < 5.0 { x } else { from };
        go(&mut world, &mut person, pool, (DVec3::X, if t < 5.0 { 0.0 } else { 1.0 }));
        if swum.is_none() && x > from + 4.0 {
            swum = Some((t - 5.0, person.is_swimming()));
        }
        if stood.is_none() && t > 5.0 && !person.is_swimming() {
            stood = Some((t, -pool.bottom(x)));
        }
        if pool.bottom(x) > 0.2 {
            out = Some((t, person.is_standing() || person.is_walking()));
            break;
        }
    }
    eprintln!("4 m swum in {swum:?}, stood up at {stood:?} (s, m deep), out at {out:?}");
    assert!(swum.is_some_and(|(t, swimming)| t < 16.0 && swimming), "{swum:?}");
    assert!(stood.is_some_and(|(_, deep)| (0.6..1.3).contains(&deep)), "{stood:?}");
    assert!(out.is_some_and(|(_, up)| up), "{out:?}");
}

/// Up banks from 1 in 8 to 1 in 5 they stand up where the water comes to the chest and walk out without waiting (`docs/decisions.md` §965).
#[test]
fn walks_out_up_a_steep_bank() {
    let banks = [(0.2, 2.2), (0.18, 2.6), (0.15, 2.4), (0.125, 2.0)];
    let out = banks.map(|(rise, bank)| {
        let pool = Pool { deep: 1.6, bank, rise };
        let (mut world, mut person) = let_in(pool, 0.4, DQuat::IDENTITY);
        let by = (0_u32..45 * 240).map(|n| f64::from(n) / 240.0).find(|t| {
            go(&mut world, &mut person, pool, (DVec3::X, if *t < 2.0 { 0.0 } else { 1.0 }));
            let c = person.centre_of_mass(&world).0;
            pool.bottom(c.x) > 0.2 && c.y - pool.bottom(c.x) > 0.75
        });
        eprintln!("1 in {:.1}: out by {by:?} s", 1.0 / rise);
        by.is_some()
    });
    assert!(out.iter().filter(|o| **o).count() >= 3, "{out:?}");
}

/// Shut under a roof over the water a swimmer passes out within the minute or so that hard work leaves, and sinks; the water let out in time,
/// they come round and stand up by themselves. Left under, the heart stops, and they stay down.
#[test]
fn drowns_under_a_roof() {
    let pool = Pool { deep: 2.5, bank: 20.0, rise: RISE };
    for saved in [true, false] {
        let (mut world, mut person) = let_in(pool, 1.3, DQuat::IDENTITY);
        let roof = Shape::cuboid(DVec3::new(30.0, 0.5, 30.0));
        world.add_body(&BodyDesc::fixed(roof, Material::CONCRETE, Pose::at(DVec3::Y * 0.15))).expect("roof");
        let (mut out, mut round, mut up) = (None, None, None);
        for n in 0_u32..400 * 240 {
            let t = f64::from(n) / 240.0;
            let drained = saved && out.is_some_and(|o| t > o + 10.0);
            let ground = move |x: f64, _: f64| pool.bottom(x);
            let posture = person.walking_posture(&world, DVec3::X, MetersPerSecond::ZERO, &ground);
            person.hold(&mut world, &posture);
            let level = if drained { -5.0 } else { 0.0 };
            person.wet(&mut world, &Water { level, density: FRESH_WATER, current: DVec3::ZERO, jacket: 0.0 });
            world.step();
            if out.is_none() && person.airway().out() {
                out = Some(t);
            }
            if out.is_some() && round.is_none() && !person.is_out() {
                round = Some(t);
            }
            let high = person.centre_of_mass(&world).0.y + pool.deep;
            if round.is_some() && person.is_standing() && high > 0.85 {
                up = Some(t);
                break;
            }
            if person.airway().stopped() && !saved {
                break;
            }
        }
        let low = person.centre_of_mass(&world).0.y;
        eprintln!("saved {saved}: out at {out:?}, round at {round:?}, up at {up:?}, lying at {low:.2}");
        assert!(out.is_some_and(|t| (20.0..90.0).contains(&t)), "{out:?}");
        assert!(up.is_some() == saved && person.is_out() != saved, "{round:?}, {up:?}");
        assert!(saved || person.airway().stopped() && low < -1.9, "{low}");
    }
}

/// A person standing in still water `deep` over a level floor, let go through by `done` until it says so or `seconds` are over; the time, s.
fn wades(deep: f64, seconds: u32, mut done: impl FnMut(&mut World, &mut Person, f64) -> bool) -> Option<f64> {
    let pool = Pool { deep, bank: 50.0, rise: RISE };
    let (mut world, mut person) = let_in(pool, deep - 0.99, DQuat::IDENTITY);
    (0..seconds * 240).map(|n| f64::from(n) / 240.0).find(|t| done(&mut world, &mut person, *t))
}

/// Pushed over four ways in water to the thighs, the waist and the chest, more than half stand up again by themselves within 25 s.
#[test]
fn stands_up_in_the_shallows() {
    let mut up = 0;
    for deep in [0.7, 0.9] {
        let pool = Pool { deep, bank: 50.0, rise: RISE };
        for way in [0.0_f64, 90.0, 180.0, 270.0].map(f64::to_radians) {
            let (mut fell, mut stood) = (false, 0);
            let when = wades(deep, 27, |world, person, t| {
                if (2.0..2.15).contains(&t) {
                    let torso = person.body(Segment::Torso).expect("torso");
                    let at = world.pose(torso).expect("pose").position;
                    world.apply_force(torso, DVec3::new(way.cos(), 0.0, way.sin()) * (220.0 / 0.15), at);
                }
                go(world, person, pool, (DVec3::X, 0.0));
                let high = person.centre_of_mass(world).0.y + deep;
                fell |= high < 0.6;
                stood = if fell && high > 0.88 && !person.is_swimming() { stood + 1 } else { 0 };
                stood > 480
            });
            eprintln!("{deep} m deep, pushed {way:.2} rad: fell {fell}, stood 2 s by {when:?}");
            assert!(fell, "{deep}, {way}");
            up += usize::from(when.is_some());
        }
    }
    assert!(up >= 5, "{up} of 8");
}

/// Standing in water to the thighs and the waist they turn round on the spot, and mostly stay up: at least 5 of 6 times.
#[test]
fn turns_round_in_water() {
    let mut round = 0;
    for (deep, turn) in [0.7, 0.85].into_iter().flat_map(|d| [1.2_f64, -2.5, 3.1].map(|t| (d, t))) {
        let pool = Pool { deep, bank: 50.0, rise: RISE };
        let to = DVec3::new(turn.cos(), 0.0, -turn.sin());
        let mut up = true;
        let when = wades(deep, 20, |world, person, t| {
            go(world, person, pool, (if t < 2.0 { DVec3::X } else { to }, 0.0));
            up &= person.centre_of_mass(world).0.y + deep > 0.8;
            t > 2.0 && !person.is_turning() && person.heading().dot(to) > 0.97
        });
        eprintln!("{deep} m deep, turned {turn} rad by {when:?}, stayed up: {up}");
        round += usize::from(up && when.is_some());
    }
    assert!(round >= 5, "{round} of 6");
}
