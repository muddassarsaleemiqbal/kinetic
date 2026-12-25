//! Sensors against hand figures.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Settings, Shape, World};

use crate::satellite::Report;
use crate::{Beam, Channel, Class, Finder, Fix, Grade, Inertial, Laser, Mount, Pickup, Receiver, sky};

const G: f64 = 9.806_65;

/// A steel box in no gravity, moving and turning as told.
fn turning(spin: DVec3, velocity: DVec3) -> (World, BodyId) {
    let mut w = World::new(Settings { gravity: DVec3::ZERO, ..Settings::default() });
    let desc = BodyDesc::dynamic(Shape::cuboid(DVec3::ONE), Material::STEEL, Pose::IDENTITY);
    let body = w.add_body(&BodyDesc { velocity, angular_velocity: spin, ..desc }).unwrap();
    (w, body)
}

/// With no error at all: 0.4 m off the middle of a body turning at 3 rad/s it feels `ω² r` inward, at rest on the ground
/// 1 `g` up, and falling nothing; its gyroscope 3 rad/s wherever it is.
#[test]
fn an_accelerometer_feels_its_own_place() {
    let clean = Grade { range: 1e3, ..Grade::default() };
    let (mut w, body) = turning(DVec3::Y * 3.0, DVec3::ZERO);
    let mut unit = Inertial::new(Mount::at(body, DVec3::X * 0.4), 0.01, (clean, clean), 7);
    for _ in 0..240 {
        w.step();
        unit.step(&w);
    }
    let read = unit.reading();
    assert!((read.force.x / (-9.0 * 0.4) - 1.0).abs() < 1e-2 && read.force.y.abs() < 1e-9, "{read:?}");
    assert!((read.turn - DVec3::Y * 3.0).length() < 1e-9);
    let mut w = World::new(Settings::default());
    let slab = Shape::cuboid(DVec3::new(4.0, 1.0, 4.0));
    w.add_body(&BodyDesc::fixed(slab, Material::STEEL, Pose::at(DVec3::Y * -0.5))).unwrap();
    let cube = Shape::cuboid(DVec3::splat(0.2));
    let mut at = |y: f64| w.add_body(&BodyDesc::dynamic(cube, Material::STEEL, Pose::at(DVec3::Y * y))).unwrap();
    let (rests, falls) = (at(0.1), at(40.0));
    let mut units = [rests, falls].map(|b| Inertial::new(Mount::at(b, DVec3::ZERO), 0.01, (clean, clean), 7));
    for _ in 0..120 {
        w.step();
        for unit in &mut units {
            unit.step(&w);
        }
    }
    let [rests, falls] = units.map(|u| u.reading().force);
    assert!((rests - DVec3::Y * G).length() < 1e-3 && falls.length() < 1e-6, "{rests} {falls}");
}

/// A gyroscope of 0.005 °/s/√Hz read for 200 s and summed is off by `D √(T / 2)` = 0.05° and its bias's share, over 400
/// units; an accelerometer clips at its range and moves by whole steps.
#[test]
fn a_channel_is_as_wrong_as_its_datasheet_says() {
    let grade = Grade { density: 0.005, range: 2000.0, ..Grade::default() };
    let drift = |seed: u64| {
        let mut c = Channel::new(grade, seed, 0);
        (0..20_000).map(|_| c.read(0.0, 0.01) * 0.01).sum::<f64>()
    };
    let spread = ((0..400).map(|s| drift(s).powi(2)).sum::<f64>() / 400.0).sqrt();
    assert!((spread / 0.05 - 1.0).abs() < 0.1, "{spread}");
    // A tenth of a unit off at switch-on, the same from then on; a different unit differs.
    let grade = Grade { bias: 0.1, range: 2.0, step: 0.25, ..Grade::default() };
    let mut c = Channel::new(grade, 3, 0);
    assert!((c.read(50.0, 0.01) - 2.0).abs() < 1e-12);
    assert!(((c.read(1.0, 0.01) / 0.25).fract()).abs() < 1e-12);
    assert!((c.bias() - Channel::new(grade, 4, 0).bias()).abs() > 1e-6);
    // A 10 Hz channel shows 63 % of a jump after one time constant, 15.9 ms.
    let mut c = Channel::new(Grade { bandwidth: 10.0, range: 1e3, ..Grade::default() }, 0, 0);
    c.read(0.0, 1e-3);
    let after = (0..16).map(|_| c.read(1.0, 1e-3)).last().unwrap();
    assert!((after - 0.634).abs() < 0.01, "{after}");
}

/// A coil by a 48-tooth ring reads a rolling wheel to a tooth's width, is blind under 25 teeth a second, 3.3 rad/s, and
/// reads nothing on a locked wheel within a few hundredths of a second; a broken tooth halves one reading a turn.
#[test]
fn a_pickup_counts_teeth_and_is_blind_at_a_crawl() {
    let dt = 1.0 / 240.0;
    let mut p = Pickup::coil(48);
    let run = |p: &mut Pickup, rate: f64, n: usize| (0..n).map(|_| p.step(rate, dt)).last().unwrap();
    assert!((run(&mut p, 50.0, 240) - 50.0).abs() < 1e-6);
    assert!((run(&mut p, 4.0, 240) - 4.0).abs() < 0.8 && p.speed() > 3.2);
    assert!(run(&mut p, 3.0, 240) == 0.0);
    run(&mut p, 50.0, 240);
    assert!(run(&mut p, 0.0, 12) == 0.0);
    let mut broken = Pickup::coil(48);
    broken.broken = true;
    let reads: Vec<f64> = (0..960).map(|_| broken.step(10.0, dt)).skip(100).collect();
    let low = reads.iter().copied().fold(f64::INFINITY, f64::min);
    assert!((low - 5.0).abs() < 0.3 && reads.iter().any(|r| (r - 10.0).abs() < 1e-6), "{low}");
}

/// Rings of any count of teeth read a rolling wheel to the last digits, turn after turn. Taken from the wheel's angle, the
/// tooth after the eleventh of sixteen was the eleventh again, for ever, and so with two rings in three past fifteen teeth.
#[test]
fn a_ring_of_any_teeth_is_counted_round() {
    for teeth in 1..=200 {
        let mut p = Pickup::active(teeth);
        (0..240).for_each(|_| _ = p.step(20.0, 1.0 / 240.0));
        for _ in 0..240 {
            let read = p.step(20.0, 1.0 / 240.0);
            assert!((read - 20.0).abs() < 1e-6, "{read} by {teeth} teeth");
        }
    }
}

/// Under an open sky a plain receiver is a metre or two off and its fixes a second apart agree within a few decimetres; a
/// base station's corrections bring it to centimetres after 20 s; a roof over it takes the fix away, and it settles again.
#[test]
fn a_receiver_is_as_good_as_its_class_and_lost_under_a_roof() {
    let (mut w, body) = turning(DVec3::ZERO, DVec3::X * 2.0);
    let run = |w: &mut World, r: &mut Receiver, seconds: u32, open: (f64, bool)| {
        let mut out: Vec<(Report, f64)> = Vec::new();
        for _ in 0..seconds * 240 {
            w.step();
            if r.step(w, || open) {
                // It is of a tenth of a second ago.
                let was = w.pose(body).unwrap().position + DVec3::Y - DVec3::X * 0.2;
                out.push((r.report(), (r.report().place - was).length()));
            }
        }
        out
    };
    let mount = Mount::at(body, DVec3::Y);
    let of = |fixes: &[(Report, f64)]| {
        let (n, sum) = fixes.iter().fold((0.0, 0.0), |(n, s), f| (n + 1.0, s + f.1 * f.1));
        f64::sqrt(sum / n)
    };
    let (mut sum, mut hops) = (0.0, 0.0);
    for seed in 0..40 {
        let mut plain = Receiver::new(mount, Class::Alone, 1.0, seed);
        let fixes = run(&mut w, &mut plain, 5, (1.0, true));
        assert!(fixes.iter().all(|f| f.0.fix == Fix::Code));
        sum += of(&fixes).powi(2) / 40.0;
        let hop = fixes[1].0.place - fixes[0].0.place - DVec3::X * 2.0;
        hops += hop.length_squared() / 40.0;
    }
    // Two level axes of 1 m and one of 2: 2.45 m in all; between fixes the white part's `√2 · 0.436` of it.
    let (off, hop) = (f64::sqrt(sum), f64::sqrt(hops));
    assert!((off / 2.45 - 1.0).abs() < 0.2, "{off}");
    assert!((hop / 1.51 - 1.0).abs() < 0.2, "{hop}");
    let mut based = Receiver::new(mount, Class::Base, 5.0, 9);
    let first = run(&mut w, &mut based, 15, (1.0, true));
    assert!(first.last().unwrap().0.fix == Fix::Float);
    run(&mut w, &mut based, 10, (1.0, true));
    let fixed = run(&mut w, &mut based, 60, (1.0, true));
    assert!(fixed.iter().all(|f| f.0.fix == Fix::Carrier) && of(&fixed) < 0.05, "{}", of(&fixed));
    // A slab over it, 3 m up and wide.
    let at = w.pose(body).unwrap().position + DVec3::Y * 4.0;
    assert!((sky(&w, body, DVec3::Y) - 1.0).abs() < 1e-12);
    w.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(60.0, 0.2, 60.0)), Material::CONCRETE, Pose::at(at))).unwrap();
    let under = sky(&w, body, DVec3::Y);
    assert!(under < 0.01, "{under}");
    let lost = run(&mut w, &mut based, 1, (under, true));
    assert!(lost.last().unwrap().0.fix == Fix::None);
    assert!(run(&mut w, &mut based, 10, (1.0, true)).last().unwrap().0.fix == Fix::Float);
}

/// A laser at the origin's 1.5 m, set up, and a receiver on a mast 60 m ahead whose middle is `up` high.
fn levelled(up: f64) -> (World, Laser, Finder, BodyId) {
    let mut w = World::new(Settings::default());
    let mut post = |x: f64, y: f64| {
        let size = Shape::cuboid(DVec3::new(0.1, 0.1, 0.1));
        w.add_body(&BodyDesc::fixed(size, Material::STEEL, Pose::at(DVec3::new(x, y, 0.0)))).unwrap()
    };
    let (head, mast) = (post(0.0, 1.5), post(60.0, up));
    let mut laser = Laser::new(Mount::at(head, DVec3::ZERO), 11);
    for _ in 0..12 * 240 {
        laser.step(&w, w.settings().step);
    }
    (w, laser, Finder::new(Mount::at(mast, DVec3::ZERO)), mast)
}

/// Swept level, a receiver 60 m off reads its height against the head's within 10 arc-seconds, 3 mm; at a slope of 1 % the plane is 0.6 m higher there, off its strip. A head knocked 1 cm down shuts its beam;
/// unwatched, it levels itself again and the receiver reads 1 cm less.
#[test]
fn a_lasers_plane_is_level_until_it_is_knocked() {
    let (w, mut laser, mut finder, _) = levelled(1.45);
    let mut read = |laser: &mut Laser, seconds: u32| {
        for _ in 0..seconds * 240 {
            laser.step(&w, w.settings().step);
            finder.step(&w, laser, &[], |_, _| 1.0);
        }
        finder.read()
    };
    assert!((read(&mut laser, 1).unwrap() - 0.05).abs() < 3e-3);
    laser.slope = [0.01, 0.0];
    assert!(read(&mut laser, 1).is_none());
    laser.slope = [0.0; 2];
    laser.mount.pose.position.y -= 0.01;
    laser.mount.pose.rotation = kn_math::DQuat::from_rotation_z(-0.02);
    assert!(read(&mut laser, 12).is_none() && laser.beam() == Beam::Knocked);
    laser.watched = false;
    let off = read(&mut laser, 12).unwrap();
    assert!((off - 0.04).abs() < 3.5e-3, "{off}");
    laser.mount.pose.rotation = kn_math::DQuat::from_rotation_z(-0.1);
    assert!(read(&mut laser, 1).is_none() && laser.beam() == Beam::Leaning);
}

/// A wall between them hides it, and so does air that lets by a tenth of the light over 60 m, where clear air would carry it 300 m; a third gets there.
#[test]
fn a_lasers_beam_is_hidden_by_walls_and_dust() {
    let (mut w, laser, mut finder, _) = levelled(1.5);
    let mut read = |w: &World, air: f64| {
        for _ in 0..240 {
            finder.step(w, &laser, &[], |_, _| air);
        }
        finder.read().is_some()
    };
    assert!(read(&w, 1.0) && read(&w, 0.33) && !read(&w, 0.1));
    let wall = Shape::cuboid(DVec3::new(0.2, 4.0, 4.0));
    w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::X * 20.0))).unwrap();
    assert!(!read(&w, 1.0));
}
