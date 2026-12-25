//! Wind on a person standing and walking (`person-body-balance.md` §7.2).

use kn_math::DVec3;
use kn_person_body::Segment;
use kn_units::KilogramsPerCubicMeter;

use super::standing_on;
use crate::water::Water;

const AIR: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(1.225);

/// What came of standing in a wind.
#[derive(Debug)]
struct Stood {
    /// How hard it pushed at first, N, and at the end.
    push: [f64; 2],
    /// How far the body leans into it at the end, degrees, by its centre of mass over its ankles.
    lean: f64,
    /// The farthest a foot went, m.
    feet: f64,
    /// The pelvis's lowest height over its height standing.
    lowest: f64,
}

/// Stands for `seconds` facing `x`, in a wind that blows as `wind` says at each time, m/s along `way`.
fn stands(way: DVec3, seconds: u32, wind: impl Fn(f64) -> f64) -> Stood {
    stands_after(240, way, seconds, wind)
}

/// [`stands`] once they have stood for `steps` in still air.
fn stands_after(steps: u32, way: DVec3, seconds: u32, wind: impl Fn(f64) -> f64) -> Stood {
    let (mut world, mut person) = standing_on(DVec3::Y);
    super::stand(&mut world, &mut person, steps);
    let pelvis = person.body(Segment::Pelvis).unwrap();
    let height = world.pose(pelvis).unwrap().position.y;
    let feet = |w: &kn_physics::World, p: &crate::Person| p.ankles(w).unwrap();
    let first = feet(&world, &person);
    let dt = world.settings().step.value();
    let mut out = Stood { push: [0.0; 2], lean: 0.0, feet: 0.0, lowest: 1.0 };
    let mut now = 0.0;
    while now < f64::from(seconds) {
        let push = person.in_wind(&mut world, |_| way * wind(now), AIR);
        if out.push[0] == 0.0 {
            out.push[0] = push.dot(way);
        }
        out.push[1] = push.dot(way);
        let posture = person.standing_posture(&world, DVec3::X);
        person.hold(&mut world, &posture);
        world.step();
        now += dt;
        out.feet = out.feet.max((feet(&world, &person) - first).length());
        out.lowest = out.lowest.min(world.pose(pelvis).unwrap().position.y / height);
    }
    let over = person.centre_of_mass(&world).0 - feet(&world, &person);
    out.lean = (-over.dot(way) / over.y).atan().to_degrees();
    out
}

/// In 15 m/s a person in clothes of 0.72 m² facing it is pushed by `½ · 1.225 · 0.72 · 225` = 99 N and leans `atan(99 / (80 · 9.81))` = 7.2° into it, from the ankles, on both feet; from
/// behind the same way back. A storm's 25 m/s, risen to over ten seconds, is 275 N and 19°, and they still stand.
#[test]
fn a_person_leans_into_the_wind() {
    for (way, speed) in [(-DVec3::X, 15.0), (DVec3::X, 12.0), (DVec3::Z, 15.0), (-DVec3::X, 25.0)] {
        let s = stands(way, 20, |t| speed * (t / 10.0).min(1.0));
        println!("{way} {speed} m/s: {s:.3?}");
        assert!(s.feet < 0.1 && s.lowest > 0.9, "{speed} m/s along {way}: {s:.3?}");
        if way.x < 0.0 {
            let (force, lean) = if speed < 20.0 { (99.0, 7.2) } else { (275.0, 19.3) };
            assert!((s.push[1] / force - 1.0).abs() < 0.15 && (s.lean - lean).abs() < 3.0, "{speed} m/s: {s:.3?}");
        }
    }
}

/// A gust that comes out of calm air in a second and is gone after three more: 15 m/s they take on both feet, 25 m/s puts them on the ground (gusts over 20 m/s knock people over: S. Murakami &
/// K. Deguchi, "New criteria for wind effects on pedestrians", *J. Wind Engineering and Industrial Aerodynamics* 7, 1981).
#[test]
fn a_gust_is_taken_on_the_feet() {
    // Half of those who had stood a little longer fell at 15 m/s (`docs/decisions.md` §1304).
    for (steps, speed) in [(240, 10.0), (240, 15.0), (265, 15.0), (285, 15.0), (240, 25.0)] {
        let s = stands_after(steps, -DVec3::X, 12, |t| gust(t, speed));
        println!("{speed}: {s:.3?}");
        assert_eq!(s.lowest > 0.85, speed < 20.0, "{speed} m/s: {s:.3?}");
    }
}

/// A gust that comes up in a second, blows for three and goes in one, m/s.
fn gust(t: f64, speed: f64) -> f64 {
    let up = ((t - 1.0).min(6.0 - t)).clamp(0.0, 1.0);
    speed * 0.5 * (1.0 - (core::f64::consts::PI * up).cos())
}

/// Walking for eight seconds into a wind that rises to 12 m/s, across it and with it: never down, and as far as in still air within a tenth, but into it, where they slow down by up to a quarter.
#[test]
fn a_person_walks_in_the_wind() {
    let mut still = None;
    for way in [DVec3::ZERO, -DVec3::X, DVec3::X, DVec3::Z] {
        let (mut world, mut person) = standing_on(DVec3::Y);
        super::stand(&mut world, &mut person, 240);
        let start = person.centre_of_mass(&world).0;
        let pelvis = person.body(Segment::Pelvis).unwrap();
        let height = world.pose(pelvis).unwrap().position.y;
        let mut lowest = 1.0_f64;
        for k in 0..240 * 8 {
            let blows = 12.0 * (f64::from(k) / 960.0).min(1.0);
            let _ = person.in_wind(&mut world, |_| way * blows, AIR);
            let posture =
                person.walking_posture(&world, DVec3::X, kn_units::MetersPerSecond::new(1.2), &|_: f64, _: f64| 0.0);
            person.hold(&mut world, &posture);
            world.step();
            lowest = lowest.min(world.pose(pelvis).unwrap().position.y / height);
        }
        let went = person.centre_of_mass(&world).0 - start;
        println!("{way}: went {went:.2}, lowest {lowest:.3}, {} footfalls", person.footfalls());
        let calm = *still.get_or_insert(went.x);
        assert!(
            lowest > 0.85 && (went.x / calm - 1.0).abs() < 0.1 || way.x < 0.0 && lowest > 0.85 && went.x > 0.7 * calm,
            "{way}: {went:.2} of {calm:.2}, lowest {lowest:.3}"
        );
    }
}

/// A slow walk against the wind keeps to its line: within 0.4 m of it over 20 s, where it came 0.9 and 1.2 m aside (§1364).
#[test]
fn a_slow_walk_keeps_its_line() {
    for blows in [5.0, 10.0] {
        let (mut world, mut person) = super::standing_on_a_plain(DVec3::Y);
        super::stand(&mut world, &mut person, 240);
        let start = person.centre_of_mass(&world).0;
        let mut aside = 0.0_f64;
        for k in 0..240 * 20 {
            let _ = person.in_wind(&mut world, |_| -DVec3::X * blows * (f64::from(k) / 960.0).min(1.0), AIR);
            let speed = kn_units::MetersPerSecond::new(0.6);
            let posture = person.walking_posture(&world, DVec3::X, speed, &|_: f64, _: f64| 0.0);
            person.hold(&mut world, &posture);
            world.step();
            aside = aside.max((person.centre_of_mass(&world).0 - start).z.abs());
        }
        let went = person.centre_of_mass(&world).0 - start;
        println!("{blows} m/s: went {went:.2}, {aside:.2} m aside at the most");
        assert!(went.x > 8.0 && aside < 0.4, "{blows} m/s: {went:.2}, {aside:.2} m aside");
    }
}

/// The wind has hold of what is over the water: of one who stands in it to the hips the upper half, and nothing of one who is
/// under it.
#[test]
fn the_wind_blows_over_the_water() {
    let push = |level: Option<f64>| {
        let (mut world, mut person) = standing_on(DVec3::Y);
        let pelvis = world.pose(person.body(Segment::Pelvis).unwrap()).unwrap().position.y;
        if let Some(over) = level {
            let (level, density) = (pelvis + over, kn_person_balance::water::FRESH_WATER);
            person.wet(&mut world, &Water { level, density, current: DVec3::ZERO, jacket: 0.0 });
        }
        person.in_wind(&mut world, |_| DVec3::X * 15.0, AIR).x
    };
    let (dry, hips, under) = (push(None), push(Some(0.0)), push(Some(2.0)));
    assert!((95.0..105.0).contains(&dry) && under == 0.0, "{dry} N, {under} N under water");
    assert!((0.5..0.75).contains(&(hips / dry)), "{hips} N of {dry}");
}
