//! The instruments against what the handbook says of them. North is -z here, and so east is x.

use super::*;

const DT: Seconds = Seconds::new(0.02);
const NORTH: DVec3 = DVec3::NEG_Z;
const FULL: Pascals = Pascals::new(16_900.0);
const G: f64 = 9.806_65;
/// 45° north.
const AT: (DVec3, f64) = (NORTH, 0.707);

/// A case on a level course `heading` (clockwise from north), banked by `bank` in the turn that goes with it at 50 m/s, and pitched by `pitch`.
fn flies(heading: f64, bank: f64, pitch: f64) -> Felt {
    let ahead = DQuat::from_rotation_y(0.5 * PI - heading);
    let stands = ahead * DQuat::from_rotation_z(pitch) * DQuat::from_rotation_x(bank);
    let rate = G * bank.tan() / 50.0;
    let right = ahead * DVec3::Z;
    Felt { stands, turns: DVec3::Y * -rate, force: DVec3::Y * G + right * (G * bank.tan()) }
}

fn degrees(r: Radians) -> f64 {
    r.value().to_degrees()
}

/// Straight and level it shows both nothing; banked 20° to the right and 10° nose up it shows that; and a standing one is at nine tenths of its speed within three minutes.
#[test]
fn a_horizon_shows_how_the_aeroplane_stands() {
    let h = Horizon::running();
    let [pitch, roll] = h.shows(flies(1.0, 0.0, 0.0).stands).map(degrees);
    assert!(pitch.abs() < 1e-9 && roll.abs() < 1e-9);
    let [pitch, roll] = h.shows(flies(1.0, 20.0_f64.to_radians(), 10.0_f64.to_radians()).stands).map(degrees);
    println!("{pitch:.2} {roll:.2}");
    assert!((pitch - 10.0).abs() < 0.01 && (roll - 20.0).abs() < 0.01);
    let mut h = Horizon::default();
    (0..9_000).for_each(|_| h.step(&flies(0.0, 0.0, 0.0), FULL, AT, DT));
    println!("{:.3}", h.wheel.speed);
    assert!((0.90..1.0).contains(&h.wheel.speed));
}

/// Half a turn at 3° a second leaves it 3 to 5° wrong, and a few minutes straight put it right.
#[test]
fn a_turn_teaches_it_wrong() {
    let mut h = Horizon::running();
    let bank = (50.0 * MARK / G).atan();
    let mut heading = 0.0;
    for _ in 0..3_000 {
        heading += MARK * DT.value();
        h.step(&flies(heading, bank, 0.0), FULL, AT, DT);
    }
    let wrong = |h: &Horizon| h.axis().angle_between(DVec3::Y).to_degrees();
    let after = wrong(&h);
    (0..9_000).for_each(|_| h.step(&flies(heading, 0.0, 0.0), FULL, AT, DT));
    println!("{after:.1} degrees, then {:.2}", wrong(&h));
    assert!((3.0..5.0).contains(&after) && wrong(&h) < 0.3);
}

/// Its pump gone in level flight, it leans a degree or two in the first minutes, which nobody sees, and past 15° within a quarter of an hour. The turn needle, on its own motor, stays right.
#[test]
fn without_its_pump_it_leans_over_slowly() {
    let mut h = Horizon::running();
    (0..15_000).for_each(|_| h.step(&flies(0.5, 0.0, 0.0), FULL, AT, DT));
    let mut wrong = Vec::new();
    for _ in 0..15 {
        (0..3_000).for_each(|_| h.step(&flies(0.5, 0.0, 0.0), Pascals::ZERO, AT, DT));
        wrong.push(h.axis().angle_between(DVec3::Y).to_degrees());
    }
    println!("{wrong:.1?}, at {:.2} of its speed", h.wheel.speed);
    assert!(wrong[1] < 3.0 && wrong[14] > 15.0 && h.wheel.speed < 0.1);
    let mut needle = TurnNeedle::default();
    let bank = (50.0 * MARK / G).atan();
    (0..200).for_each(|_| needle.step(&flies(0.0, bank, 0.0), true, DT));
    println!("needle {:.2}, ball {:.2}", needle.needle(), degrees(needle.ball()));
    assert!((needle.needle() - bank.cos()).abs() < 0.02 && degrees(needle.ball()).abs() < 0.1);
}

/// A dive and a pull to 85° take it past its stop: it swings away and shows nonsense for minutes. Those to 50° do not.
#[test]
fn a_steep_pull_topples_it() {
    let loops = |most: f64| {
        let mut h = Horizon::running();
        for k in 0..1_500 {
            let pitch = most * (2.0 * PI * f64::from(k) / 1_500.0).sin();
            h.step(&flies(0.5, 0.0, pitch), FULL, AT, DT);
        }
        h.axis().angle_between(DVec3::Y).to_degrees()
    };
    let (tame, wild) = (loops(50.0_f64.to_radians()), loops(85.0_f64.to_radians()));
    println!("{tame:.1} {wild:.1}");
    assert!(tame < 3.0 && wild > 10.0);
}

/// Set on 090 it stays there through a quarter of an hour but for some 3°, most of them the earth's; turned to 180 it shows that; and banked past its stop it runs off.
#[test]
fn a_heading_gyro_drifts_and_runs_off() {
    let mut g = HeadingGyro::running(DVec3::X);
    let east = 0.5 * PI;
    g.set(flies(east, 0.0, 0.0).stands, Radians::new(east));
    (0..45_000).for_each(|_| g.step(&flies(east, 0.0, 0.0), FULL, AT, DT));
    let drift = degrees(g.shows(flies(east, 0.0, 0.0).stands)) - 90.0;
    println!("{drift:.2} degrees in a quarter of an hour");
    assert!((1.0..5.0).contains(&drift.abs()));
    g.set(flies(east, 0.0, 0.0).stands, Radians::new(east));
    let mut heading = east;
    for _ in 0..1_500 {
        heading += MARK * DT.value();
        g.step(&flies(heading, 0.26, 0.0), FULL, AT, DT);
    }
    let shows = degrees(g.shows(flies(heading, 0.0, 0.0).stands));
    println!("{shows:.1} of 180");
    assert!((shows - 180.0).abs() < 2.0);
    // On its side, its axis along the wing.
    let mut g = HeadingGyro::running(DVec3::Z);
    g.set(flies(east, 0.0, 0.0).stands, Radians::new(east));
    let side = Felt { force: DVec3::Y * G, turns: DVec3::ZERO, ..flies(east, 1.3, 0.0) };
    (0..250).for_each(|_| g.step(&side, FULL, AT, DT));
    let off = degrees(g.shows(flies(east, 0.0, 0.0).stands)) - 90.0;
    println!("{off:.1} degrees off");
    assert!(off.abs() > 20.0);
}

/// In a field that dips 65°, straight and level it is right all round. Turning right through north at 3° a second its card has gone the wrong way, as pilots are taught: it shows a turn to the left.
#[test]
fn a_compass_dips_in_a_turn_through_north() {
    let dip = 65.0_f64.to_radians();
    let field = NORTH * dip.cos() - DVec3::Y * dip.sin();
    for heading in [0.3, 1.5, 3.0, 5.0] {
        let shows = compass(&flies(heading, 0.0, 0.0), field).value();
        assert!((shows - heading).abs() < 1e-9, "{shows} for {heading}");
    }
    let bank = (50.0 * MARK / G).atan();
    let shows = degrees(compass(&flies(0.0, bank, 0.0), field));
    println!("{shows:.0} degrees on a heading of north");
    assert!((300.0..350.0).contains(&shows));
}
