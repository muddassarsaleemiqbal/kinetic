//! A parking pawl and a transfer case (`machines-drivetrain.md` §4.2, §5.2; issue #115).

use kn_drivetrain::Handle;
use kn_drivetrain::pawl::ParkingPawl;
use kn_drivetrain::transfer::{Range, TransferCase};
use kn_units::{NewtonMeters, RadiansPerSecond};

use super::rig::Rig;

/// A 1 kg·m² output shaft rolling at 0.5 rad/s, its pawl's gear 9 notches (40° apart), selected: the pawl drops into
/// the next notch, so within one pitch (1.40 s at that speed), and holds the shaft still against 1.5 kN·m up its
/// 2 kN·m tooth. Pushed with 3 kN·m its tooth gives and the shaft spins up at (3 − 2) kN·m / J.
#[test]
fn a_parking_pawl_drops_in_slowly_and_holds_to_its_strength() {
    let mut rig = Rig::new();
    let shaft = rig.shaft(1.0, 0.5);
    let pawl = ParkingPawl::new(&mut rig.line, shaft, 9, RadiansPerSecond::new(1.0), NewtonMeters::new(2000.0));
    let p: Handle<ParkingPawl> = rig.line.add(pawl);
    rig.line.get_mut(p).unwrap().select(true);
    let mut steps = 0_u32;
    while !rig.line.get(p).unwrap().locked() {
        rig.step();
        steps += 1;
        assert!(steps < 340, "the pawl never dropped in");
    }
    for _ in 0..12 {
        rig.step();
    }
    assert!(rig.rate(shaft).abs() < 1e-6, "locked, the shaft still turns at {} rad/s", rig.rate(shaft));
    rig.line.apply(shaft, 1500.0, 0.0);
    for _ in 0..240 {
        rig.step();
    }
    assert!(rig.rate(shaft).abs() < 1e-6, "against 1.5 kN·m: {} rad/s", rig.rate(shaft));
    let held = rig.line.get(p).unwrap().torque().value();
    assert!((held.abs() - 1500.0).abs() < 1.0, "the pawl held {held} N·m");
    rig.line.apply(shaft, 3000.0, 0.0);
    for _ in 0..240 {
        rig.step();
    }
    let w = rig.rate(shaft);
    assert!((w - 1000.0).abs() < 0.01 * 1000.0, "past its tooth: {w} rad/s after 1 s");
}

/// Left on a hill with 1.5 kN·m on it, a pawl that draws out under 600 N·m stays in when it is deselected, until the
/// brakes take all but 500 N·m of the weight; then the shaft is free.
#[test]
fn a_pawl_pinched_by_the_hill_waits_for_the_brakes() {
    let mut rig = Rig::new();
    let shaft = rig.shaft(1.0, 0.5);
    let pawl = ParkingPawl::new(&mut rig.line, shaft, 9, RadiansPerSecond::new(1.0), NewtonMeters::new(2000.0))
        .with_release(NewtonMeters::new(600.0));
    let p: Handle<ParkingPawl> = rig.line.add(pawl);
    rig.line.get_mut(p).unwrap().select(true);
    for _ in 0..340 {
        rig.step();
    }
    rig.line.apply(shaft, 1500.0, 0.0);
    rig.step();
    rig.line.get_mut(p).unwrap().select(false);
    for _ in 0..24 {
        rig.step();
    }
    assert!(rig.line.get(p).unwrap().locked() && rig.rate(shaft).abs() < 1e-6, "it let go under 1.5 kN·m");
    rig.line.apply(shaft, 500.0, 0.0);
    for _ in 0..24 {
        rig.step();
    }
    assert!(!rig.line.get(p).unwrap().locked() && rig.rate(shaft) > 1.0, "it is still pinched");
}

/// The same pawl selected with the shaft at 20 rad/s, past its 1 rad/s engage speed: it ratchets over the notches
/// (about 29 in one second) and the shaft keeps its speed.
#[test]
fn a_parking_pawl_ratchets_over_a_fast_shaft() {
    let mut rig = Rig::new();
    let shaft = rig.shaft(1.0, 20.0);
    let pawl = ParkingPawl::new(&mut rig.line, shaft, 9, RadiansPerSecond::new(1.0), NewtonMeters::new(2000.0));
    let p: Handle<ParkingPawl> = rig.line.add(pawl);
    rig.line.get_mut(p).unwrap().select(true);
    for _ in 0..240 {
        rig.step();
    }
    let pawl = rig.line.get(p).unwrap();
    assert!(!pawl.locked(), "it locked a shaft at 20 rad/s");
    assert!((27..=29).contains(&pawl.ratchets()), "{} ratchets", pawl.ratchets());
    assert!((rig.rate(shaft) - 20.0).abs() < 1e-6, "the shaft slowed to {}", rig.rate(shaft));
}

/// A transfer case driven at 1 kN·m: in high range, two-wheel drive, the rear (2 kg·m²) takes it all and spins up
/// with the input (0.5 kg·m²) at 1000 / 2.5 rad/s². In four-wheel drive the front (1.5 kg·m²) is locked to it too:
/// 1000 / 4. In low range (2.64:1) the outputs turn at 1/2.64 of the input with the input's torque multiplied: the
/// reflected inertia is `J_in + J_out / r²`, so the input gains 1000 / (0.5 + 3.5 / 2.64²) rad/s each second.
/// Shifting low to high in motion goes through neutral and waits for the dog's speeds to match.
#[test]
fn a_transfer_case_splits_ranges_and_locks_the_front() {
    let run = |range: Range, four: bool| {
        let mut rig = Rig::new();
        let input = rig.shaft(0.5, 0.0);
        let rear = rig.shaft(2.0, 0.0);
        let front = rig.shaft(1.5, 0.0);
        let case = TransferCase::new(&mut rig.line, [input, rear, front], 2.64, RadiansPerSecond::new(2.0));
        let c: Handle<TransferCase> = rig.line.add(case);
        rig.line.get_mut(c).unwrap().shift(range);
        rig.line.get_mut(c).unwrap().four_wheel(four);
        rig.line.apply(input, 1000.0, 0.0);
        for _ in 0..240 {
            rig.step();
        }
        (rig.rate(input), rig.rate(rear), rig.rate(front), rig)
    };
    let (i, r, f, _) = run(Range::High, false);
    let want = 1000.0 / 2.5;
    assert!((i - want).abs() < 2e-3 * want && (r - want).abs() < 2e-3 * want, "2H: {i}, {r}");
    assert!(f.abs() < 1e-6, "2H: the front turned at {f}");
    let (i, r, f, _) = run(Range::High, true);
    let want = 1000.0 / 4.0;
    assert!((i - want).abs() < 2e-3 * want && (f - r).abs() < 1e-6 * want, "4H: {i}, {r}, {f}");
    let (i, r, f, _) = run(Range::Low, true);
    let want = 1000.0 / (0.5 + 3.5 / (2.64 * 2.64));
    assert!((i - want).abs() < 2e-3 * want, "4L: input {i} against {want}");
    assert!((r - i / 2.64).abs() < 1e-6 * want && (f - r).abs() < 1e-6 * want, "4L: {i}, {r}, {f}");
}

/// Shifting a coasting case from low to high: in low the input runs 2.64 times the rear, so the high range's dog cannot
/// engage; the case stands in neutral until the input is slowed to the rear's speed, then engages.
#[test]
fn a_transfer_case_waits_in_neutral_for_its_dog() {
    let mut rig = Rig::new();
    let input = rig.shaft(0.5, 26.4);
    let rear = rig.shaft(2.0, 10.0);
    let front = rig.shaft(1.5, 10.0);
    let case = TransferCase::new(&mut rig.line, [input, rear, front], 2.64, RadiansPerSecond::new(2.0));
    let c: Handle<TransferCase> = rig.line.add(case);
    rig.line.get_mut(c).unwrap().shift(Range::Low);
    rig.step();
    assert_eq!(rig.line.get(c).unwrap().range(), Range::Low, "26.4 against 2.64 × 10: low engages at once");
    rig.line.get_mut(c).unwrap().shift(Range::High);
    for _ in 0..4 {
        rig.step();
    }
    assert_eq!(rig.line.get(c).unwrap().range(), Range::Neutral, "16.4 rad/s apart: no dog");
    // The engine slows the input: 50 N·m against it.
    rig.line.apply(input, -50.0, 0.0);
    let mut steps = 0_u32;
    while rig.line.get(c).unwrap().range() != Range::High {
        rig.step();
        steps += 1;
        assert!(steps < 240, "high never engaged: input {}, rear {}", rig.rate(input), rig.rate(rear));
    }
    rig.line.apply(input, 0.0, 0.0);
    rig.step();
    assert!(
        (rig.rate(input) - rig.rate(rear)).abs() < 1e-6 * 10.0,
        "high: {} against {}",
        rig.rate(input),
        rig.rate(rear)
    );
}
