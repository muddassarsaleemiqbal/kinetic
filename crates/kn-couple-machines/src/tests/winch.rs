//! MECH-07, the coupled hydraulic winch (`validation.md` §2.6; Merritt, *Hydraulic Control Systems*, 1967, §3.10,
//! §6.6; Manring, *Hydraulic Control Systems*, 2005, §6.6): 2,000 kg on a 0.15 m drum through a 20:1 planetary of
//! 92 %, a 50 cc motor (`η_hm` 0.92, `η_v` 0.95), a 3:1 counterbalance valve at 280 bar and a 40 L/min pump
//! (`docs/decisions.md` §247, §249).

mod bench;

use bench::{DELIVERY, DISPLACEMENT, DRUM, ETA_HM, ETA_V, GEAR_EFFICIENCY, RATIO, WEIGHT, Winch};

/// The lowest gauge pressure at any node now, Pa.
fn lowest(w: &Winch) -> f64 {
    w.every.iter().map(|&n| w.pressure(n)).fold(f64::INFINITY, f64::min)
}

/// Steps a second (the bench's 240 Hz).
const PER_SECOND: u32 = 240;

/// Runs the winch for `seconds`, returning the mean and the largest departure from it of the line speed over the last
/// `last` seconds, and the lowest gauge pressure at any node over the run, Pa.
fn run(w: &mut Winch, seconds: u32, last: u32) -> (f64, f64, f64) {
    let (steps, tail) = (seconds * PER_SECOND, last.min(seconds) * PER_SECOND);
    let (mut speeds, mut floor) = (Vec::new(), f64::INFINITY);
    for k in 0..steps {
        w.step();
        floor = floor.min(lowest(w));
        if k + tail >= steps {
            speeds.push(w.line_speed());
        }
    }
    let mean = speeds.iter().sum::<f64>() / f64::from(tail.max(1));
    let spread = speeds.iter().map(|v| (v - mean).abs()).fold(0.0, f64::max);
    (mean, spread, floor)
}

/// Lifting at full spool, steady: the case's drum torque `W r` = 2,942 N·m, motor torque `W r / (20 × 0.92)` =
/// 159.9 N·m, motor pressure drop `T_m 2π / (D η_hm)` = 218.4 bar, motor speed `Q η_v / D` = 760 rpm and line speed
/// 0.597 m/s, each within 2 %. Centred, the valve's lines vent, the brake sets and the load holds with under 1 mm/s
/// of creep, read from the drum's angle over ten seconds and from its rate. Lowered, the lever eased to full over a second, the brake lifts once and stays off, the load never
/// rises, its speed holds within 2 % of its mean over the last two of four seconds after, and no node falls toward
/// a vacuum (the cavity sets in at −0.96 bar gauge; every node stays above −0.5 bar). Every step converges.
#[test]
fn mech_07_a_hydraulic_winch_lifts_holds_and_lowers_its_rated_load() {
    let tau = core::f64::consts::TAU;
    let (drum, torque) = (WEIGHT * DRUM, WEIGHT * DRUM / (RATIO * GEAR_EFFICIENCY));
    let (drop, rpm) = (torque * tau / (DISPLACEMENT * ETA_HM), DELIVERY * ETA_V / DISPLACEMENT * 60.0);
    let speed = rpm / 60.0 * tau / RATIO * DRUM;
    eprintln!("case: drum {drum:.0} N·m, motor {torque:.1} N·m, {:.1} bar, {rpm:.0} rpm, {speed:.4} m/s", drop / 1e5);

    let mut w = Winch::new(true);
    run(&mut w, 1, 1);
    w.spool(1.0);
    run(&mut w, 3, 1);
    w.drift = 0.0;
    let (lift, ripple, _) = run(&mut w, 1, 1);
    let motor = w.net.get(w.motor).map_or(0.0, |m| m.torque().value());
    let swallowed = w.net.get(w.motor).map_or(0.0, |m| m.flow().value());
    let motor_rpm = w.rig.rate(w.shafts[0]) * 60.0 / tau;
    let (got_drop, got_drum) = (w.motor_drop(), w.drum_torque());
    eprintln!(
        "lifting: drum {got_drum:.0} N·m, motor {motor:.1} N·m, {:.1} bar, {motor_rpm:.0} rpm, line {lift:.4} m/s \
         (±{ripple:.1e}); pump {:.2} L/min at {:.1} bar, the motor swallows {:.2}; angles drift {:.1e} rad/s (#114)",
        got_drop / 1e5,
        w.delivery() * 6e4,
        w.pressure(w.nodes[4]) / 1e5,
        swallowed * 6e4,
        w.drift
    );
    assert!((got_drum / drum - 1.0).abs() < 0.02, "drum torque {got_drum} against {drum}");
    assert!((motor / torque - 1.0).abs() < 0.02, "motor torque {motor} against {torque}");
    assert!((got_drop / drop - 1.0).abs() < 0.02, "motor drop {got_drop} against {drop}");
    assert!((motor_rpm / rpm - 1.0).abs() < 0.02, "motor {motor_rpm} rpm against {rpm}");
    assert!((lift / speed - 1.0).abs() < 0.02, "line speed {lift} against {speed}");

    w.spool(0.0);
    run(&mut w, 2, 1);
    w.drift = 0.0;
    let start = w.rig.angle(w.shafts[1]);
    let (creep, ..) = run(&mut w, 10, 10);
    let crept = (w.rig.angle(w.shafts[1]) - start) * DRUM / 10.0;
    eprintln!(
        "held: creep {:.1e} mm/s from the drum's angle, {:.1e} from its rate, on the brake ({:?}); angles drift \
         {:.1e} rad/s (#114)",
        crept * 1e3,
        creep * 1e3,
        w.brake(),
        w.drift
    );
    assert!(crept.abs() < 1e-3 && creep.abs() < 1e-3, "creep {crept} m/s from the angle, {creep} from the rate");

    let (mut floor, mut rose, mut lifted, mut reset) = (f64::INFINITY, false, false, false);
    for k in 0..PER_SECOND {
        w.spool(-f64::from(k + 1) / f64::from(PER_SECOND));
        w.step();
        floor = floor.min(lowest(&w));
        rose |= k > 24 && w.line_speed() > 0.0;
        let released = w.brake().is_some_and(|(capacity, ..)| capacity == 0.0);
        reset |= lifted && !released;
        lifted |= released;
    }
    let (lower, swing, after) = run(&mut w, 4, 2);
    let floor = floor.min(after);
    eprintln!(
        "lowering: line {lower:.4} m/s (±{:.2} %), pilot {:.1} bar, motor port {:.1} bar, valve {:.1} L/min; lowest \
         node {:.2} bar; unconverged {}",
        swing / lower.abs() * 100.0,
        w.pressure(w.nodes[3]) / 1e5,
        w.pressure(w.nodes[2]) / 1e5,
        w.net.get(w.cbv).map_or(0.0, |c| c.flow().value() * 6e4),
        floor / 1e5,
        w.unconverged
    );
    assert!(lifted && !reset, "the brake lifted {lifted}, set again {reset}");
    assert!(!rose, "the load rose while lowering");
    assert!(lower < -0.3, "lowering at {lower}");
    assert!(swing < 0.02 * lower.abs(), "lowering speed swings {swing} about {lower}");
    assert!(floor > -0.5e5, "a node fell to {floor} Pa");
    assert_eq!((w.unconverged, w.split), (0, 0), "unconverged steps, split steps");
}

/// The counterbalance valve alone, with no brake: centred, it seats and holds the motor's lifting port, and the load
/// creeps as fast as the motor's own leakage across it lets the port's oil out, `ω = −(G Δp + q_seat) / D`
/// (Merritt §3.10's leakage coefficient `G`; the valve's seat passes 0.3 mL/min at 100 bar), within 5 %. That is
/// 22 mm/s at the rated load, which is why a winch holds on its brake.
#[test]
fn mech_07_without_its_brake_the_load_creeps_at_the_motors_leakage() {
    let mut w = Winch::new(false);
    w.spool(1.0);
    run(&mut w, 3, 1);
    w.spool(0.0);
    run(&mut w, 3, 1);
    let (creep, ..) = run(&mut w, 5, 5);
    let drop = w.motor_drop();
    let d = DISPLACEMENT / core::f64::consts::TAU;
    // The motor's `G` passes 5/95 of `D ω` at the case's lifting point: `(1 − η_v) Q` at its 218.4 bar.
    let rated = WEIGHT * DRUM / (RATIO * GEAR_EFFICIENCY) * core::f64::consts::TAU / (DISPLACEMENT * ETA_HM);
    let leakage = (1.0 - ETA_V) * DELIVERY / rated * drop;
    let seat = 5e-16 * w.pressure(w.nodes[2]);
    let want = -(leakage + seat) / d / RATIO * DRUM;
    eprintln!("held on the valve: creep {:.2} mm/s against {:.2} at {:.1} bar", creep * 1e3, want * 1e3, drop / 1e5);
    assert!((creep / want - 1.0).abs() < 0.05, "creep {creep} against {want}");
    assert_eq!((w.unconverged, w.split), (0, 0), "unconverged steps, split steps");
}
