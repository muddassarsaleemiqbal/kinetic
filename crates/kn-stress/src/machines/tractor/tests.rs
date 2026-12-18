//! DT-04's group step under load with MECH-05's engine on the dyno.

use super::*;

/// The engine ploughing at about 380 N·m in group 3, range 2 (1,376 N·m at the output) steps up to group 4 under
/// load at 4 s: the box's output torque, over a 0.1 s window, never falls below 70 % of what it was (Renius ch. 6),
/// the engine, pulled down to the new ratio's speed, stays above 80 % of rated, and the box ends in group 4, range 2.
///
/// The window is the drawbar's view: on this stiff stand each firing (110 Hz at rated) swings the output torque from
/// about half to one and a half times its mean, which tyres and hitch filter out (§310); one step's sample says nothing
/// of the pull.
#[test]
fn dt04_the_powershift_steps_under_load_behind_the_real_engine() {
    let mut t = Tractor::new(380.0 * 1.51 * 2.4).unwrap();
    t.run(3.9);
    let mut window = [0.0; 24];
    let (mut ripple_low, mut ripple_high) = (f64::INFINITY, 0.0_f64);
    for slot in &mut window {
        t.step();
        *slot = t.reading().output_torque;
        ripple_low = ripple_low.min(*slot);
        ripple_high = ripple_high.max(*slot);
    }
    let before = window.iter().sum::<f64>() / 24.0;
    let settled = t.reading();
    t.shift(1);
    let (mut least, mut engine, mut locked) = (f64::INFINITY, f64::INFINITY, None);
    let mut k = 0;
    while t.reading().time < 8.0 {
        t.step();
        let r = t.reading();
        window[k % 24] = r.output_torque;
        k += 1;
        engine = engine.min(r.engine_rpm);
        if locked.is_none_or(|at| r.time < at + 0.2) {
            least = least.min(window.iter().sum::<f64>() / 24.0);
        }
        if locked.is_none() && !r.shifting {
            locked = Some(r.time);
        }
    }
    println!("firing ripple before the shift: {ripple_low:.0} to {ripple_high:.0} N·m");
    let r = t.reading();
    println!(
        "before: {:.0} rpm, {:.0} N·m engine, {before:.0} N·m out; least {least:.0} N·m ({:.3}); engine least {engine:.0} \
         rpm; locked at {locked:?}; after: group {} range {}, {:.0} rpm, {:.0} N·m",
        settled.engine_rpm,
        settled.engine_torque,
        least / before,
        r.group,
        r.range,
        r.engine_rpm,
        r.engine_torque
    );
    assert!(least >= 0.7 * before, "the pull fell to {}", least / before);
    assert!(engine > 0.8 * 2200.0, "the engine sagged to {engine} rpm");
    assert_eq!((r.group, r.range), (4, 2));
    assert!((r.ratio / (1.31 * 2.4) - 1.0).abs() < 1e-9);
}
