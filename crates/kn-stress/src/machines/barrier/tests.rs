use super::*;

const UPWARD: Order = Order { up: true, lit: false };
const LET_GO: Order = Order { up: false, lit: true };

/// Seconds until `done`, 30 at the most.
fn until(b: &mut Barrier, order: Order, done: impl Fn(&BarrierReading) -> bool) -> f64 {
    for n in 0..7_200 {
        b.step(order);
        if done(&b.reading()) {
            return f64::from(n) * DT;
        }
    }
    f64::INFINITY
}

/// It falls in the 6 to 8 s that the guidelines give, onto its cushion, and the pump takes as long to lift it. Up, it stays there an hour on its coil's current.
#[test]
fn it_comes_down_by_its_weight_and_goes_up_by_its_pump() {
    let mut b = Barrier::new(true, 0.9);
    assert!(until(&mut b, UPWARD, |r| r.boom.0 < 0.98 * UP).is_infinite());
    let falls = until(&mut b, LET_GO, |r| r.boom.0 < 0.01);
    let lands = b.reading().boom.1.abs();
    let lifts = until(&mut b, UPWARD, |r| r.boom.0 > 0.99 * UP);
    println!("down in {falls:.1} s at {lands:.3} rad/s, up in {lifts:.1} s");
    assert!((6.0..8.0).contains(&falls) && (6.0..8.0).contains(&lifts) && lands < 0.1, "{falls} {lands} {lifts}");
    assert!(b.reading().settled);
}

/// With the mains gone its battery holds it up through the twelve hours asked for, and when it is flat the coil lets go and the arm comes down.
#[test]
fn a_flat_battery_lets_it_down() {
    let mut b = Barrier::new(true, 1.0);
    b.stand(12.0, UPWARD);
    assert!(until(&mut b, UPWARD, |r| r.boom.0 < 0.98 * UP).is_infinite());
    println!("after twelve hours: {:?}", b.reading());
    let mut hours = 12.0;
    while hours < 200.0 && b.reading().held {
        b.stand(4.0, UPWARD);
        b.step(UPWARD);
        b.step(UPWARD);
        hours += 4.0;
    }
    println!("let go after {hours} h: {:?}", b.reading());
    assert!(hours < 200.0 && until(&mut b, UPWARD, |r| r.boom.0 < 0.01) < 9.0);
}
