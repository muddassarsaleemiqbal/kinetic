//! C3, small: two wagons behind the locomotives roll on the straight route for half a second, and their state hashes
//! the same on one thread and on many (the whole run to the stop is the bench's, `examples/traction.rs`).

use super::measure::{determinism, round_trip};
use super::{Train, consist::SPEED};

#[test]
fn c3_a_short_train_rolls_on_its_route_and_hashes_alike_on_any_threads() {
    let Some(mut t) = Train::new(2) else { panic!("the train was not built") };
    for _ in 0..30 {
        t.frame();
    }
    let r = t.reading();
    assert!(!r.fault && !r.broken && r.on_route && r.emergency.is_none(), "{r:?}");
    assert!((r.speed - SPEED).abs() < 0.05, "{} m/s", r.speed);
    let (wide, one) = determinism(2, 10);
    assert!(wide.is_some() && wide == one, "{wide:?} against {one:?}");
}

/// The same train saved at speed and read back into one never stepped goes on bit for bit: its world, its wheelsets'
/// and couplers' rows, its brake pipe and its hoses.
#[test]
fn c3_a_short_train_goes_on_bit_for_bit_from_a_save() {
    let r = round_trip(2, 5, 5).unwrap().unwrap();
    assert_eq!(r.after[0], r.after[1], "{r:?}");
}
