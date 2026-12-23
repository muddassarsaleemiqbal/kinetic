//! A hard start.

use super::{Kind, Test, ran};

/// By hand, what the tyres push 2.5 t ahead with turns the axle back by their 0.4 m, against its two leaves' `k L² / 4` of 35.5 kN/m and 1.4 m,
/// 34.8 kN·m a radian together: 0.105 rad where they spin at 3.7 m/s². The clutch, let in all at once, throws it past that. Where the wheels hang
/// each by itself there is nothing to wind.
#[test]
fn a_live_axle_winds_up_on_a_hard_start() {
    let [(alone, _), (dry, far), (wet, _)] =
        [(Kind::Pickup, false), (Kind::Live, false), (Kind::Live, true)].map(|(kind, wet)| {
            let r = ran(kind, Test::Launch { wet });
            println!("{kind:?}, wet {wet}: {:.3?}, {:.1} m, slips {:.2?}", r.start.unwrap(), r.distance, r.slips);
            (r.start.unwrap(), r.distance)
        });
    assert!(alone.wound[1] == 0.0);
    let by_hand = 2_500.0 * 2.0 * far / dry.took.unwrap().powi(2) * 0.4 / 34.8e3;
    assert!((dry.wound[0] / by_hand - 1.0).abs() < 0.1, "{:?} for {by_hand:.3}", dry.wound);
    assert!((2.0..4.0).contains(&(dry.wound[1] / dry.wound[0])), "{:?}", dry.wound);
    // The wet road takes less, and it goes no slower for its axle.
    assert!(wet.wound[0] < 0.8 * dry.wound[0] && wet.took.unwrap() > 1.3 * dry.took.unwrap());
    assert!((dry.took.unwrap() / alone.took.unwrap() - 1.0).abs() < 0.06);
}
