//! A breaker's bite against its own laws by hand and its makers' hourly rates.

use kn_units::{Joules, Meters, Pascals};

use super::{Breaking, Point};

/// Blows and seconds to the first piece, and the piece, m³, of `energy` J `rate` times a second.
fn breaks(shank: f64, (energy, rate): (f64, f64), (thick, edge): (f64, f64)) -> (u32, f64, f64) {
    let point = Point::moil(Meters::new(shank));
    let mut b = Breaking::new(point, Pascals::new(30e6), Meters::new(thick), Meters::new(edge));
    for k in 1..20_000 {
        let bite = b.blow(Joules::new(energy));
        if bite.off.value() > 0.0 {
            return (k, f64::from(k) / rate, bite.off.value());
        }
    }
    panic!("nothing broke")
}

/// To 50 mm: `82.6 × 30^−0.544 × 30 MPa` = 389.5 MPa on a cone, `389.5e6 π 0.364² 0.05³/3` = 6,756 J, 8,445 J of blows with four
/// fifths taken. Past its nose, 38.5 mm of radius at 105.8 mm on a 77 mm shank, the depth goes with the work. Tolerance 0.5 %.
#[test]
fn a_point_goes_as_deep_as_its_work_takes_it() {
    let stands = |work: f64, blows: u32| {
        let point = Point::moil(Meters::new(0.077));
        let mut b = Breaking::new(point, Pascals::new(30e6), Meters::new(5.0), Meters::new(50.0));
        for _ in 0..blows {
            b.blow(Joules::new(work / f64::from(blows)));
        }
        b.depth().value()
    };
    for blows in [1, 100] {
        assert!((stands(8_445.0, blows) / 0.05 - 1.0).abs() < 5e-3, "{}", stands(8_445.0, blows));
    }
    let (two, three) = (stands(2e5, 50), stands(3e5, 50));
    let per_joule = 0.8 / (389.5e6 * core::f64::consts::PI * 0.0385 * 0.0385);
    assert!(((three - two) / (1e5 * per_joule) - 1.0).abs() < 5e-3, "{two} {three}");
}

/// An excavator's breaker on a 0.3 m slab, 0.4 m in from its edge, has a piece off in seconds, and with ten more to set itself on the next
/// makes some tens of cubic metres an hour, as such a one is sold for (a maker's list gives 12 to 28 for its 140 mm tool). A hand
/// breaker takes a hand's width of a 0.15 m slab in some seconds. A slab breaks sooner than a block does.
#[test]
fn a_breaker_breaks_what_it_is_sold_to_break() {
    let (blows, time, off) = breaks(0.14, (3_000.0, 8.5), (0.3, 0.4));
    let hourly = 3_600.0 * off / (time + 10.0);
    println!("excavator's: {blows} blows, {time:.1} s, {:.0} L, {hourly:.0} m³/h", 1e3 * off);
    assert!((1.0..15.0).contains(&time) && (10.0..45.0).contains(&hourly));
    let (blows, time, off) = breaks(0.032, (39.0, 25.0), (0.15, 0.1));
    println!("hand: {blows} blows, {time:.1} s, {:.1} L", 1e3 * off);
    assert!((1.0..20.0).contains(&time));
    let (block, _, _) = breaks(0.14, (3_000.0, 8.5), (2.0, 0.4));
    let (slab, _, _) = breaks(0.14, (3_000.0, 8.5), (0.15, 0.4));
    println!("{block} blows for a block, {slab} for a thin slab");
    assert!(slab < block);
}
