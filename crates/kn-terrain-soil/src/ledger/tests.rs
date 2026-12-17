use kn_units::Kilograms;

use super::{Ledger, TICK, ticks_in};
use crate::SoilKind;

#[test]
fn a_proportional_take_is_exact_and_conserves_every_tick() {
    let mut a = Ledger::new();
    assert!(a.add(SoilKind::Sand, 1_000_003));
    assert!(a.add(SoilKind::Clay, 2_000_001));
    assert!(a.add(SoilKind::Snow, 7));
    let before = a.total();
    let b = a.take(1_234_567);
    assert_eq!(b.total(), 1_234_567);
    assert_eq!(a.total() + b.total(), before);
    // Hand calculation: the shares are 411,522.06, 823,042.06 and 2.88 ticks; the floors give 1,234,566, and the one
    // tick left goes to the largest remainder, snow's.
    assert_eq!(b.ticks(SoilKind::Sand), 411_522);
    assert_eq!(b.ticks(SoilKind::Clay), 823_042);
    assert_eq!(b.ticks(SoilKind::Snow), 3);
    let mut c = b;
    let mut d = a;
    assert!(d.absorb(&mut c));
    assert_eq!(d.total(), before);
    assert_eq!(c.total(), 0);
}

#[test]
fn a_mass_converts_to_whole_ticks_and_a_remainder() {
    let (n, rest) = ticks_in(Kilograms::new(1.0)).unwrap();
    assert_eq!(n, 1_600_000);
    assert!(rest.value().abs() < 1e-15);
    let (n, rest) = ticks_in(Kilograms::new(1.0 + 0.5 * TICK.value())).unwrap();
    assert_eq!(n, 1_600_000);
    assert!((rest.value() - 0.5 * TICK.value()).abs() < 1e-15);
    assert!(ticks_in(Kilograms::new(-1.0)).is_none());
    let mut l = Ledger::new();
    assert!(l.add(SoilKind::Gravel, 1_600_000));
    assert!((l.mass().value() - 1.0).abs() < 1e-12);
}
