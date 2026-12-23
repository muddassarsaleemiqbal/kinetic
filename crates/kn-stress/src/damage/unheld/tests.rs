//! The seven long beams' own numbers.

use kn_structure::{Bent, Curve, Ductility, Unheld};

use super::*;

/// Each gives at its own moment over its arm, with its weight's: held, the I at its plastic moment; the same with nothing to hold it at [`kn_structure::Unbraced`]'s, a good deal less, and it goes over; the
/// flat bar soonest of all. A channel loaded behind its web tips like the I; at its own middle it is twisted too, and tears off a little sooner.
#[test]
fn long_beams_go_over() {
    let mut s = LongBeams::new().unwrap();
    for _ in 0..60 * 64 {
        s.frame();
    }
    let shown = s.standing();
    println!("{shown:.3?}");
    let sections = all();
    let hand = |n: usize, free: bool| {
        let (section, ..) = sections[n];
        let member = Member { section, material: Material::STEEL };
        let unheld = free.then(|| Unheld::cantilever(Meters::new(LONG)));
        let bent = Bent { unheld, ..Bent::straight(Ductility::S355) };
        let own = section.area().value() * 7850.0 * LONG * 9.806_65 * (0.5 * LONG + GAP);
        (bent.yields_at(&member, -DVec3::Z, 0.0).value() - own) / (LONG + GAP)
    };
    for (n, free) in [(0, false), (1, true), (2, true), (5, true)] {
        let (gave, by_hand) = (shown.gave_at[n].unwrap(), hand(n, free));
        assert!((gave / by_hand - 1.0).abs() < 0.03, "{n}: {gave} N against {by_hand}");
        assert!((shown.rolled[n] != 0.0) == free, "{n}");
    }
    let gave = |n: usize| shown.gave_at[n].or(shown.off_at[n]).unwrap();
    assert!(gave(1) < 0.75 * gave(0) && gave(2) < 0.2 * gave(1));
    let (_, beam) = Member { section: sections[1].0, material: Material::STEEL }
        .unbraced(&Unheld::cantilever(Meters::new(LONG)))
        .unwrap();
    let most = beam.resistance(Curve::A).value();
    assert!(most < 0.75 * beam.plastic().value(), "{most}");
    assert!(shown.off_at[6] < shown.off_at[5] && gave(6) <= gave(5), "{:?}", shown.off_at);
}
