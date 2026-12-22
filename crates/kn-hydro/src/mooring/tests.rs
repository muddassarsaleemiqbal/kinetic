use super::*;

/// A small boat's: 25 kg of anchor on 8 mm chain, 10.9 N/m in the water.
const SMALL: Tackle = Tackle { anchor: (Kind::Fluke, Kilograms::new(25.0)), bar: Meters::new(0.008) };

/// The catenary's own identities, by hand. 10 N/m of chain in 10 m of water pulled by 1,000 N: `√(h² + 2 h H / w)` = 45.8 m is off the bed, spanning `(H/w) acosh(1 + w h / H)`
/// = 44.4 m, and hangs 458 N on the bow. Of 60 m paid out 14.2 m lie: 58.5 m across. With 30 m out at the same pull all of it is off, `2 a asinh(√(L² − h²) / 2a)` = 28.19 m, and it stands 13.5° up at
/// the anchor.
#[test]
fn a_chain_hangs_as_a_catenary() {
    let steel = (10.0, 1e12);
    let long = hangs(steel, 60.0, 58.531, 10.0);
    assert!((long.along.value() / 1_000.0 - 1.0).abs() < 0.01 && (long.lies.value() - 14.17).abs() < 0.1, "{long:?}");
    assert!((long.down.value() - 458.3).abs() < 2.0 && long.lifts.value() == 0.0, "{long:?}");
    let short = hangs(steel, 30.0, 28.191, 10.0);
    assert!((short.along.value() / 1_000.0 - 1.0).abs() < 0.03, "{short:?}");
    // `V = H tan` at both ends: the bow carries the chain's whole weight more than the anchor does.
    let foot = short.along.value() * det::tan(short.lifts.value());
    assert!((short.down.value() - foot - 300.0).abs() < 1.0, "{short:?} {foot}");
}

/// Pulled off by a steady 1.7 kN for 200 s over 8 m of water: on 27 m of chain, a little over three times the depth, it stands up off the bed and drags on and on; on 63 m, seven
/// times, it drags a little to dig itself in and holds.
#[test]
fn a_short_scope_drags() {
    let pulled = |paid: f64| {
        let mut mooring = Mooring::drop(SMALL, Meters::new(paid), (Seabed::Sand, DVec3::Y * -8.0));
        // A 2 t float in a syrup of water, drawn off along x.
        let (mut x, mut v, mut last) = (0.0_f64, 0.0_f64, None);
        for _ in 0..60 * 200 {
            let holds = mooring.step(DVec3::new(x, 1.0, 0.0), Seconds::new(1.0 / 60.0));
            v += (1_700.0 + holds.force.x - 1_500.0 * v) / 2_000.0 / 60.0;
            x += v / 60.0;
            last = Some(holds);
        }
        (mooring.dragged().value(), last.unwrap())
    };
    let ((short, up), (long, held)) = (pulled(27.0), pulled(63.0));
    println!("{short} m {up:?}\n{long} m {held:?}");
    assert!(short > 25.0 && up.drags && up.chain.lifts.value() > 0.1, "{short} m: {up:?}");
    assert!(long < 5.0 && !held.drags && held.pull < held.most, "{long} m: {held:?}");
}

/// On rock it never digs in, and a jerk on a taut chain past 32 kN parts it.
#[test]
fn rock_holds_nothing_and_a_jerk_parts_it() {
    let mut mooring = Mooring::drop(SMALL, Meters::new(63.0), (Seabed::Rock, DVec3::ZERO));
    let mut x = 62.0;
    for _ in 0..2_400 {
        x += 0.01;
        let _ = mooring.step(DVec3::new(x, 5.0, 0.0), Seconds::new(1.0 / 240.0));
    }
    assert!(mooring.dragged().value() > 15.0, "{mooring:?}");
    assert!(!mooring.parted() && (SMALL.parts().value() / 31.7e3 - 1.0).abs() < 0.01);
    let _ = mooring.step(DVec3::new(x + 5.0, 5.0, 0.0), Seconds::new(1.0 / 240.0));
    assert!(mooring.parted(), "{mooring:?}");
}
