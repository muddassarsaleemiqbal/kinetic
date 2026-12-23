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

/// 8 t brought up on 30 m of taut chain flat along the bed at 0.5 m/s: `v √(m EA / L)` = 19.1 kN by hand. At 1 m/s that is 38 kN and the chain parts. Eight metres of 12 mm
/// nylon beside a loop of it take the same metre a second at `P (3 E / P L ε)^⅔` = 9.0 kN, `E` = `½ m v²` less what the chain takes, and stretch 1.25 m, the chain 5 cm more; with too short a loop the chain is taut again first.
#[test]
fn nylon_takes_the_snatch_that_parts_a_chain() {
    // An anchor no boat of 8 t moves.
    let tackle = Tackle { anchor: (Kind::Fluke, Kilograms::new(50_000.0)), ..SMALL };
    let snatch = |speed: f64, snubber: Option<Snubber>| {
        let mut mooring = Mooring::drop(tackle, Meters::new(30.0), (Seabed::Sand, DVec3::ZERO));
        mooring.snubber = snubber;
        let (mut x, mut v, mut most, mut reach) = (29.98_f64, speed, 0.0_f64, 0.0_f64);
        for _ in 0..24_000 {
            let holds = mooring.step(DVec3::new(x, 0.02, 0.0), Seconds::new(1.0 / 2_400.0));
            v += holds.force.x / 8_000.0 / 2_400.0;
            x += v / 2_400.0;
            (most, reach) = (most.max(-holds.force.x), reach.max(x - 30.0));
        }
        println!("{:.2} kN over {reach:.3} m, parted {}, {:?}", most / 1e3, mooring.parted(), mooring.snubber);
        (most, reach, mooring.parted())
    };
    let nylon =
        |slack: f64| Snubber { length: Meters::new(8.0), parts: Newtons::new(29.4e3), slack: Meters::new(slack) };
    let (chain, _, parted) = snatch(0.5, None);
    let by_hand = 0.5 * det::sqrt(8_000.0 * 85.4e9 * 0.008 * 0.008 / 30.0);
    assert!((chain / by_hand - 1.0).abs() < 0.03 && !parted, "{chain} against {by_hand}");
    assert!(snatch(1.0, None).2);
    let whole = 8.0 * REACH;
    // The chain stretches by its share first, `T² L / 2 EA`.
    let nylons = |energy: f64| 29.4e3 * det::pow(3.0 * energy / (29.4e3 * whole), 2.0 / 3.0);
    let takes = nylons(4_000.0) * nylons(4_000.0) * 30.0 / (2.0 * 85.4e9 * 0.008 * 0.008);
    let by_hand = nylons(4_000.0 - takes);
    let (rope, reach, parted) = snatch(1.0, Some(nylon(3.0)));
    assert!((rope / by_hand - 1.0).abs() < 0.03 && !parted, "{rope} against {by_hand}");
    let stretches = whole * det::sqrt(by_hand / 29.4e3) + by_hand * 30.0 / (85.4e9 * 0.008 * 0.008);
    assert!((reach / stretches - 1.0).abs() < 0.02, "{reach} m against {stretches}");
    assert!(snatch(1.0, Some(nylon(0.3))).0 > 1.5 * rope);
}

/// An anchor pulled in at 1.8 kN is hove up from straight over: it lets go of sand for a quarter of that and of mud for 85 %, and its own 213 N in the water, then hangs with its
/// chain. Let down, it is on the bed again and has to dig itself in anew.
#[test]
fn an_anchor_is_broken_out_and_weighed() {
    let dt = Seconds::new(1.0 / 240.0);
    for (bed, share) in [(Seabed::Sand, 0.25), (Seabed::Mud, 0.85)] {
        let mut mooring = Mooring::drop(SMALL, Meters::new(63.0), (bed, DVec3::Y * -8.0));
        let mut x = 60.0;
        while mooring.step(DVec3::new(x, 1.0, 0.0), dt).pull.value() < 1_800.0 {
            x += 0.002;
        }
        let over = mooring.anchor + DVec3::Y * 9.0;
        let (mut hardest, mut steps) = (0.0_f64, 0);
        while !mooring.aweigh() && steps < 100_000 {
            // A millimetre of taut chain is 600 N.
            mooring.paid -= Meters::new(if mooring.paid.value() > 9.02 { 0.01 } else { 1e-5 });
            hardest = hardest.max(mooring.step(over, dt).force.length());
            steps += 1;
        }
        let by_hand = 25.0 * SUNK * GRAVITY + share * 1_800.0 + 9.0 * SMALL.weighs();
        println!("{bed:?}: {hardest:.0} N against {by_hand:.0}");
        assert!((hardest / by_hand - 1.0).abs() < 0.06, "{hardest} against {by_hand}");
        // It hangs on what is out.
        mooring.paid = Meters::new(5.0);
        let holds = (0..240).fold(mooring.step(over, dt), |_, _| mooring.step(over, dt));
        let weighs = 25.0 * SUNK * GRAVITY + 5.0 * SMALL.weighs();
        assert!((holds.force.length() / weighs - 1.0).abs() < 1e-3 && mooring.aweigh(), "{holds:?} {weighs}");
        assert!((over - mooring.anchor).length() < 5.0 + 1e-6);
        mooring.paid = Meters::new(12.0);
        for _ in 0..240 * 6 {
            let _ = mooring.step(over, dt);
        }
        assert!(!mooring.aweigh() && (mooring.anchor.y + 8.0).abs() < 1e-9 && mooring.dug == 0.0, "{mooring:?}");
    }
}
