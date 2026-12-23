//! The mower in a first cut of grass, on the right stub and the wrong one, and over stones.

use super::*;

/// One with its PTO up to speed, going at `kmh`'s gear for `metres`.
fn mown(slow: bool, gear: usize, seconds: f64) -> Mowing {
    let mut m = Mowing::new(slow).unwrap();
    m.toggle();
    m.run(10.0);
    m.shift(gear);
    m.run(seconds);
    m
}

/// At 12 km/h it takes some 40 kW, as the catalogue has it, and leaves nothing but what it grazes: its swath weighs 2.5 kg for each square metre. At 20 each knife has to take 56 mm and
/// is 48 long: a seventh stands, in strips. On the 540 rpm stub it leaves more than a fifth at 12.
#[test]
fn it_mows_clean_at_twelve_and_leaves_strips_when_the_bite_is_too_deep() {
    let clean = mown(false, 3, 6.0);
    let (r, gone) = (clean.reading(), clean.field().0);
    println!("{r:.2?} {gone:.1} m");
    let takes: f64 = r.takes.iter().sum();
    assert!((33.0..47.0).contains(&takes) && r.left < 0.01, "{takes} {}", r.left);
    assert!((78.0..92.0).contains(&r.discs.1) && (11.0..13.0).contains(&r.ahead));
    assert!((r.mown.1 / (2.5 * 3.2 * gone) - 1.0).abs() < 0.02, "{} kg in {gone}", r.mown.1);
    let quick = mown(false, 5, 6.0).reading();
    println!("{quick:?}");
    // The bite goes by the gears alone, however the engine lugs.
    let bite = 20.0 / 3.6 / (2.0 * 1000.0 * 3.0 / 60.0);
    assert!((quick.left - (1.0 - 0.048 / bite)).abs() < 0.01, "{}", quick.left);
    let wrong = mown(true, 3, 6.0).reading();
    println!("{wrong:?}");
    let bite = 12.0 / 3.6 / (2.0 * 540.0 * 3.0 / 60.0);
    assert!((wrong.left - (1.0 - 0.048 / bite)).abs() < 0.02 && (40.0..50.0).contains(&wrong.discs.1));
}

/// A stone of 6 cm takes a knife off the third disc, which shakes the bar with 2.6 kN and leaves a strip; one of 10 cm shears the sixth's hub, and the grass before it stands. The rest mow on, and new
/// parts put it right.
#[test]
fn stones_cost_it_knives_and_hubs() {
    let mut m = mown(false, 3, 3.0);
    m.lay(2, Meters::new(0.06));
    m.lay(5, Meters::new(0.10));
    m.run(3.0);
    let r = m.reading();
    println!("{r:?} {:?}", m.bar().discs());
    assert_eq!((m.bar().discs()[2].lost, m.bar().discs()[5].sheared), (1, true));
    assert!((2.2..3.2).contains(&r.shakes), "{}", r.shakes);
    let (_, rows) = m.field();
    let row = &rows[rows.len() - 3];
    println!("{row:.2?}");
    assert!(row[5] > 0.99 && (0.2..0.4).contains(&row[2]) && row[0] < 0.01);
    assert!((78.0..92.0).contains(&r.discs.1));
    m.mend();
    m.run(3.0);
    assert!(m.reading().left < 0.01 && m.reading().shakes <= 0.0);
}
