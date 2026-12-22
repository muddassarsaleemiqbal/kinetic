//! The worn yard does what its panel says it will.

use super::{Worn, WornYard};

fn run(yard: &mut WornYard, seconds: u32) -> Worn {
    for _ in 0..60 * seconds {
        yard.frame();
    }
    yard.reading()
}

/// Of each pair the sound one goes on and the worn one gives out: the ram sinks to its foot; the flywheel's bearing seizes
/// within twenty seconds, and with 400 N·m on its 9 kg·m² the wheel stands 3.5 s after; and the bare bar holds four years on
/// the coast and has broken after five. Serviced, all six hold.
#[test]
fn the_worn_one_of_each_pair_gives_out() {
    let mut yard = WornYard::new(false).unwrap();
    let r = run(&mut yard, 10);
    let sunk = r.rams[0].0 - r.rams[1].0;
    assert!((360.0..375.0).contains(&sunk), "{sunk} mm in ten seconds");
    assert!(!r.wheels[1].2 && r.wheels[1].0 > 1490.0, "{r:?}");
    let r = run(&mut yard, 16);
    assert!(r.rams[0].0 > 897.0 && r.rams[1].0 < 1.0, "{r:?}");
    assert!(r.wheels[0].0 > 1490.0 && r.wheels[1].2 && r.wheels[1].0.abs() < 1e-6, "{r:?}");
    for year in 1..=5 {
        yard.skip_year();
        let r = run(&mut yard, 1);
        assert_eq!((r.bars[0].2, r.bars[1].2), (false, year == 5), "after {year} years: {r:?}");
    }
    let mut new = WornYard::new(true).unwrap();
    run(&mut new, 20);
    (0..5).for_each(|_| new.skip_year());
    let r = run(&mut new, 1);
    assert!(r.rams[1].0 > 897.0 && !r.wheels[1].2 && !r.bars[1].2, "{r:?}");
}
