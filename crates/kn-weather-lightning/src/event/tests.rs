//! A strike is the same event every time its key comes round, and lands on the mast that its rolling sphere touches.

use kn_units::Meters;

use super::{Point, Source, strike};
use crate::attach::{Target, TargetKind};

fn source(seed: u64) -> Source {
    let centre = Point { east: Meters::new(500.0), north: Meters::new(500.0), height: Meters::new(1500.0) };
    Source { seed, step: 240, cell: 2, centre, radius: Meters::new(20.0) }
}

#[test]
fn strikes_replay_alike_and_find_the_mast() {
    let mast = Target {
        id: 7,
        kind: TargetKind::Mast,
        east: Meters::new(500.0),
        north: Meters::new(500.0),
        top: Meters::new(160.0),
    };
    let flat = |_: Meters, _: Meters| Meters::new(100.0);
    let first = strike(&source(11), 0, &[mast], flat);
    assert_eq!(first, strike(&source(11), 0, &[mast], flat));
    assert_ne!(first.channel_seed, strike(&source(12), 0, &[mast], flat).channel_seed);
    // Strokes come down within 20 m east and north of a mast standing 60 m over the ground, at most 28.28 m away.
    // The weakest stroke, 5 kA, has r_s = 28.47 m, so its sphere touches the top with its centre at least
    // √(28.47² − 28.28²) = 3.3 m above it, 63.3 m over the ground, before it could touch the ground at 28.47 m.
    assert_eq!(first.target, Some((TargetKind::Mast, 7)));
    assert!((first.landed.height.value() - 160.0).abs() < 1e-12);
}
