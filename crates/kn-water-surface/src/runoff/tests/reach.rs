//! Rows that take the short steps by themselves (`reach.rs`) beside the whole window taking them.

use super::*;

/// Cells along x and z: thin water over all of it, and a trench across the middle.
const SIZE: [usize; 2] = [40, 160];

/// Rock at `bed`, as rough as bare soil.
fn rock<'a>(bed: &'a [f64]) -> Ground<'a> {
    Ground { heights: bed, soils: &|_, _| None, films: true, least: 0.0, kinds: &ROCK, roughness: 0.03, rain: &[] }
}

/// A trench 1.5 m deep in rows 70 to 90 of ground that falls by `slope` along z.
fn trench(slope: f64) -> Vec<f64> {
    heights(SIZE, |_, z| 5.0 - slope * z - if (70.0..90.0).contains(&(z / CELL)) { 1.5 } else { 0.0 })
}

/// A lake over the trench and the shallows round it, some of its soil still in it, stays still where the parts meet.
#[test]
fn a_still_lake_stays_still_across_the_parts() {
    let bed = trench(0.0);
    let mut w = Runoff::new(SIZE, CELL, TICK, WALLS);
    for (i, z) in bed.iter().enumerate() {
        w.set_water(i, nm(5.04 - z));
    }
    let before = w.clone();
    for _ in 0..60 {
        let _ = w.tick(&rock(&bed));
    }
    for i in 0..bed.len() {
        assert!(w.water(i).abs_diff(before.water(i)) <= 2, "cell {i}: {} from {}", w.water(i), before.water(i));
        assert!(w.velocity(i).iter().all(|v| v.abs() < 1e-6));
    }
    assert_eq!(w.volume(), before.volume());
}

/// Water 4 cm deep runs down a 2 % slope, laden, into the trench, which sloshes from side to side, and over its far lip: with
/// the trench's rows alone on the short steps every cell's depth over four seconds is on average within 0.02 mm, and
/// at worst within 0.2, of what the whole window on them gives; and no nanometre and no grain is made or lost.
#[test]
fn a_sloshing_trench_steps_by_itself() {
    let bed = trench(0.02);
    let laden = |apart: bool| {
        let mut w = Runoff::new(SIZE, CELL, TICK, [[Edge::Wall; 2], [Edge::Wall, Edge::Open]]);
        for (i, z) in bed.iter().enumerate() {
            let (x, down) = (real(i % SIZE[0]) * CELL, real(i / SIZE[0]) * CELL);
            let deep = (5.0 - 0.02 * down - z) + 0.04;
            w.set_water(i, nm(if deep > 1.0 { deep - 0.2 + 0.05 * (x - 2.5) } else { deep }));
            w.load[i] = [1_000; KINDS];
        }
        let (water, soil) = (w.volume(), w.carried());
        let mut depths = Vec::new();
        for tick in 0..120 {
            let laid = w.ticked(&rock(&bed), apart);
            assert!(laid.is_empty());
            if tick % 10 == 9 {
                depths.extend((0..bed.len()).map(|i| f64::from(w.water(i)) / 1e9));
            }
        }
        let gone = w.left().soil;
        assert_eq!(w.volume() + w.left().water, water);
        assert_eq!(core::array::from_fn(|k| w.carried()[k] + gone[k]), soil);
        depths
    };
    let (apart, whole) = rayon::join(|| laden(true), || laden(false));
    assert_ne!(apart, whole, "the trench never stepped by itself");
    let off: Vec<f64> = apart.iter().zip(&whole).map(|(a, b)| (a - b).abs()).collect();
    let (mean, most) = (off.iter().sum::<f64>() / real(off.len()), off.iter().copied().fold(0.0, f64::max));
    println!("{:.4} mm on average, {:.2} at worst", mean * 1e3, most * 1e3);
    assert!(mean < 2e-5 && most < 2e-4, "{mean} m on average, {most} at worst");
}
