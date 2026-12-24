//! The roller over a lift of loose loam.

use kn_physics::Settings;
use kn_terrain_soil::Proctor;
use kn_terrain_world::{MacroMap, Strata};

use super::super::tillage;
use super::*;

/// Loam near its optimum water that has carried trucks, and on it a lift 0.3 m thick of the same laid loose from 7.5 to 20 m
/// along, run out to nothing over 2 m at its near end.
fn site(shakes: f64) -> (World, Terrain, Roller) {
    let mut world = World::new(Settings::default());
    let mut terrain = Terrain::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 75_000)])).with_moisture(90));
    tillage::press_grounds(&mut terrain, &[([0.0, 25.0], [0.0, 5.0])], 400e3);
    let laid = lift(&mut terrain, ([7.5, 20.0], 2.0), (2.5, 5.0), 0.3);
    assert!(laid.total() > 0);
    let works = Rolling { shakes, ..Rolling::default() };
    let roller = Roller::new(&mut world, 1, works, (2.5, [5.0, 15.0]), 0.0).unwrap();
    (world, terrain, roller)
}

/// Its passes over the lift until it has begun the one after the `last`: the density at the lift's middle, over Proctor's
/// greatest, and how thick it stands, m, as means along 3.5 m of it.
fn passes(shakes: f64, last: usize) -> Vec<(f64, f64)> {
    let greatest = Proctor::of(SoilKind::Loam).unwrap().greatest().value();
    let (mut world, mut terrain, mut r) = site(shakes);
    let (mut out, mut off, mut highest) = (Vec::new(), 0.0_f64, 0.0_f64);
    for _ in 0..240 * 16 * last {
        r.prepare(&mut world, terrain.world());
        world.step();
        let mut done = Vec::new();
        r.commits(&mut world, terrain.world(), &mut done);
        let _ = terrain.step(done, &Weather::default(), Seconds::new(1.0 / 240.0));
        let rear = world.pose(r.rear).unwrap().position;
        (off, highest) = (off.max((rear.z - 2.5).abs()), highest.max(rear.y));
        if r.reading().passes > u32::try_from(out.len() + 1).unwrap() {
            // Over eight places, for one cell where a pass bounced is packed as by two more.
            let read =
                [10.5, 11.0, 11.5, 12.0, 12.5, 13.0, 13.5, 14.0].map(|x| packed(terrain.world(), [x, 2.5]).unwrap());
            let (density, thick) = read.iter().fold((0.0, 0.0), |s, p| (s.0 + p.0 / 8.0, s.1 + p.1 / 8.0));
            out.push((density / greatest, thick));
        }
        if out.len() == last {
            break;
        }
    }
    eprintln!("{shakes} Hz: {out:.3?}, off its lane by {off:.3} m, its rear up to {highest:.2} m; {}", r.describe());
    assert_eq!(out.len(), last);
    // It goes up its own packed ramp and down again within 30 cm of its lane (started a millimetre or two further on it strays
    // by anything from nothing to 26 cm), and nothing throws it: its rear stands 1.14 m high on the
    // bed and 0.22 m more on the lift.
    assert!(off < 0.3 && highest < 1.45, "{off} m off, {highest} m high");
    out
}

/// Shaken at 30 Hz the drum packs a loose lift 0.3 m thick to nine tenths of Proctor's greatest density and more, a little with every
/// pass after the first, and down to under three quarters of its height; and more in one pass than it does by its weight alone in two
/// (Das, *Principles of Geotechnical Engineering*, 7th ed., 2010, §6.7: a 12 t class roller takes a lift this thick to 90 to 95 %).
#[test]
fn a_shaken_drum_packs_a_lift_that_its_weight_alone_does_not() {
    let shaken = passes(30.0, 4);
    assert!(shaken.windows(2).all(|w| w[1].0 >= w[0].0), "{shaken:?}");
    assert!(shaken[0].0 > 0.87 && shaken[3].0 > 0.9 && shaken[3].0 < 1.0, "{shaken:?}");
    assert!(shaken[3].1 < 0.225, "{shaken:?}");
}

#[test]
fn rolled_by_its_weight_alone_a_lift_stays_looser() {
    let still = passes(0.0, 2);
    assert!(still[1].0 < 0.885 && still[1].0 > 0.8, "{still:?}");
}
