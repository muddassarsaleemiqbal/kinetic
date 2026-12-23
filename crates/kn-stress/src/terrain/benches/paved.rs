//! Bench 18: a concrete yard broken up at a work site (`terrain.md` §10.2, question 4): the digger with the breaker takes two bays of it apart, and beside it
//! the one with the grapple lays the plates of a third in a row.

use kn_couple_terrain::Boulders;
use kn_math::DVec3;
use kn_physics::{Pose, Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_units::Pascals;

use super::super::{Site, trench};
use crate::machines::digger::{self, Cabs};

/// The slabs' number in the terrain's commits: no tool's.
const ID: u32 = 900;
/// The lines the two diggers stand on, m, and their numbers.
const LINES: [f64; 2] = [0.0, 16.0];
const PECKER: u32 = 5;
const GRABBER: u32 = 6;
/// Where the grapple's row begins, off its line, m.
const ROW: DVec3 = DVec3::new(3.0, 0.0, -6.0);
/// Yard concrete, C30, 200 mm thick; a bay's half sides, and where the two lie from the breaker's line, m.
const HOLDS: Pascals = Pascals::new(30e6);
const THICK: f64 = 0.2;
const BAY: DVec3 = DVec3::new(1.5, 0.5 * THICK, 1.2);
const BAYS: [[f64; 2]; 2] = [[1.0, 4.2], [1.0, -4.2]];
/// The plates of the third bay: half their sides, and where they lie from the grapple's line, m.
const PLATE: DVec3 = DVec3::new(0.45, 0.5 * THICK, 0.45);
const PLATES: [[f64; 2]; 4] = [[0.2, 3.4], [1.2, 3.4], [0.2, 4.4], [1.2, 4.4]];

/// Where it is seen from, what is looked at, m, and how much of the ground is drawn, m across.
pub(super) const LOOKS: ([DVec3; 2], f64) = ([DVec3::new(-13.0, 9.0, 9.0), DVec3::new(3.5, 0.5, 7.5)], 56.0);

/// Lays the breaker's bays about `line`.
fn bays(world: &mut World, slabs: &mut Boulders, line: f64) {
    for [x, z] in BAYS {
        let _ = slabs.pave(world, BAY, Pose::at(DVec3::new(x, BAY.y, line + z)), HOLDS);
    }
}

/// The bench, and the cabs of its two diggers. `None` for a part refused.
pub(super) fn bench() -> Option<(Site, Cabs)> {
    let map = trench::ground();
    let mut world = World::new(Settings::default());
    let mut slabs = Boulders::new(ID, 11, Vec::new());
    let [breaks, grips] = LINES;
    bays(&mut world, &mut slabs, breaks);
    for [x, z] in PLATES {
        let _ = slabs.pave(&mut world, PLATE, Pose::at(DVec3::new(x, PLATE.y, grips + z)), HOLDS);
    }
    let (pecker, one) = digger::pecker(&mut world, &map, (PECKER, breaks))?;
    let (grabber, two) = digger::grabber(&mut world, &map, (GRABBER, grips), ROW + DVec3::Z * grips)?;
    let site = Site::new(world, Terrain::new(map), Weather::default(), vec![pecker, grabber]).stony(slabs);
    Some((site, one.with(two)))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The digger with the breaker alone on its two bays of 3 × 2.4 m. The crack must come 1.2 m to the long edges, which takes 1,299 kN on the point, 90 mm down and
    /// 38.5 kJ: 17 blows of the 3 kJ that its sheet gives, a fifth of each lost. He goes on to the halves, each on a crack
    /// of its own, and all the concrete is there yet.
    #[test]
    fn a_breaker_takes_a_yard_apart() {
        let map = trench::ground();
        let mut world = World::new(Settings::default());
        let mut slabs = Boulders::new(ID, 11, Vec::new());
        bays(&mut world, &mut slabs, 0.0);
        let (pecker, cabs) = digger::pecker(&mut world, &map, (PECKER, 0.0)).unwrap();
        let mut site = Site::new(world, Terrain::new(map), Weather::default(), vec![pecker]).stony(slabs);
        let volume = |site: &Site| -> f64 {
            let stones = site.boulders().unwrap();
            stones.standing(&site.world).map(|(_, size, _)| size.value().powi(3)).sum()
        };
        let count = |site: &Site| site.boulders().unwrap().bodies().count();
        let (whole, mut first, mut tilt) = (volume(&site), None, 0.0_f64);
        for frame in 0..60 * 30 {
            let _ = site.frame();
            tilt = tilt.max(cabs.readings()[0].tilt);
            if first.is_none() && count(&site) > 2 {
                first = Some((frame, cabs.readings()[0].breaker.unwrap()));
            }
            if frame % 300 == 0 {
                println!("{:4.1} s: {} pieces, {}", f64::from(frame) / 60.0, count(&site), site.describe()[0]);
            }
        }
        let (_, energy, blows) = first.unwrap().1;
        println!("{first:?}, tilt {tilt}");
        let hand = 38.5e3 / (0.8 * energy);
        assert!((f64::from(u32::try_from(blows).unwrap()) - hand).abs() < 2.5, "{blows} blows for {hand}");
        assert!(count(&site) >= 5 && (volume(&site) - whole).abs() < 1e-9 && site.world.faults() == 0 && tilt < 0.06);
    }
}
