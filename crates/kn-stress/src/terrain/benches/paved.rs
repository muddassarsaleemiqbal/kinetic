//! Bench 18: a concrete yard broken up at a work site (`terrain.md` §10.2, question 4): the digger with the breaker takes two bays of it apart, and beside it
//! the one with the grapple lays the plates of a third in a row.

use kn_couple_terrain::Boulders;
use kn_math::DVec3;
use kn_physics::{Pose, Settings, World};
use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_world::{CellPos, UNIT};
use kn_units::{Meters, Pascals, Seconds};

use super::super::hauler::ROLLED;
use super::super::tillage::press_grounds;
use super::super::{Site, trench};
use crate::machines::digger::{self, Cabs};
use crate::machines::loader::{self, Loader, Shuttle, Worker, yard};
use crate::weather::scenario::whole;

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
/// A yard's bays, from joint to joint along and across, and how wide a joint is, m.
const PITCH: [f64; 2] = [3.0, 2.5];
const JOINT: f64 = 0.01;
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

/// Lays a yard of `[along, across]` bays in the ground from its corner `[x, z]`, their tops level with it.
fn flush(
    world: &mut World,
    terrain: &mut Terrain,
    slabs: &mut Boulders,
    ([x, z], [along, across]): ([f64; 2], [u32; 2]),
) {
    let at = |v: f64| CellPos::under(Meters::new(v), Meters::new(0.0)).x;
    let [long, wide] = PITCH;
    let units = i32::try_from(whole(THICK / UNIT.value())).map_or(0, |n| -n);
    let mut out = Vec::new();
    for cz in at(z)..at(z + wide * f64::from(across)) {
        for cx in at(x)..at(x + long * f64::from(along)) {
            let sub = u32::try_from(out.len()).unwrap_or(u32::MAX);
            out.push(Commit { body: 0, sub, edit: Edit::Bank { cell: CellPos::new(cx, cz), units } });
        }
    }
    let _ = terrain.step(out, &Weather::default(), Seconds::new(1.0 / 240.0));
    let half = DVec3::new(0.5 * (long - JOINT), 0.5 * THICK, 0.5 * (wide - JOINT));
    for k in 0..along * across {
        let (i, j) = (f64::from(k % along), f64::from(k / along));
        let middle = DVec3::new(x + long * (i + 0.5), -0.5 * THICK, z + wide * (j + 0.5));
        let _ = slabs.pave(world, half, Pose::at(middle), HOLDS);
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

/// Where the yard that a loader goes over begins and ends, m along, and how many bays it is; and the ends of the loader's way.
const ENDS: [f64; 2] = [4.0, 16.0];
const YARD: [u32; 2] = [4, 3];
const WAY: [f64; 2] = [-1.0, 21.0];

/// Where that is seen from, and what is looked at, m, and how much of the ground is drawn, m across.
pub(super) const OVER: ([DVec3; 2], f64) = ([DVec3::new(2.0, 6.0, 15.0), DVec3::new(9.5, 0.3, 0.0)], 56.0);

/// Bench 20: a 16 t loader that goes back and forth over a yard of concrete lying flush in rolled gravel, and its cab. `None` for a part refused.
pub(super) fn crossed() -> Option<(Site, loader::Cabs)> {
    let mut world = World::new(Settings::default());
    let mut terrain = Terrain::new(yard::floor());
    press_grounds(&mut terrain, &[([WAY[0] - 5.0, WAY[1] + 2.0], [-6.0, 6.0])], ROLLED);
    let mut slabs = Boulders::new(ID, 11, Vec::new());
    let [_, across] = YARD;
    flush(&mut world, &mut terrain, &mut slabs, ([ENDS[0], -0.5 * PITCH[1] * f64::from(across)], YARD));
    let loader = Worker::new(Loader::new(&mut world, (1, Pose::default()), -0.5)?, &world);
    let loader = loader.shuttling(Shuttle::new(WAY, 0.0));
    let cabs = loader::Cabs::of([&loader]);
    let site = Site::new(world, terrain, Weather::default(), vec![Box::new(loader)]).stony(slabs).carted();
    Some((site, cabs))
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

    /// The loader drives off the gravel onto the yard, over it and off again, and comes back. On the concrete its tyres stand on the slabs: it goes level, its wheels' middles 0.81 m up but for what the tyres
    /// give, and the slabs, which carry it, do not sink a millimetre. A save goes on bit for bit.
    #[test]
    fn a_loader_drives_over_a_yard() {
        let (mut site, cabs) = crossed().unwrap();
        let wheels = cabs.bodies().next().unwrap().0.wheels;
        let on = |x: f64| x > ENDS[0] + 0.5 && x < ENDS[1] - 0.5;
        let (mut there, mut lowest, mut sunk, mut back) = ([f64::MAX, f64::MIN], f64::MAX, 0.0_f64, false);
        for _ in 0..60 * 20 {
            let _ = site.frame();
            let at = wheels.map(|w| site.world.pose(w).unwrap().position);
            let r = cabs.readings()[0];
            if at.iter().all(|p| on(p.x)) {
                there = at.iter().fold(there, |[lo, hi], p| [lo.min(p.y), hi.max(p.y)]);
                back |= r.speed < -1.0;
            }
            lowest = at.iter().map(|p| p.y).fold(lowest, f64::min);
            let slabs = site.boulders().unwrap().slabs();
            sunk = slabs.map(|b| site.world.pose(b).unwrap().position.y).fold(sunk, |s, y| s.max(-0.5 * THICK - y));
        }
        println!("on the yard {there:.3?} m, lowest off it {lowest:.3}, slabs sunk {:.2} mm, back {back}", 1e3 * sunk);
        // The window is 0.81 m less the tyres' squash and more their bounce. It is wide because the drive over the
        // slabs' edges is chaotic: a newton metre or two through the gearbox moves where each tyre meets each edge,
        // and the bounce with it (`docs/decisions.md` §1523). What the bench is for is that it rides the slabs at all,
        // that they do not sink, and that it comes back.
        assert!(there[0] > 0.71 && there[1] < 0.85 && sunk < 1e-3 && back);
        // In the gravel beside it they go at least 40 mm deeper than they ever do on the slabs.
        assert!(lowest < there[0] - 0.04, "{lowest}");
        assert!(site.world.faults() == 0 && site.balanced());
        let kept = crate::save::go_on(crossed().unwrap().0, crossed().unwrap().0, 6, 6).unwrap();
        assert_eq!(kept.after[0], kept.after[1]);
    }
}
