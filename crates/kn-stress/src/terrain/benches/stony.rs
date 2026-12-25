//! Bench 8: T1's excavator digging its trench through clay with boulders in it, and beside it two diggers at the ones too big for a bucket: one with a
//! hydraulic breaker, one with a grapple; a row of stumps whose roots cross the trench; and a
//! spruce that a winch pulls over with the soil on its roots (`terrain.md` §3.9).

use kn_couple_terrain::{Boulders, Rooted, Stones};
use kn_math::{DQuat, DVec3};
use kn_physics::{Pose, World};
use kn_terrain_soil::SoilKind;
use kn_units::Meters;

use super::super::{Site, trench};
use super::pulled::Pulled;
use super::stumps;
use crate::machines::digger::{self, Cabs};

/// The stones' number in the terrain's commits: no tool's.
const ID: u32 = 900;

/// The lines the digger with the breaker and the one with the grapple stand on, m, and their numbers.
const LINES: [f64; 2] = [14.0, 32.0];
const PECKER: u32 = 5;
const GRABBER: u32 = 6;
/// Where the spruce that is pulled over stands, m.
const TREE: DVec3 = DVec3::new(-10.0, 0.0, -12.0);
/// Where the grapple's row begins, off its line, m.
const ROW: DVec3 = DVec3::new(3.0, 0.0, -6.0);
/// The big stones about each: where each lies along the trench and off that line, its half extents, m, and how it is turned, rad.
const BIG: [([f64; 2], DVec3, f64); 3] = [
    ([0.2, 1.6], DVec3::new(0.40, 0.30, 0.35), 0.3),
    ([1.2, -3.6], DVec3::new(0.50, 0.35, 0.40), -0.5),
    ([2.6, 5.2], DVec3::new(0.30, 0.25, 0.30), 0.9),
];

/// The big stones about the line `line`, laid on level ground.
fn lay(world: &mut World, stones: &mut Boulders, line: f64) {
    for ([x, z], half, turn) in BIG {
        let pose = Pose::new(DVec3::new(x, half.y, line + z), DQuat::from_rotation_y(turn));
        let _ = stones.lay(world, half, pose);
    }
}

/// The bench, three hundredths of the clay's volume in stones of 0.25 to 0.6 m; and the cabs of the breaker's digger and the grapple's.
pub(super) fn bench() -> (Site, Option<Cabs>) {
    let till = Stones { share: 0.03, sizes: [Meters::new(0.25), Meters::new(0.6)] };
    let mut stones = Boulders::new(ID, 11, vec![(SoilKind::Clay, till)]);
    let mut cabs = None;
    let mut roots = Rooted::default();
    let site = trench::scene_with(1, |world, map| {
        roots = stumps::stand(world);
        let [breaks, grips] = LINES;
        lay(world, &mut stones, breaks);
        lay(world, &mut stones, grips);
        let (pecker, one) = digger::pecker(world, map, (PECKER, breaks))?;
        let row = ROW + DVec3::Z * grips;
        let (grabber, two) = digger::grabber(world, map, (GRABBER, grips), row)?;
        cabs = Some(one.with(two));
        Some(vec![pecker, grabber, Box::new(Pulled::new(TREE))])
    });
    (site.stony(stones).with_roots(roots), cabs)
}

#[cfg(test)]
mod tests {
    use kn_physics::Settings;
    use kn_terrain::{Terrain, Weather};
    use kn_terrain_world::CellPos;

    use super::*;

    /// A spade over the shallowest stone near by turns it up: it lies in its bed, every tick of soil is where it should be,
    /// and the bench goes on from its save bit for bit. (The excavator meets its first after forty seconds.)
    #[test]
    fn a_spade_turns_up_a_stone_and_the_bench_goes_on_from_its_save() {
        let mut site = bench().0;
        let (lo, hi) = (DVec3::new(4.0, -1.5, -8.0), DVec3::new(20.0, 0.0, -3.0));
        let stones = site.boulders().unwrap().latent(site.terrain().world(), lo, hi);
        let stone = stones.iter().max_by(|a, b| a.span()[1].total_cmp(&b.span()[1])).unwrap();
        let at = stone.pose.position;
        let cell = CellPos::under(Meters::new(at.x), Meters::new(at.z));
        // After those laid about the two diggers, whose breaker has not come to its first yet.
        let found = |site: &Site| site.boulders().unwrap().bodies().nth(2 * BIG.len());
        for _ in 0..300 {
            if found(&site).is_none() {
                site.dig(cell);
            }
            let _ = site.frame();
            assert!(site.balanced());
        }
        let lies = site.world.pose(found(&site).unwrap()).unwrap().position;
        assert!((lies - at).length() < 1e-3 && site.world.faults() == 0, "{lies} m, its bed {at}");
        let mut twin = bench().0;
        twin.load(&site.save().unwrap()).unwrap();
        for _ in 0..10 {
            let _ = (site.frame(), twin.frame());
        }
        assert_eq!(site.hash(), twin.hash());
    }

    /// The digger with the breaker alone on its three stones goes to the nearest, 0.70 m through. Bond's law asks 74.6 kJ to halve it; at the 187 bar he leans on
    /// it with, the breaker's sheet gives 3.0 kJ a blow, so 25 blows. Then he goes on to a half. The machine keeps its tracks on the ground.
    #[test]
    fn a_breaker_halves_a_stone_in_bonds_blows() {
        let map = trench::ground();
        let mut world = World::new(Settings::default());
        let mut stones = Boulders::new(ID, 11, Vec::new());
        lay(&mut world, &mut stones, 0.0);
        let (pecker, cabs) = digger::pecker(&mut world, &map, (PECKER, 0.0)).unwrap();
        let mut site = Site::new(world, Terrain::new(map), Weather::default(), vec![pecker]).stony(stones);
        let struck = |cabs: &Cabs| cabs.readings()[0].breaker.unwrap();
        let count = |site: &Site| site.boulders().unwrap().bodies().count();
        let (mut tilt, mut energy, mut last, mut blows) = (0.0_f64, 0.0_f64, 0, [0; 2]);
        for _ in 0..60 * 24 {
            if count(&site) >= 5 {
                break;
            }
            let _ = site.frame();
            tilt = tilt.max(cabs.readings()[0].tilt);
            let (_, given, struck) = struck(&cabs);
            energy += given * f64::from(u32::try_from(struck - last).unwrap());
            last = struck;
            if let Some(n) = blows.get_mut(count(&site) - 3) {
                *n = struck;
            }
        }
        let energy = energy / f64::from(u32::try_from(last).unwrap());
        println!("{energy} J a blow, {blows:?} blows, tilt {tilt}: {}", site.describe()[0]);
        assert!(site.world.faults() == 0 && tilt < 0.05 && count(&site) >= 5);
        let hand = 74.6e3 / energy;
        assert!((2.7e3..3.3e3).contains(&energy) && (f64::from(u32::try_from(blows[0]).unwrap()) - hand).abs() < 2.0);
    }

    /// The digger with the grapple alone with the 0.89 t stone. Held at the lips by the ram's 140 kN over arms of 0.25 and 0.85 m, some 40 kN a side, steel's
    /// 0.6 on rock could carry five times that: it goes up over a metre with the jaws, hardly turns or slips in them, and stands on the ground in its place.
    #[test]
    fn a_grapple_carries_a_stone_by_its_grip() {
        let map = trench::ground();
        let mut world = World::new(Settings::default());
        let mut stones = Boulders::new(ID, 11, Vec::new());
        let ([x, z], half, turn) = BIG[0];
        let from = Pose::new(DVec3::new(x, half.y, z), DQuat::from_rotation_y(turn));
        let stone = stones.lay(&mut world, half, from).unwrap();
        let (grabber, cabs) = digger::grabber(&mut world, &map, (GRABBER, 0.0), ROW).unwrap();
        let mut site = Site::new(world, Terrain::new(map), Weather::default(), vec![grabber]).stony(stones);
        let (mut high, mut tilt) = (0.0_f64, 0.0_f64);
        let mut frames = 0;
        while !site.describe()[0].starts_with("Leaves") && frames < 60 * 30 {
            let _ = site.frame();
            high = high.max(site.world.pose(stone).unwrap().position.y);
            tilt = tilt.max(cabs.readings()[0].tilt);
            frames += 1;
        }
        let lies = site.world.pose(stone).unwrap();
        println!("up to {high:.2} m, then at {:.2} after {frames} frames; leaning {tilt:.3} rad", lies.position);
        assert!(high > 1.0 && tilt < 0.05 && site.world.faults() == 0);
        assert!((lies.position - ROW.with_y(half.y)).length() < 0.2 && (lies.rotation * DVec3::Y).y > 0.999);
    }
}
