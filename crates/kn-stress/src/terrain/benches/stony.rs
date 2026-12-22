//! Bench 8: T1's excavator digging its trench through clay with boulders in it (`terrain.md` §3.9).

use kn_couple_terrain::{Boulders, Stones};
use kn_terrain_soil::SoilKind;
use kn_units::Meters;

use super::super::{Site, trench};

/// The stones' number in the terrain's commits: no tool's.
const ID: u32 = 900;

/// The bench: three hundredths of the clay's volume in stones of 0.25 to 0.6 m.
pub(super) fn bench() -> Site {
    let till = Stones { share: 0.03, sizes: [Meters::new(0.25), Meters::new(0.6)] };
    trench::scene(1).stony(Boulders::new(ID, 11, vec![(SoilKind::Clay, till)]))
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_terrain_world::CellPos;

    use super::*;

    /// A spade over the shallowest stone near by turns it up: it lies in its bed, every tick of soil is where it should be,
    /// and the bench goes on from its save bit for bit. (The excavator meets its first after forty seconds.)
    #[test]
    fn a_spade_turns_up_a_stone_and_the_bench_goes_on_from_its_save() {
        let mut site = bench();
        let (lo, hi) = (DVec3::new(4.0, -1.5, -8.0), DVec3::new(20.0, 0.0, -3.0));
        let stones = site.boulders().unwrap().latent(site.terrain().world(), lo, hi);
        let stone = stones.iter().max_by(|a, b| a.span()[1].total_cmp(&b.span()[1])).unwrap();
        let at = stone.pose.position;
        let cell = CellPos::under(Meters::new(at.x), Meters::new(at.z));
        let found = |site: &Site| site.boulders().unwrap().bodies().next();
        for _ in 0..300 {
            if found(&site).is_none() {
                site.dig(cell);
            }
            let _ = site.frame();
            assert!(site.balanced());
        }
        let lies = site.world.pose(found(&site).unwrap()).unwrap().position;
        assert!((lies - at).length() < 1e-3 && site.world.faults() == 0, "{lies} m, its bed {at}");
        let mut twin = bench();
        twin.load(&site.save().unwrap()).unwrap();
        for _ in 0..10 {
            let _ = (site.frame(), twin.frame());
        }
        assert_eq!(site.hash(), twin.hash());
    }
}
