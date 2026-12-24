//! Bench 15 (decisions §1051 to §1056): a 16 t wheel loader on a rolled gravel yard, taking a stockpile of gravel away bucket by bucket and
//! tipping it on a heap beside; its driver loads on the Y that loaders work in, or a person has its wheel, its levers and its pedals.

use std::sync::Arc;

use kn_math::DVec3;
use kn_physics::{Pose, Settings, World};
use kn_terrain::{Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::Kelvin;

use super::super::quarry::Quarry;
use super::super::tillage::press_grounds;
use super::super::{Machine, Site};
use crate::machines::loader::{Cabs, Loader, Truck, Worker, yard};
use crate::traction::hauler::{Hauler, LOAD, Road, Rounds};

/// Where its front axle stands at first, m along, and how its arms are held, rad.
const STANDS: f64 = -1.0;
const HELD: f64 = -0.6;

/// From behind the Y's foot, between the pile and the tip: where it is seen from, what is looked at, and how much of the ground is drawn, m across.
pub(super) const LOOKS: ([DVec3; 2], f64) = ([DVec3::new(-13.0, 8.0, 12.0), DVec3::new(0.0, 0.5, -1.5)], 46.0);

/// The truck's road beside the yard: its near side 7.8 m from the middle of the pile, so far that the loader's bucket comes over it; its straights'
/// ends; its half circles, 11 m and 2.6 m more each round, which puts each heap 5.2 m beside the last; and where the body's middle stands across the
/// loader's way, and its front axle to tip, m.
const ROAD: Road = Road { near: -10.3, ends: [-14.0, 14.0], radius: (11.0, 2.6), stops: [-3.486, 9.0] };
/// The load it goes with: with half a bucket more than this it has its 22 t.
const ENOUGH: f64 = LOAD - 2_100.0;
/// What of the ground its road goes over trucks have been over before, m along and across, and what their lugs have pressed it with, Pa: a tyre's half
/// a megapascal on the 0.45 of its tread that they stand on.
const ROLLED_TOO: ([f64; 2], [f64; 2]) = ([-34.0, 34.0], [-46.0, -6.5]);
const TRAVELLED: f64 = 1.2e6;
/// Where the two are seen from, over the truck's road.
pub(super) const QUARRY: ([DVec3; 2], f64) = ([DVec3::new(-19.0, 9.0, 8.0), DVec3::new(-1.0, 0.8, -7.0)], 84.0);

/// The bench with a hauler, which has `soil` in it already, for the loader to load, and the cab of the loader. `None` for a part refused.
pub(crate) fn quarry(soil: Ledger) -> Option<(Site, Cabs)> {
    let mut world = World::new(Settings::default());
    let mut terrain = Terrain::new(yard::floor());
    press_grounds(&mut terrain, &[ROLLED_TOO], TRAVELLED);
    let mut placed = yard::pile(&mut terrain, SoilKind::Gravel);
    let _ = placed.absorb(&mut soil.clone());
    let loader = Worker::new(Loader::new(&mut world, (1, Pose::at(DVec3::X * STANDS)), HELD)?, &world);
    let start = (ROAD.lane(0), ROAD.loads(ROAD.lane(0)) - 14.0);
    let has = soil.mass().value();
    let truck = Hauler::whole(&mut world, 2, start, 2.0, (soil, Kelvin::STANDARD_AMBIENT))?;
    let shows = Arc::new(Truck::default());
    let cabs = Cabs::of([&loader]).beside(Arc::clone(&shows));
    let both = Quarry::new(loader, truck, Rounds::new(ROAD, (has, ENOUGH)), shows);
    Some((Site::new(world, terrain, Weather::default(), vec![Box::new(both)]).with_placed(placed), cabs))
}

/// The bench, and its loader's cab.
pub(crate) fn bench() -> (Site, Cabs) {
    let mut world = World::new(Settings::default());
    let mut terrain = Terrain::new(yard::floor());
    let placed = yard::pile(&mut terrain, SoilKind::Gravel);
    let loader = Loader::new(&mut world, (1, Pose::at(DVec3::X * STANDS)), HELD).map(|l| Worker::new(l, &world));
    let cabs = Cabs::of(&loader);
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    if let Some(l) = loader {
        machines.push(Box::new(l));
    }
    (Site::new(world, terrain, Weather::default(), machines).with_placed(placed), cabs)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::traction::hauler::Leg;
    use kn_terrain_soil::ticks_in;
    use kn_terrain_world::CellPos;
    use kn_units::{Kilograms, Meters};

    /// The bench with `tonnes` of gravel in the truck already, run frame by frame until its driver is at `leg` or for `most` seconds; the seconds it took.
    fn until(site: &mut Site, cabs: &Cabs, leg: Leg, most: u32) -> f64 {
        let mut frames = 0;
        while cabs.truck().is_none_or(|t| t.2 != leg) && frames < 60 * most {
            let _ = site.frame();
            frames += 1;
        }
        let r = cabs.truck().unwrap();
        println!("{leg:?} after {:.1} s: {}, {:.1?}", f64::from(frames) / 60.0, site.describe()[0], r.1.body);
        assert!(r.2 == leg && r.1.unsolved == 0, "{:?}", site.describe());
        f64::from(frames) / 60.0
    }

    fn with(tonnes: f64) -> (Site, Cabs) {
        let mut soil = Ledger::new();
        assert!(soil.add(SoilKind::Gravel, ticks_in(Kilograms::new(1e3 * tonnes)).unwrap().0));
        quarry(soil).unwrap()
    }

    /// The loader's kilograms and the truck's.
    fn loads(site: &Site, cabs: &Cabs) -> [f64; 2] {
        let bucket = cabs.readings()[0].load;
        [bucket, site.carried() - bucket]
    }

    /// With 17 t in it the truck draws up beside the loader, and a bucketful tipped over its side fills it: what the bucket let go of is in the truck but for a
    /// tenth at the most that falls beside, and the truck goes.
    #[test]
    fn the_loader_fills_the_truck_over_its_side() {
        let (mut site, cabs) = with(17.0);
        until(&mut site, &cabs, Leg::Loads, 20);
        let mut most = 0.0_f64;
        while cabs.truck().unwrap().2 == Leg::Loads {
            let _ = site.frame();
            most = most.max(loads(&site, &cabs)[0]);
        }
        let [left, truck] = loads(&site, &cabs);
        let weighed = cabs.readings()[0].weighed.unwrap();
        println!("{most} kg tipped but for {left}, {truck} in the truck; {weighed} kg weighed");
        // Weighed on the way, driving and turning, one lift reads 5 % under to 4 % over by how the machine happens to rock (eight runs, started a few millimetres apart).
        assert!((weighed / most - 1.0).abs() < 0.06, "weighed {weighed} of {most}");
        assert!(most > 3_500.0 && truck - 17_000.0 > 0.9 * (most - left), "{truck} kg of {most} less {left}");
    }

    /// Full, the truck takes its load round, tips it all where it stands, pulls out from its heap and comes back beside the loader. The heap's soil is all there.
    #[test]
    fn the_truck_hauls_tips_and_comes_back() {
        let (mut site, cabs) = with(21.0);
        until(&mut site, &cabs, Leg::Tips, 60);
        until(&mut site, &cabs, Leg::Clears, 20);
        assert!(loads(&site, &cabs)[1] < 50.0, "{:?}", site.describe());
        until(&mut site, &cabs, Leg::Comes, 30);
        until(&mut site, &cabs, Leg::Loads, 40);
        let ground = site.terrain().world();
        let [x, z] = [ROAD.stops[1] - 7.5, ROAD.near - 2.0 * ROAD.radius.0];
        let cell = CellPos::under(Meters::new(x), Meters::new(z));
        let heap: u64 = (-32..=32)
            .flat_map(|i| (-24..=24).map(move |k| CellPos::new(cell.x + i, cell.z + k)))
            .map(|c| ground.loose_ticks(c).iter().map(|&n| u64::from(n)).sum::<u64>())
            .sum();
        let whole = ticks_in(Kilograms::new(21_000.0)).unwrap().0;
        println!("{heap} ticks of {whole} on the heap");
        assert!(heap > whole / 100 * 97);
    }
}
