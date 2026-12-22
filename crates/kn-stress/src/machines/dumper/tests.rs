//! The dump truck alone on its haul road, sent back and home with 10 t on its bed.

use std::sync::{Arc, Mutex};

use kn_couple_terrain::Load;
use kn_math::DVec3;
use kn_physics::{Settings, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, World as Ground};
use kn_units::{Kilograms, Meters};

use super::{BODY, Dumper, Haul};
use crate::Hasher;
use crate::machines::powertrain::Power;
use crate::save::{go_on, part};
use crate::terrain::{Machine, Site, hauler, tillage::press_grounds, trench};

/// What the truck shows after a step: where its body is, its speed east, whether it stands at its mark, its tyres'
/// compaction resistance together, N, and its power's figures.
#[derive(Clone, Copy, Debug, Default)]
struct Seen {
    at: DVec3,
    east: f64,
    there: bool,
    drag: f64,
    power: Power,
}

/// Where the truck is sent, and what it shows.
type Cab = Arc<Mutex<(f64, Seen)>>;

/// The truck, sent to its cab's mark.
struct Alone {
    truck: Dumper,
    bed: Load,
    cab: Cab,
    there: bool,
}

impl Machine for Alone {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let mark = self.cab.lock().unwrap().0;
        self.there = self.truck.drive(world, mark, self.bed.soil().mass().value());
        self.truck.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.truck.commits(world, ground, out);
        let at = world.pose(self.truck.body()).unwrap().position;
        let east = world.velocity(self.truck.body()).unwrap().0.x;
        let drag = self.truck.rig.tyres.iter().filter_map(|t| t.compaction(world)).map(|c| c.value()).sum();
        let power = self.truck.power.as_ref().unwrap().read(world);
        self.cab.lock().unwrap().1 = Seen { at, east, there: self.there, drag, power };
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        *self.bed.soil()
    }

    fn describe(&self) -> String {
        self.truck.describe()
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self.truck.save_state()?, &self.bed, self.there), "a truck alone")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (truck, bed, there): (Vec<u8>, _, _) = part::read(bytes, "a truck alone")?;
        (self.bed, self.there) = (bed, there);
        self.truck.load_state(&truck)
    }

    fn hash(&self, h: &mut Hasher) {
        self.truck.hash(h);
    }
}

/// The truck at x = 0 with 10 t on its bed, facing west, on a haul road from 6 m west of it to 40 m east.
fn site() -> (Site, Cab) {
    let mut world = World::new(Settings::default());
    let truck = Dumper::new(&mut world, (0.0, 0.0), 1).unwrap();
    let mut bed = Load::new(truck.body(), DVec3::Y * (0.5 * BODY.y), Meters::new(4.0), Meters::new(2.2)).unwrap();
    let mut soil = Ledger::default();
    soil.add(SoilKind::Loam, ticks_in(Kilograms::new(10_000.0)).unwrap().0);
    assert!(bed.fill(&mut world, &mut soil));
    let cab = Cab::default();
    let alone = Alone { truck, bed, cab: Arc::clone(&cab), there: false };
    let mut map: MacroMap = trench::ground();
    let strata = map.add_strata(hauler::road());
    for (x, z) in [(-1, -1), (-1, 0), (0, -1), (0, 0)] {
        map.set_tile(x, z, MacroTile::filled(MacroCell { strata, ..MacroCell::default() }));
    }
    let mut terrain = Terrain::new(map);
    press_grounds(&mut terrain, &[([-6.0, 40.0], [-2.0, 2.0])], hauler::ROLLED);
    (Site::new(world, terrain, Weather::default(), vec![Box::new(alone)]), cab)
}

/// It backs 32 m to its tip and comes home, changing direction through its box: it stops within a quarter of a metre
/// each way, keeps to its lane, and pays for its way on its engine. Over a stretch at a steady speed its axles do the
/// work of its tyres' compaction resistance and no less, less than its engine gives the converter.
#[test]
fn a_loaded_truck_backs_to_its_tip_and_comes_home_on_its_engine() {
    let (mut site, cab) = site();
    let mut across = 0.0_f64;
    let (mut into, mut out, mut paid) = (0.0, 0.0, 0.0);
    for (mark, frames) in [(0.0, 150), (32.0, 840), (0.0, 840)] {
        cab.lock().unwrap().0 = mark;
        let mut top = 0.0_f64;
        for _ in 0..frames {
            let _ = site.frame();
            let r = cab.lock().unwrap().1;
            across = across.max(r.at.z.abs());
            if r.east.abs() > top {
                top = r.east.abs();
            }
            if mark > 0.0 && (12.0..20.0).contains(&r.at.x) {
                let [i, o] = r.power.powers();
                (into, out, paid) = (into + i, out + o, paid + r.drag * r.east);
            }
        }
        let r = cab.lock().unwrap().1;
        eprintln!("to {mark}: {r:?}, top {top}");
        assert!(r.there, "it does not stand at {mark}: {r:?}");
        assert!((r.at.x - mark).abs() < 0.25, "{} for {mark}", r.at.x);
    }
    eprintln!("{across} m off its lane; {into} W in, {out} W out, {paid} W paid");
    assert!(across < 0.2, "{across} m off its lane");
    assert!(paid > 0.0 && out > paid && out < into, "{into} W in, {out} W out, {paid} W paid");
}

/// Saved as it backs, its box in reverse and its converter slipping, it goes on bit for bit as it would have.
#[test]
fn a_truck_backing_saves_and_goes_on_bit_for_bit() {
    let [(a, to), (b, too)] = [site(), site()];
    to.lock().unwrap().0 = 30.0;
    too.lock().unwrap().0 = 30.0;
    let r = go_on(a, b, 240, 30).unwrap();
    assert!(to.lock().unwrap().1.east > 0.5, "it is not backing");
    assert_eq!(r.after[0], r.after[1]);
}
