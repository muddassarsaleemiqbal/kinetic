//! The dump truck alone on its haul road, sent back and home with 10 t on its bed.

use std::sync::{Arc, Mutex};

use kn_couple_machines::EngineWreck;
use kn_couple_terrain::Load;
use kn_math::DVec3;
use kn_net::fluid::DIESEL;
use kn_physics::{Settings, World};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::{MacroCell, MacroMap, MacroTile, World as Ground};
use kn_units::{Kilograms, Meters, SquareMeters};

use super::{BODY, Dumper, Haul};
use crate::Hasher;
use crate::machines::powertrain::Power;
use crate::save::{go_on, part};
use crate::terrain::{Machine, Site, hauler, tillage::press_grounds, trench};

/// What the truck shows after a step: where its body is, its speed east, whether it stands at its mark, its tyres'
/// compaction resistance together, N, its power's figures, the fuel in its tank, L, and its water's and its oil's
/// temperatures, K.
#[derive(Clone, Copy, Debug, Default)]
struct Seen {
    at: DVec3,
    east: f64,
    there: bool,
    drag: f64,
    power: Power,
    litres: f64,
    warm: [f64; 2],
}

/// Where the truck is sent, what it shows, and what is to be broken of its engine.
type Cab = Arc<Mutex<(f64, Seen, EngineWreck)>>;

/// The truck, sent to its cab's mark.
struct Alone {
    truck: Dumper,
    bed: Load,
    cab: Cab,
    there: bool,
}

impl Machine for Alone {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let (mark, _, broken) = *self.cab.lock().unwrap();
        if broken != EngineWreck::default() {
            self.truck.power.as_mut().unwrap().engine_and_room().1.unwrap().room.wreck(&broken);
        }
        self.there = self.truck.drive(world, mark, self.bed.soil().mass().value());
        self.truck.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.truck.commits(world, ground, out);
        let at = world.pose(self.truck.body()).unwrap().position;
        let east = world.velocity(self.truck.body()).unwrap().0.x;
        let drag = self.truck.rig.tyres.iter().filter_map(|t| t.compaction(world)).map(|c| c.value()).sum();
        let power = self.truck.power.as_mut().unwrap();
        let (_, room) = power.engine_and_room();
        let room = &room.unwrap().room;
        let litres = 1e3 * room.tank.liquid().value();
        let warm = [room.cooling.coolant(&room.net), room.oil().value()];
        let power = power.read(world);
        self.cab.lock().unwrap().1 = Seen { at, east, there: self.there, drag, power, litres, warm };
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        *self.bed.soil()
    }

    fn show(&self, _: &World, _: &mut crate::seen::Moving) {}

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
    let mut fuel: Option<[f64; 2]> = None;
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
                fuel = Some([fuel.map_or(r.litres, |f| f[0]), r.litres]);
            }
        }
        let r = cab.lock().unwrap().1;
        eprintln!("to {mark}: {r:?}, top {top}");
        assert!(r.there, "it does not stand at {mark}: {r:?}");
        assert!((r.at.x - mark).abs() < 0.25, "{} for {mark}", r.at.x);
    }
    // What it burnt for what its crank gave the converter: a diesel's 200 g/kWh and more at a light load, its friction the same.
    let burnt = fuel.map_or(0.0, |[was, is]| was - is) * DIESEL.density.value(); // g for litres
    let specific = burnt / (into / 60.0 / 3.6e6);
    eprintln!("{specific} g/kWh, {:?} K", cab.lock().unwrap().1.warm);
    assert!((205.0..300.0).contains(&specific), "{specific} g/kWh");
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
    let r = go_on(a, b, 300, 30).unwrap();
    let s = to.lock().unwrap().1;
    assert!(s.east > 0.4, "it is not backing: {s:?}");
    assert_eq!(r.after[0], r.after[1]);
}

/// Its fuel line cut through as it backs, it goes on for as long as its rail holds, then its engine dies and it rolls out on its
/// tyres, short of its tip at 32 m, and rocks back once out of its own rut.
#[test]
fn a_truck_with_its_fuel_line_cut_dies_on_its_way() {
    let (mut site, cab) = site();
    cab.lock().unwrap().0 = 32.0;
    let mut frames = 0;
    while cab.lock().unwrap().1.at.x < 8.0 {
        let _ = site.frame();
        frames += 1;
        assert!(frames < 900, "it never set off");
    }
    cab.lock().unwrap().2.line = SquareMeters::new(1e-4);
    for k in 0..840 {
        let _ = site.frame();
        if k % 60 == 0 {
            eprintln!("{k}: {:?}", cab.lock().unwrap().1);
        }
    }
    let r = cab.lock().unwrap().1;
    assert!(r.power.engine.abs() < 1.0 && r.east.abs() < 0.05, "it goes on: {r:?}");
    assert!(r.at.x < 32.0, "{r:?}");
}
