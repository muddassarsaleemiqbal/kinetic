//! Bench 10: four buckets of the same size tipped side by side (`terrain.md` §4.2 A): dry sand, moist loam, clay at its
//! stickiest and clay run to slurry, 800 kg of each. Each is turned over its lip in nine seconds, held upside down, then
//! shaken. The sand and the slurry run out clean, the sand at a steeper tilt; the sticky clay holds on to the steepest, and
//! keeps a coat that only the shaking brings down. Beyond them hang three hoppers of sand and clay ([`super::hoppers`]), and to the
//! east stand two tippers on their rams ([`super::hoist`]).

use kn_couple_terrain::Bucket;
use kn_math::{DVec3, det};
use kn_physics::{
    Assembly, BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Part, Pose, RowSide, Settings, Shape, World,
};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::{MacroMap, Strata, World as Ground};
use kn_units::{Kilograms, Meters, Radians, SquareMeters};

use super::super::{Machine, Site};
use super::{hoist, hoppers, stands};
use crate::Hasher;
use crate::save::part;

/// What each holds, and how wet it is.
const SOILS: [(&str, SoilKind, f64); 4] = [
    ("dry sand", SoilKind::Sand, 0.1),
    ("moist loam", SoilKind::Loam, 0.5),
    ("sticky clay", SoilKind::Clay, 0.75),
    ("clay slurry", SoilKind::Clay, 1.0),
];
const LADEN: Kilograms = Kilograms::new(800.0);
/// A bucket: 1 m wide, 1 m from its back to its lip and 0.6 m deep, of 20 mm plate, and the steel its soil touches, its floor, its back and its sides, m²; how high it hangs,
/// and how far it is from the next, m.
const DEEP: f64 = 0.6;
const PLATE: f64 = 0.02;
const INSIDE: f64 = 1.0 + 3.0 * DEEP;
const HIGH: f64 = 2.5;
const APART: f64 = 3.0;
/// Turned over in this long, still for this long, then shaken for this long, s, this far, m, and this often, Hz.
const TURNS: f64 = 9.0;
const STILL: f64 = 2.0;
const SHAKEN: f64 = 3.0;
const REACH: f64 = 0.05;
const BEAT: f64 = 4.0;
/// The rig that holds them does not give.
const RIG: f64 = 1e8;

/// The bench: the buckets over flat loam.
pub(super) fn bench() -> Site {
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    let mut laid = Ledger::new();
    for (i, soil) in (0u32..).zip(SOILS) {
        if let Some(t) = tipper(&mut world, i, soil) {
            laid.absorb(&mut t.carried());
            machines.push(Box::new(t));
        }
    }
    for i in 0..hoppers::COUNT {
        if let Some(h) = hoppers::hopper(&mut world, i, DVec3::new(4.0, HIGH, 2.0 + APART * f64::from(4 + i))) {
            laid.absorb(&mut h.carried());
            machines.push(Box::new(h));
        }
    }
    for i in 0..hoist::COUNT {
        if let Some(h) = hoist::hoist(&mut world, i, DVec3::new(16.0, 0.0, 4.0 + 8.0 * f64::from(i))) {
            laid.absorb(&mut h.carried());
            machines.push(Box::new(h));
        }
    }
    let ground = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 75_000)]));
    Site::new(world, Terrain::new(ground), Weather::default(), machines).with_placed(laid)
}

/// A bucket and the rig that turns it.
#[derive(serde::Serialize, serde::Deserialize)]
struct Tipper {
    label: String,
    body: BodyId,
    bucket: Bucket,
    /// Along x, y and z, then about them.
    rows: [ExternalRowId; 6],
    time: f64,
    /// The tilt it started to run at, degrees.
    ran: Option<f64>,
}

fn tipper(world: &mut World, i: u32, (label, kind, wet): (&str, SoilKind, f64)) -> Option<Tipper> {
    let at = DVec3::new(4.0, HIGH, 2.0 + APART * f64::from(i));
    let (half, side) = (0.5 * DEEP, 0.5 - 0.5 * PLATE);
    let plate = |size: DVec3, at: DVec3| (Part::new(Shape::cuboid(size), at), Material::STEEL);
    let made = Assembly::of(&[
        plate(DVec3::new(1.0, PLATE, 1.0), DVec3::Y * -half),
        plate(DVec3::new(PLATE, DEEP, 1.0), DVec3::X * -side),
        plate(DVec3::new(1.0, DEEP, PLATE), DVec3::Z * -side),
        plate(DVec3::new(1.0, DEEP, PLATE), DVec3::Z * side),
    ])?;
    let box_ = Shape::cuboid(DVec3::new(1.0, DEEP, 1.0));
    let body = world.add_body(&BodyDesc::dynamic(box_, Material::STEEL, Pose::at(at))).ok()?;
    if !world.reshape(body, &made) {
        return None;
    }
    let ends = [-0.5, 0.5].map(|z| DVec3::new(0.5, -half, z));
    let floor = (DVec3::Y * -half, Meters::new(1.0), Meters::new(1.0));
    let mut bucket = Bucket::new(world, (body, 960 + i), ends, Radians::new(1.0), floor).ok()?;
    bucket.open(SquareMeters::new(INSIDE));
    let mut soil = Ledger::new();
    let ticks = ticks_in(LADEN)?.0;
    if !(soil.add(kind, ticks) && bucket.lade(world, &mut soil, wet)) {
        return None;
    }
    let rows = rig(world, body, at)?;
    Some(Tipper { label: label.to_owned(), body, bucket, rows, time: 0.0, ran: None })
}

/// A rig that holds `body` where it is, at `at`: along x, y and z, then about them.
pub(super) fn rig(world: &mut World, body: BodyId, at: DVec3) -> Option<[ExternalRowId; 6]> {
    let mut row = |force: DVec3, moment: DVec3| {
        let side = RowSide::Body { body, force, point: at, moment };
        world.add_external_row(&[side], ExternalKind::Bounded { cap: RIG, slope: 0.0, rate: 0.0 }).ok()
    };
    let none = DVec3::ZERO;
    Some([
        row(DVec3::X, none)?,
        row(DVec3::Y, none)?,
        row(DVec3::Z, none)?,
        row(none, DVec3::X)?,
        row(none, DVec3::Y)?,
        row(none, DVec3::Z)?,
    ])
}

impl Tipper {
    /// How far it has been turned, degrees.
    fn tilt(&self) -> f64 {
        180.0 * (self.time / TURNS).min(1.0)
    }
}

impl Machine for Tipper {
    fn prepare(&mut self, world: &mut World, _ground: &Ground) {
        self.time += world.settings().step.value();
        let turn = if self.time < TURNS { -core::f64::consts::PI / TURNS } else { 0.0 };
        let shaking = self.time - TURNS - STILL;
        let beat = core::f64::consts::TAU * BEAT;
        let lift = if shaking > 0.0 && shaking < SHAKEN { REACH * beat * det::cos(beat * shaking) } else { 0.0 };
        let Some(pose) = world.pose(self.body) else { return };
        let [_, y, _, _, _, z] = self.rows;
        for (row, force, moment, rate) in [(y, DVec3::Y, DVec3::ZERO, lift), (z, DVec3::ZERO, DVec3::Z, turn)] {
            let side = RowSide::Body { body: self.body, force, point: pose.position, moment };
            let _ = world.set_external_row_sides(row, &[side])
                && world.set_external_row(row, ExternalKind::Bounded { cap: RIG, slope: 0.0, rate });
        }
    }

    fn commits(&mut self, world: &mut World, _ground: &Ground, out: &mut Vec<Commit>) {
        let runs = self.bucket.discharge(world);
        if !runs.is_empty() && self.ran.is_none() {
            self.ran = Some(self.tilt());
        }
        out.extend(runs);
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        *self.bucket.load().soil()
    }

    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        if let Some(bucket) = world.pose(self.body) {
            stands::tipping(&bucket, HIGH, out);
            let area = [1.0 - PLATE, 1.0 - 2.0 * PLATE];
            stands::laden(&bucket, self.bucket.load(), area, 0.5 * (PLATE - DEEP), out);
        }
    }

    fn describe(&self) -> String {
        let ran = self.ran.map_or_else(|| "has not run yet".to_owned(), |a| format!("ran at {a:.0} degrees"));
        let left = self.bucket.load().soil().mass().value();
        format!("{}: tilted {:.0} degrees, {ran}, {left:.0} kg left in it", self.label, self.tilt())
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a tipped bucket")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a tipped bucket")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The sand, the loam and the slurry run at their own tilts and leave little; the clay runs last and keeps the most until
    /// it is shaken; no tick is lost, and the bench goes on from its save bit for bit.
    #[test]
    fn four_soils_leave_four_buckets_each_its_own_way() {
        let mut site = bench();
        let left = |site: &Site| site.loads().iter().map(|l| l.mass().value()).collect::<Vec<_>>();
        for _ in 0..650 {
            let _ = site.frame();
        }
        println!("{:#?}", site.describe());
        let held = left(&site);
        for _ in 0..190 {
            let _ = site.frame();
        }
        println!("{:#?}", site.describe());
        assert!(site.balanced() && site.world.faults() == 0);
        let shaken = left(&site);
        // The hoppers: the sand is out, the clay hangs over the narrow gate but for what was knocked down, and is out of the wide one.
        assert!(held[4] < 1.0 && (400.0..700.0).contains(&held[5]) && held[6] < 1.0, "{held:?}");
        assert!(held[0] < 1.0 && held[1] < held[2] && held[3] < held[2] && shaken[2] < 0.5 * held[2]);
        let mut twin = bench();
        twin.load(&site.save().unwrap()).unwrap();
        let _ = (site.frame(), twin.frame());
        assert_eq!(site.hash(), twin.hash());
    }
}
