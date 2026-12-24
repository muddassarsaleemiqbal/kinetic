//! Bench 10's hoppers (`terrain.md` §4.2 A): 800 kg in each of three over a slot a metre long, their gates opened after a second
//! ([`kn_couple_terrain::Hopper`]).
//!
//! Dry sand runs out through 0.15 m in two and a half seconds. Sticky clay hangs over 0.2 m, and comes 59 kg at a time as its wall is struck every two
//! seconds; through 0.45 m it runs by itself.

use kn_couple_terrain::{Hopper, Load, Outlet};
use kn_math::{DQuat, DVec3};
use kn_physics::{Assembly, BodyDesc, Material, Part, Pose, Shape, World};
use kn_terrain::Commit;
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::World as Ground;
use kn_units::{Kilograms, Meters};

use super::super::Machine;
use super::stands;
use super::tipped::rig;
use crate::Hasher;
use crate::save::part;

/// A hopper: what it holds, how wide its slot is, m, how wet its soil is, and how often it is struck, s.
type Filled = (&'static str, SoilKind, f64, f64, Option<f64>);
const HUNG: [Filled; 3] = [
    ("dry sand over 0.15 m", SoilKind::Sand, 0.15, 0.0, None),
    ("sticky clay over 0.2 m", SoilKind::Clay, 0.2, 0.75, Some(2.0)),
    ("sticky clay over 0.45 m", SoilKind::Clay, 0.45, 0.75, None),
];
/// How many there are.
pub(super) const COUNT: u32 = 3;
const LADEN: Kilograms = Kilograms::new(800.0);
/// A hopper's side, m, its plate, and when its gate is drawn, s.
const SIDE: f64 = 1.0;
const PLATE: f64 = 0.02;
const OPENS: f64 = 1.0;
/// How long its ram is seen to take over it, s: the soil has the whole slot at once.
const SLIDES: f64 = 0.25;

/// A hopper on its rig.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Hung {
    label: String,
    hopper: Hopper,
    struck: Option<f64>,
    /// Where it hangs, and how wide its slot is, m.
    at: DVec3,
    wide: f64,
    time: f64,
    /// When it was empty, s.
    empty: Option<f64>,
}

/// Hopper `i` at `at`.
pub(super) fn hopper(world: &mut World, i: u32, at: DVec3) -> Option<Hung> {
    let (label, kind, wide, wet, struck) = HUNG.into_iter().zip(0..).find_map(|(h, k)| (k == i).then_some(h))?;
    let (half, inner) = (0.5 * SIDE, 0.5 * SIDE - 0.5 * PLATE);
    let plate =
        |size: DVec3, at: DVec3, turn: DQuat| (Part::new(Shape::cuboid(size), at).turned(turn), Material::STEEL);
    // Two walls stand, and two lean in to the slot, 65 degrees steep at the narrow one.
    let lean = kn_math::det::atan2(half - 0.5 * wide, SIDE);
    let slant = SIDE / kn_math::det::cos(lean);
    let leans = |side: f64| {
        let middle = DVec3::X * (side * 0.5 * (half + 0.5 * wide));
        plate(DVec3::new(PLATE, slant, SIDE), middle, DQuat::from_rotation_z(-side * lean))
    };
    let stands = |side: f64| plate(DVec3::new(SIDE, SIDE, PLATE), DVec3::Z * (side * inner), DQuat::IDENTITY);
    let made = Assembly::of(&[leans(-1.0), leans(1.0), stands(-1.0), stands(1.0)])?;
    let box_ = Shape::cuboid(DVec3::splat(SIDE));
    let body = world.add_body(&BodyDesc::dynamic(box_, Material::STEEL, Pose::at(at))).ok()?;
    if !world.reshape(body, &made) {
        return None;
    }
    let foot = DVec3::Y * -half;
    let load = Load::new(body, foot, Meters::new(SIDE), Meters::new(SIDE))?;
    let outlet = Outlet { at: foot, long: Meters::new(SIDE), wide: Meters::new(wide) };
    let mut hopper = Hopper::new(980 + i, load, outlet);
    let mut soil = Ledger::new();
    if !(soil.add(kind, ticks_in(LADEN)?.0) && hopper.fill(world, &mut soil, wet)) {
        return None;
    }
    rig(world, body, at)?;
    Some(Hung { label: label.to_owned(), hopper, struck, at, wide, time: 0.0, empty: None })
}

impl Machine for Hung {
    fn prepare(&mut self, world: &mut World, _ground: &Ground) {
        let before = self.time;
        self.time += world.settings().step.value();
        self.hopper.open = if self.time < OPENS { 0.0 } else { 1.0 };
        if self.struck.is_some_and(|every| (self.time / every).floor() > (before / every).floor()) {
            self.hopper.knock();
        }
    }

    fn commits(&mut self, world: &mut World, _ground: &Ground, out: &mut Vec<Commit>) {
        out.extend(self.hopper.run(world));
        if self.empty.is_none() && self.hopper.load().soil().total() == 0 {
            self.empty = Some(self.time);
        }
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        *self.hopper.load().soil()
    }

    fn show(&self, _: &World, out: &mut crate::seen::Moving) {
        let gate = ((self.time - OPENS) / SLIDES).clamp(0.0, 1.0);
        stands::hanging(self.at, SIDE, (self.wide, gate), out);
        if let Some(every) = self.struck {
            let half = 0.5 * SIDE;
            let lean = kn_math::det::atan2(half - 0.5 * self.wide, SIDE);
            let away = DQuat::from_rotation_z(lean) * DVec3::NEG_X;
            let wall = self.at - DVec3::X * (0.5 * (half + 0.5 * self.wide)) + away * (0.5 * PLATE);
            stands::striking(wall, away, self.time.rem_euclid(every), SIDE, out);
        }
    }

    fn describe(&self) -> String {
        let state = match self.empty {
            Some(at) => format!("empty after {at:.1} s"),
            None if self.hopper.arched() => "an arch stands over its gate".to_owned(),
            None => "running".to_owned(),
        };
        format!("hopper of {}: {state}, {:.0} kg left in it", self.label, self.hopper.load().soil().mass().value())
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a hopper")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a hopper")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.hopper.load().soil().mass().value());
    }
}
