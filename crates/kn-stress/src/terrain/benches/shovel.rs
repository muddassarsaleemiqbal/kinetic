//! Bench 9: a hand shovel digging a trench in loam (`terrain.md` §4.2 E, `person-motion-interaction.md` PER-20), at ten
//! strokes a minute.
//!
//! Nobody is drawn, but the shovel is held as a person holds one: a hand on the grip and one down the shaft, each a pull
//! toward where the stroke has it of no more than a hand's strength, and a boot on the tread while it goes in of no more
//! than a person's weight. A stroke pushes the blade into the bank at 60°, pulls the shaft down over the bank's edge until
//! the soil breaks out, lifts it, throws it to the side and comes back. The digger works backward along the trench, so the
//! bank behind the blade is always whole; four strips side by side make the trench a shovel's four widths wide, and then the next cut
//! goes down from its floor.

use kn_couple_terrain::{Shovel, ShovelBlade};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{
    Assembly, BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Part, Pose, RowSide, Settings, Shape, World,
};
use kn_terrain::{Commit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind};
use kn_terrain_world::{CellPos, MacroMap, Strata, UNIT, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters};

use super::super::{Machine, Site};
use crate::Hasher;
use crate::save::part;

/// 40 µm units in a metre.
const PER_METER: i64 = 25_000;
/// The shovel's number in the terrain's commits.
const ID: u32 = 950;
/// The blade: 0.2 m wide and 0.28 m long, of 3 mm steel ground to 2 mm at its edge; the shaft, ash, 34 mm thick, to the
/// grip 1.25 m from the edge (`docs/catalogue/tools.md`, `shovel`).
const BLADE: ShovelBlade = ShovelBlade { length: Meters::new(0.28), dish: Meters::new(0.03), edge: Meters::new(0.002) };
const WIDE: f64 = 0.2;
/// How thick its body has it, m, and the density that makes it weigh what 3 mm of steel does: the solver's shapes are no thinner.
const PLATE: f64 = 0.006;
const LIGHT: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(7_850.0 * 0.003 / PLATE);
const SHAFT: f64 = 0.034;
const GRIP: f64 = 1.25;
/// Ash, dry (*Wood Handbook*, Forest Products Laboratory, 2010, table 5-3: 0.60).
const ASH: KilogramsPerCubicMeter = KilogramsPerCubicMeter::new(600.0);
/// The body's origin, and where the lower hand holds, m from the edge.
const ORIGIN: f64 = 0.5;
const LOWER: f64 = 0.7;
/// The most a hand pulls with, along each of the world's axes, N, what the two turn the shaft with, N m, and what a boot
/// puts on the tread, N: a person of 75 kg with most of their weight on it.
const HAND: f64 = 250.0;
const TWIST: f64 = 15.0;
const BOOT: f64 = 650.0;
/// How hard a hand closes on where it means to be, 1/s.
const CLOSE: f64 = 12.0;
/// The stroke's legs, s: across to the bank, in, levered, lifted, swung, back. Ten strokes a minute.
const LEGS: [f64; 6] = [0.5, 1.2, 0.8, 0.9, 0.5, 2.1];
/// How steep the blade goes in, how flat it is levered and carried, and how far it goes in, m.
const STEEP: f64 = core::f64::consts::FRAC_PI_3;
const FLAT: f64 = 0.35;
const CARRIED: f64 = 0.17;
const IN: f64 = 0.15;
/// How far back along the trench each stroke stands from the last, m, the strokes to a strip, and the strips.
const BITE: f64 = 0.12;
const ALONG: u32 = 15;
const STRIPS: u32 = 4;
/// Cuts down from the first surface: a trench 0.6 m deep or so.
const CUTS: u32 = 5;
/// The trench's far end, x, and its first strip's middle, z.
const FAR: f64 = 4.0;
const SIDE: f64 = 2.0;

/// The bench: 3 m of moist loam.
pub(super) fn bench() -> Site {
    let mut world = World::new(Settings::default());
    let mut machines: Vec<Box<dyn Machine>> = Vec::new();
    if let Some(d) = digger(&mut world) {
        machines.push(Box::new(d));
    }
    let ground = MacroMap::flat(0, Strata::new(&[(SoilKind::Loam, 3 * PER_METER)]));
    Site::new(world, Terrain::new(ground), Weather::default(), machines)
}

/// Where the blade is meant to be: its lip and its rake.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Aim {
    lip: DVec3,
    rake: f64,
}

impl Aim {
    /// Up the blade and the shaft from the lip.
    fn up(&self) -> DVec3 {
        DVec3::new(-det::cos(self.rake), det::sin(self.rake), 0.0)
    }

    fn toward(&self, to: &Self, part: f64) -> Self {
        Self { lip: self.lip + (to.lip - self.lip) * part, rake: self.rake + (to.rake - self.rake) * part }
    }

    /// The point of the shaft `far` from the lip.
    fn at(&self, far: f64) -> DVec3 {
        self.lip + self.up() * far
    }
}

/// The shovel and the strength that wields it.
#[derive(serde::Serialize, serde::Deserialize)]
struct Digger {
    body: BodyId,
    shovel: Shovel,
    /// The upper hand's three rows, the lower hand's, the wrists', the boot's.
    hands: [[ExternalRowId; 3]; 2],
    wrists: ExternalRowId,
    boot: ExternalRowId,
    /// The stroke under way, its leg and the time in it, s.
    stroke: u32,
    leg: usize,
    time: f64,
    /// Where the leg began, where it aimed last, and where the edge goes in.
    from: Aim,
    aim: Aim,
    entry: DVec3,
    /// The soil thrown so far, the shovelfuls, how long it has worked, s, and the work of its hands and its boot, J.
    thrown: Ledger,
    fulls: u32,
    worked: f64,
    effort: f64,
}

/// The shovel standing over the trench's far end, its rows on it.
fn digger(world: &mut World) -> Option<Digger> {
    let from = Aim { lip: DVec3::new(FAR - 0.5, 0.5, SIDE), rake: CARRIED };
    let turn = DQuat::from_rotation_arc(-DVec3::X, from.up());
    let pose = Pose::new(from.at(ORIGIN), turn);
    let ash = Material { density: ASH, ..Material::STEEL };
    let steel = Material { density: LIGHT, ..Material::STEEL };
    let length = GRIP - 0.5 * BLADE.length.value();
    // Its own axes: +x to the edge, +y out of the face.
    let plate = Part::new(
        Shape::cuboid(DVec3::new(BLADE.length.value(), PLATE, WIDE)),
        DVec3::X * (ORIGIN - 0.5 * BLADE.length.value()),
    );
    let shaft =
        Part::new(Shape::cuboid(DVec3::new(length, SHAFT, SHAFT)), DVec3::new(ORIGIN - GRIP + 0.5 * length, 0.02, 0.0));
    let grip = Part::new(Shape::cuboid(DVec3::new(SHAFT, SHAFT, 0.12)), DVec3::new(ORIGIN - GRIP, 0.02, 0.0));
    let made = Assembly::of(&[(plate, steel), (shaft, ash), (grip, ash)])?;
    let like = Shape::cuboid(DVec3::new(GRIP, SHAFT, WIDE));
    let body = world.add_body(&BodyDesc::dynamic(like, ash, pose)).ok()?;
    if !world.reshape(body, &made) {
        return None;
    }
    let ends = [-0.5, 0.5].map(|z| DVec3::new(ORIGIN, 0.0, z * WIDE));
    let shovel = Shovel::new(world, (body, ID), ends, BLADE).ok()?;
    let mut row = |force: DVec3, moment: DVec3| {
        let side = RowSide::Body { body, force, point: pose.position, moment };
        world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()
    };
    let mut hand = || Some([row(DVec3::X, DVec3::ZERO)?, row(DVec3::Y, DVec3::ZERO)?, row(DVec3::Z, DVec3::ZERO)?]);
    let hands = [hand()?, hand()?];
    Some(Digger {
        body,
        shovel,
        hands,
        wrists: row(DVec3::ZERO, from.up())?,
        boot: row(-from.up(), DVec3::ZERO)?,
        stroke: 0,
        leg: 0,
        time: 0.0,
        from,
        aim: from,
        entry: DVec3::ZERO,
        thrown: Ledger::default(),
        fulls: 0,
        worked: 0.0,
        effort: 0.0,
    })
}

impl Digger {
    /// Whether the trench is dug.
    const fn done(&self) -> bool {
        self.stroke >= ALONG * STRIPS * CUTS
    }

    /// Where the stroke's edge goes in: on the bank as it stands there.
    fn enters(&self, ground: &Ground) -> DVec3 {
        let (along, strip) = (self.stroke % ALONG, self.stroke / ALONG % STRIPS);
        let (x, z) = (FAR - BITE * f64::from(along), SIDE + WIDE * f64::from(strip));
        let units = ground.solid_units(CellPos::under(Meters::new(x), Meters::new(z)));
        DVec3::new(x, i32::try_from(units).map_or(0.0, f64::from) * UNIT.value(), z)
    }

    /// Where the blade should be `part` of the way through its leg.
    fn aimed(&self, part: f64) -> Aim {
        let steep = Aim { lip: self.entry, rake: STEEP };
        let pushed = Aim { lip: self.entry - steep.up() * IN, rake: STEEP };
        // Speeding up and slowing down evenly.
        let eased = part * part * (3.0 - 2.0 * part);
        // Over the bank's edge: the point of the blade that is at the entry stays there.
        let levered = |part: f64| {
            let rake = STEEP + (FLAT - STEEP) * part;
            Aim { lip: self.entry - Aim { lip: DVec3::ZERO, rake }.up() * IN, rake }
        };
        let lifted = Aim { lip: self.entry + DVec3::new(0.0, 0.6, 0.0), rake: CARRIED };
        match self.leg {
            0 => self.from.toward(&Aim { lip: steep.at(0.05), ..steep }, eased),
            1 => Aim { lip: steep.at(0.05), ..steep }.toward(&pushed, part),
            2 => levered(eased),
            3 => levered(1.0).toward(&lifted, eased),
            // Faster and faster, to let go at full speed.
            4 => lifted.toward(&Aim { lip: lifted.lip + DVec3::new(0.0, 0.35, 0.7), ..lifted }, part * part),
            _ => self.from.toward(&Aim { lip: self.entry + DVec3::new(-BITE, 0.3, 0.0), rake: 0.8 }, eased),
        }
    }

    /// Goes on by a step through its leg, and into the next.
    fn go_on(&mut self, ground: &Ground, step: f64) {
        self.time += step;
        let lasts = LEGS.get(self.leg).copied().unwrap_or(step);
        if self.time < lasts {
            return;
        }
        self.time -= lasts;
        self.from = self.aim;
        self.leg += 1;
        if self.leg == LEGS.len() {
            self.leg = 0;
            self.stroke += 1;
        }
        if self.leg == 0 {
            self.entry = self.enters(ground);
        }
    }

    /// Sets the hands, the wrists and the boot to carry the shovel toward `aim`, which moves on to `next` in a step.
    fn wield(&self, world: &mut World, aim: &Aim, next: &Aim, step: f64) {
        let Some(pose) = world.pose(self.body) else { return };
        let (body, up) = (self.body, pose.rotation * -DVec3::X);
        let on = |far: f64| pose.transform_point(DVec3::X * (ORIGIN - far));
        for (far, rows) in [GRIP, LOWER].into_iter().zip(self.hands) {
            let point = on(far);
            let rate = (next.at(far) - aim.at(far)) / step + (aim.at(far) - point) * CLOSE;
            for (row, (force, rate)) in rows.into_iter().zip(DVec3::AXES.into_iter().zip(rate.to_array())) {
                let _ = world.set_external_row_sides(row, &[RowSide::Body { body, force, point, moment: DVec3::ZERO }])
                    && world.set_external_row(row, ExternalKind::Bounded { cap: HAND, slope: 0.0, rate });
            }
        }
        // Its face kept level across: the lip's line lies along z.
        let tilt = (pose.rotation * DVec3::Z).cross(DVec3::Z).dot(up);
        let wrists = RowSide::Body { body, force: DVec3::ZERO, point: pose.position, moment: up };
        let _ = world.set_external_row_sides(self.wrists, &[wrists])
            && world
                .set_external_row(self.wrists, ExternalKind::Bounded { cap: TWIST, slope: 0.0, rate: CLOSE * tilt });
        let tread = RowSide::Body { body, force: -up, point: on(BLADE.length.value()), moment: DVec3::ZERO };
        let (cap, rate) = if self.leg == 1 { (BOOT, (next.lip - aim.lip).length() / step) } else { (0.0, 0.0) };
        let _ = world.set_external_row_sides(self.boot, &[tread])
            && world.set_external_row(self.boot, ExternalKind::Resist { cap, rate });
    }

    /// What its hands and its boot did over the last step, J: only what they gave, for muscles get none back.
    fn work(&self, world: &World, step: f64) -> f64 {
        let (Some(pose), Some((v, w))) = (world.pose(self.body), world.velocity(self.body)) else { return 0.0 };
        let speed = |far: f64| v + w.cross(pose.rotation * DVec3::X * (ORIGIN - far));
        let force = |row| world.external_row_force(row).unwrap_or(0.0);
        let hands = [GRIP, LOWER]
            .into_iter()
            .zip(self.hands)
            .map(|(far, [x, y, z])| DVec3::new(force(x), force(y), force(z)).dot(speed(far)).max(0.0));
        let boot = force(self.boot) * (pose.rotation * DVec3::X).dot(speed(BLADE.length.value()));
        (hands.sum::<f64>() + boot.max(0.0)) * step
    }
}

impl Machine for Digger {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let step = world.settings().step.value();
        if self.worked == 0.0 {
            self.entry = self.enters(ground);
        }
        if !self.done() {
            let lasts = LEGS.get(self.leg).copied().unwrap_or(1.0);
            let next = self.aimed(((self.time + step) / lasts).min(1.0));
            self.wield(world, &self.aim, &next, step);
            self.aim = next;
            self.worked += step;
        }
        let _ = self.shovel.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        let step = world.settings().step.value();
        self.effort += self.work(world, step);
        out.extend(self.shovel.commits(world, ground));
        if self.done() {
            return;
        }
        let swinging = self.leg == 4;
        self.go_on(ground, step);
        if swinging && self.leg != 4 {
            let mut soil = *self.shovel.load().soil();
            self.fulls += 1;
            let _ = self.thrown.absorb(&mut soil);
            out.extend(self.shovel.throw(world));
        }
    }

    fn fill(&mut self, world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        id == self.shovel.id() && self.shovel.fill(world, soil)
    }

    fn carried(&self) -> Ledger {
        *self.shovel.load().soil()
    }

    fn describe(&self) -> String {
        let doing = ["reaching", "pushing in", "levering", "lifting", "throwing", "coming back"];
        let doing = doing.get(self.leg).copied().unwrap_or("done");
        let hours = self.worked / 3600.0;
        let volume = self.thrown.mass().value() / SoilKind::Loam.params().bank_density.value();
        let (rate, watts) = if hours > 0.0 { (volume / hours, self.effort / self.worked) } else { (0.0, 0.0) };
        let each = if self.fulls > 0 { self.thrown.mass().value() / f64::from(self.fulls) } else { 0.0 };
        format!(
            "shovel: stroke {}, {doing}; {:.1} kg on it; {each:.1} kg a stroke, {rate:.2} m3 an hour, {watts:.0} W of work",
            self.stroke + 1,
            self.shovel.load().soil().mass().value(),
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a digger")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a digger")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.effort);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// PER-20, by its first fifteen strokes: in loam at ten a minute, hands and a boot no stronger than a person's dig 0.5 to
    /// 1.5 m³ of bank an hour, no tick of soil is lost, and the bench goes on from its save bit for bit. (All sixty dig
    /// 1.17 m³ an hour.)
    #[test]
    fn a_person_s_strength_digs_what_a_person_digs() {
        let mut site = bench();
        for frame in 0..15 * 360 {
            let _ = site.frame();
            assert!(frame % 60 != 0 || site.balanced());
        }
        assert!(site.balanced() && site.world.faults() == 0);
        let hourly = site.terrain().world().dug().unwrap().mass().value() / 1750.0 * 40.0;
        assert!((0.5..=1.5).contains(&hourly), "{hourly} m³ an hour: {}", site.describe().join(""));
        let mut twin = bench();
        twin.load(&site.save().unwrap()).unwrap();
        for _ in 0..120 {
            let _ = (site.frame(), twin.frame());
        }
        assert_eq!(site.hash(), twin.hash());
    }
}
