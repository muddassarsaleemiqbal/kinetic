//! A pad pressed into the ground by a set load: a plate on a Bevameter's ram, a crane's outrigger, a cribbing mat.
//!
//! The pad is a light body on a flat shoe (`kn_couple_terrain::Shoe::new`), so it sinks on Bekker's curve for its
//! width, keeps the rut it pressed and remembers the pressure (`terrain.md` §6.2). Rows hold it level and in place
//! across the ground, as a test rig's guides would. It is pressed one of two ways:
//! - **by load**, a ram pushing with the load set over time and no faster than 5 cm/s (an outrigger or a mat taking a
//!   crane's load as its jacks lower it): the pad goes where the soil lets it, and on through it, slowly, where the
//!   load passes the bearing capacity, until it meets the bedrock;
//! - **by depth**, a ram driving it to a set sinkage over time at no more than 5 cm/s, the soil's pressure read off it
//!   (a Bevameter's plate penetration test, Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.2): the reading
//!   follows Bekker's curve on soil the plate has not pressed, falls to nothing when the plate is drawn back (no
//!   rebound: rigid unloading, sand's being 2 mm, `docs/decisions.md` §778) and picks up the curve again where the plate passes its old depth.
//!
//! The pad is light (100 kg/m³, as a rig of light alloy and air), so its own weight barely shows beside the load.

use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, Material, Pose, RowSide, Shape, World};
use kn_terrain::Commit;
use kn_terrain_soil::{Ledger, SoilKind, wetted};
use kn_terrain_world::World as Ground;
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals};

use super::super::{Machine, Trace};
use super::stands;
use crate::Hasher;
use crate::save::part;
use kn_couple_terrain::Shoe;

/// The ram's top speed, m/s, and how fast it closes on its set depth, per second: slow enough that the pad's own
/// inertia is nothing.
const RAM: f64 = 0.05;
const CLOSE: f64 = 4.0;
/// Steps between two readings of a plate's curve, 24 a second, and the points its hand curve is drawn with.
pub(super) const READ: u32 = 10;
pub(super) const POINTS: u32 = 40;
/// The pad's density, kg/m³.
const DENSITY: f64 = 100.0;
/// The guides' cap: far above any load, so they hold.
const GUIDE: f64 = 1e8;
/// The pad's thickness, m.
const THICK: f64 = 0.1;

/// A load or a depth over time: `(time, value)` points, held after the last.
pub(super) type Schedule = Vec<(f64, f64)>;

/// How the pad is pressed: by a load over time, N, or to a depth over time, m.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) enum Control {
    Load(Schedule),
    Depth(Schedule),
}

/// `schedule`'s value at `t`, linear between its points.
fn value_at(schedule: &Schedule, t: f64) -> f64 {
    let mut last = (0.0, 0.0);
    for &(at, f) in schedule {
        if t <= at {
            let span = at - last.0;
            return if span > 0.0 { last.1 + (f - last.1) * (t - last.0) / span } else { f };
        }
        last = (at, f);
    }
    last.1
}

/// A pressed pad.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Press {
    label: String,
    kind: SoilKind,
    /// The soil's saturation, 0 to 1, for Bekker's sinkage beside the pad's.
    saturation: f64,
    body: BodyId,
    shoe: Shoe,
    size: [f64; 2],
    /// The ram, then the guides: along x and z, and about x, y and z.
    rows: [ExternalRowId; 6],
    control: Control,
    time: f64,
    /// The load or depth set this step (N or m), the ground's support over the last step, N, and the pad's sinkage, m.
    load: f64,
    support: f64,
    sunk: f64,
    /// A plate's sinkage, cm, and pressure, kPa, every [`READ`] steps of its schedule.
    log: Vec<[f64; 2]>,
}

impl Press {
    /// How far the pad's bottom stands below the ground's first surface (0), m.
    fn sunk(&self, world: &World) -> f64 {
        world.pose(self.body).map_or(0.0, |p| 0.5 * THICK - p.position.y)
    }
}

impl Machine for Press {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        self.time += world.settings().step.value();
        let ram = match &self.control {
            Control::Load(schedule) => {
                self.load = value_at(schedule, self.time);
                (-RAM, self.load)
            }
            Control::Depth(schedule) => {
                self.load = value_at(schedule, self.time);
                ((CLOSE * (self.sunk(world) - self.load)).clamp(-RAM, RAM), GUIDE)
            }
        };
        if let Some(pose) = world.pose(self.body) {
            let rows = [
                (DVec3::Y, DVec3::ZERO, ram.0, ram.1),
                (DVec3::X, DVec3::ZERO, 0.0, GUIDE),
                (DVec3::Z, DVec3::ZERO, 0.0, GUIDE),
                (DVec3::ZERO, DVec3::X, 0.0, GUIDE),
                (DVec3::ZERO, DVec3::Y, 0.0, GUIDE),
                (DVec3::ZERO, DVec3::Z, 0.0, GUIDE),
            ];
            for (row, (force, moment, rate, cap)) in self.rows.iter().zip(rows) {
                let side = [RowSide::Body { body: self.body, force, point: pose.position, moment }];
                let _ = world.set_external_row_sides(*row, &side)
                    && world.set_external_row(*row, ExternalKind::Bounded { cap, slope: 0.0, rate });
            }
        }
        let _ = self.shoe.prepare(world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        self.support = self.shoe.force(world).map_or(0.0, |f| f.value());
        self.sunk = self.sunk(world);
        if let Control::Depth(schedule) = &self.control
            && schedule.last().is_some_and(|&(end, _)| self.time <= end)
            && due(self.time / world.settings().step.value())
        {
            self.log.push([100.0 * self.sunk, self.support / (self.size[0] * self.size[1]) / 1e3]);
        }
        out.extend(self.shoe.commits(world, ground));
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    /// Its pressure and sinkage beside Bekker's for its width on its virgin soil (Wong 2008, eq. 2.5;
    /// `kn_terrain_soil::wetted`), and the pressure at which the soil fails in bearing
    /// at its depth (`q_u`). Pressed by load, the
    /// sinkage Bekker's equation gives at its pressure; pressed by depth, the pressure it gives at its sinkage, no more
    /// than `q_u`. The two agree while it presses soil it has not pressed before, and part when it is drawn back,
    /// where the soil keeps its rut.
    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        if let Some(pad) = world.pose(self.body) {
            stands::pressing(pad.position + DVec3::Y * (0.5 * THICK), self.size, out);
        }
    }

    fn describe(&self) -> String {
        let area = self.size[0] * self.size[1];
        let p = self.support / area;
        let width = Meters::new(self.size[0].min(self.size[1]));
        let law = wetted(self.kind, self.saturation);
        let most = self.shoe.capacity().value();
        let (kpa, cm) = (p / 1e3, 100.0 * self.sunk);
        match self.control {
            Control::Load(_) => {
                let bekker = 100.0 * law.sinkage(width, Pascals::new(p)).value();
                format!(
                    "{}: {kpa:.1} kPa (fails at {:.0}), sunk {cm:.1} cm, Bekker {bekker:.1} cm",
                    self.label,
                    most / 1e3
                )
            }
            Control::Depth(_) => {
                let bekker = law.pressure(width, Meters::new(self.sunk.max(0.0))).value().min(most) / 1e3;
                format!(
                    "{}: sunk {cm:.1} cm, {kpa:.1} kPa, Bekker {bekker:.1} kPa (fails at {:.0})",
                    self.label,
                    most / 1e3
                )
            }
        }
    }

    /// A plate's pressure against its sinkage, beside Bekker's as [`Machine::describe`] gives it.
    fn trace(&self) -> Option<Trace> {
        let Control::Depth(schedule) = &self.control else { return None };
        let deep = schedule.iter().map(|&(_, z)| z).fold(0.0, f64::max);
        let width = Meters::new(self.size[0].min(self.size[1]));
        let law = wetted(self.kind, self.saturation);
        let most = self.shoe.capacity().value();
        let by_hand = (0..=POINTS)
            .map(|k| f64::from(k) / f64::from(POINTS))
            // Closer together where Bekker's curve starts steep.
            .map(|s| deep * s * s)
            .map(|z| [100.0 * z, law.pressure(width, Meters::new(z)).value().min(most) / 1e3])
            .collect();
        let name = format!("{} pressed", self.label);
        Some(Trace { name, axes: ["depth, cm", "pressure, kPa"], measured: self.log.clone(), by_hand })
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a press")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        *self = part::read(bytes, "a press")?;
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.load);
    }
}

/// Whether step `n`, whole to rounding, is one a reading is taken on.
pub(super) fn due(n: f64) -> bool {
    let read = f64::from(READ);
    libm::round(n) - read * libm::floor(libm::round(n) / read) < 0.5
}

/// What a pad stands on and how it is pressed: its label, the soil and its saturation, its centre (x, z), m, its size
/// along x and z, m, and its load or depth over time.
pub(super) struct Spec {
    pub(super) label: String,
    pub(super) kind: SoilKind,
    pub(super) saturation: f64,
    pub(super) at: [f64; 2],
    pub(super) size: [f64; 2],
    pub(super) control: Control,
}

/// The pad of `spec`, numbered `id`, resting on the flat ground.
pub(super) fn press(world: &mut World, id: u32, spec: Spec) -> Option<Press> {
    let Spec { label, kind, saturation, at, size, control } = spec;
    let centre = DVec3::new(at[0], 0.5 * THICK, at[1]);
    let shape = Shape::cuboid(DVec3::new(size[0], THICK, size[1]));
    let material = Material { density: KilogramsPerCubicMeter::new(DENSITY), ..Material::STEEL };
    let body = world.add_body(&BodyDesc::dynamic(shape, material, Pose::at(centre))).ok()?;
    let local = DVec3::new(0.0, -0.5 * THICK, 0.0);
    let shoe = Shoe::new(world, (body, id), local, size.map(Meters::new)).ok()?;
    let row = |world: &mut World, force: DVec3, moment: DVec3, cap: f64| {
        let side = [RowSide::Body { body, force, point: centre, moment }];
        world.add_external_row(&side, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }).ok()
    };
    let rows = [
        row(world, DVec3::Y, DVec3::ZERO, 0.0)?,
        row(world, DVec3::X, DVec3::ZERO, GUIDE)?,
        row(world, DVec3::Z, DVec3::ZERO, GUIDE)?,
        row(world, DVec3::ZERO, DVec3::X, GUIDE)?,
        row(world, DVec3::ZERO, DVec3::Y, GUIDE)?,
        row(world, DVec3::ZERO, DVec3::Z, GUIDE)?,
    ];
    let time = 0.0;
    let (load, support, sunk) = (0.0, 0.0, 0.0);
    Some(Press { label, kind, saturation, body, shoe, size, rows, control, time, load, support, sunk, log: Vec::new() })
}
