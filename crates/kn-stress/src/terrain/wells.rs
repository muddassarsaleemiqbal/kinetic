//! Works on ground with water in it: the water under the site, and the pumps set in its pits.

use kn_couple_terrain::{Groundwater, Sump};
use kn_terrain::Terrain;
use kn_terrain_world::CellPos;
use kn_units::{CubicMeters, CubicMetersPerSecond, Meters, Seconds};

/// Physics steps between two of the ground water's: a second.
const EVERY: u64 = 240;
/// A site pump on a 2 in. hose: 26 m of water shut off and 710 L/min against nothing, the figures makers give for a petrol pump
/// of that size.
const SHUT: f64 = 26.0;
const FREE: f64 = 0.71 / 60.0;
/// Its strainer's inlet over the pit's floor, and how far round it the water in one step comes from, m.
const INLET: Meters = Meters::new(0.03);
const REACH: Meters = Meters::new(0.75);

/// A pump with its strainer in a pit and its hose out to a drain off the site.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pump {
    sump: Sump,
    /// The height of its hose's end.
    out: Meters,
    /// Whether it runs.
    pub on: bool,
    flow: f64,
    gone: f64,
}

impl Pump {
    /// One standing still, its strainer on the ground at `at` and its hose's end at the height `out`.
    #[must_use]
    pub const fn new(at: CellPos, out: Meters) -> Self {
        Self { sump: Sump { at, inlet: INLET, reach: REACH }, out, on: false, flow: 0.0, gone: 0.0 }
    }

    /// What it moves now.
    #[must_use]
    pub const fn flow(&self) -> CubicMetersPerSecond {
        CubicMetersPerSecond::new(self.flow)
    }

    /// What it has moved so far.
    #[must_use]
    pub const fn gone(&self) -> CubicMeters {
        CubicMeters::new(self.gone)
    }

    /// Where its strainer lies.
    #[must_use]
    pub const fn at(&self) -> CellPos {
        self.sump.at
    }

    /// A step of `dt`: the flow at which its head, falling as the flow's square, just lifts the water (White, *Fluid Mechanics*, 8th ed.,
    /// 2016, §11.3), as far as there is water over its strainer.
    fn step(&mut self, terrain: &mut Terrain, dt: Seconds) {
        let level = self.sump.level(terrain.world()).filter(|_| self.on);
        let lift = level.map_or(SHUT, |l| (self.out - l).value().max(0.0));
        let asked = FREE * (1.0 - lift / SHUT).max(0.0).sqrt() * dt.value();
        let took = self.sump.draw(terrain, CubicMeters::new(asked)).value();
        (self.flow, self.gone) = (took / dt.value(), self.gone + took);
    }
}

/// The water under a site and its pumps.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wells {
    ground: Groundwater,
    pumps: Vec<Pump>,
    steps: u64,
}

impl Wells {
    /// The water under the site round (`x`, `z`) of `terrain`, its table at `table`, with `pumps` in its pits.
    #[must_use]
    pub fn new(terrain: &mut Terrain, at: (Meters, Meters), table: Meters, pumps: Vec<Pump>) -> Option<Self> {
        let ground = Groundwater::new(terrain, at, table)?;
        ground.lay(terrain);
        Some(Self { ground, pumps, steps: 0 })
    }

    /// The water under the ground.
    #[must_use]
    pub const fn ground(&self) -> &Groundwater {
        &self.ground
    }

    /// The pumps.
    #[must_use]
    pub fn pumps(&self) -> &[Pump] {
        &self.pumps
    }

    /// Starts the pumps, or stops them where they run.
    pub fn switch(&mut self) {
        for pump in &mut self.pumps {
            pump.on = !pump.on;
        }
    }

    /// One step of `dt` after the terrain's.
    pub(super) fn step(&mut self, terrain: &mut Terrain, dt: Seconds) {
        self.steps = self.steps.wrapping_add(1);
        for pump in &mut self.pumps {
            pump.step(terrain, dt);
        }
        if self.steps.is_multiple_of(EVERY) {
            self.ground.step(terrain, Seconds::new(1.0));
        }
    }
}
