//! Snow lying loose and open water ([`Skimmed`]), and the field of dry, loose silt the light helicopter settles over, and the dust its wash raises off it (`kn_couple_dust`).

use kn_atmo::wake::DownwashEmitter;
use kn_couple_air_water::Wash;
use kn_couple_dust::{Blows, Dust, Skim};
use kn_dust::{Cloud, Skin};
use kn_math::DVec3;
use kn_terrain_soil::SoilKind;
use kn_terrain_world::{CellPos, MacroMap, PATCH_CELLS, PatchKey, Strata, World as Ground};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Seconds};
use kn_weather_surface::drift;

use super::{GRAVITY, LightHelicopter};

/// The field, 48 m square: patches of 4 m either side of the middle.
const PATCHES: i64 = 6;
/// The silt lying loose on it, ticks a cell, over 5 m of the same, and the ticks in a metre.
const LOOSE: u64 = 1_000;
const DEEP: i64 = 5;
const METRE: i64 = 25_000;
/// Where the pilot's eyes are over the fuselage's middle, m.
const EYES: f64 = 0.3;
/// A picture's time, s.
const FRAME: Seconds = Seconds::new(1.0 / 60.0);

/// The snow and the water stand this high over the ground that the helicopter's world has, m.
const LEVEL: f64 = 0.06;
/// The wind that sets snow drifting that fell an hour ago, dry, m/s 10 m up: the least that Li & Pomeroy (*J. Applied Meteorology* 36, 1997) saw do it, 4 to 11.
const FRESH: MetersPerSecond = MetersPerSecond::new(4.0);
/// Salt water, kg/m³.
const SEA: f64 = 1_025.0;

/// Loose snow or open water under the helicopter, and what its wash tears off.
pub(super) struct Skimmed {
    skim: Skim,
    wet: bool,
}

impl Skimmed {
    pub(super) fn new(wet: bool) -> Self {
        let skin = if wet { Skin::Water } else { Skin::Powder(drift::friction(FRESH)) };
        Self { skim: Skim::new(skin, Meters::new(LEVEL)), wet }
    }

    /// A picture's time under `craft`.
    pub(super) fn frame(&mut self, craft: &LightHelicopter) {
        let (rotors, medium) = craft.blowing();
        let rotors: Vec<DownwashEmitter> = rotors.collect();
        let blows =
            Blows { wind: medium.wind, density: medium.density, rain: MetersPerSecond::new(0.0), rotors: &rotors };
        self.skim.step(&blows, FRAME);
    }

    pub(super) const fn cloud(&self) -> &Cloud {
        self.skim.cloud()
    }

    /// The water's height under `craft` at `(x, z)`, m, pressed down by its wash; none over snow.
    pub(super) fn water(&self, craft: &LightHelicopter, (x, z): (f64, f64)) -> Option<f64> {
        let mut wash = Wash::default();
        wash.read(&craft.world, [(&craft.main, craft.blowing().1)]);
        let weights = (craft.blowing().1.density, KilogramsPerCubicMeter::new(SEA));
        let level = Meters::new(LEVEL);
        let down = wash.dimple(DVec3::new(x, LEVEL, z), level, weights, GRAVITY);
        self.wet.then(|| LEVEL - down.value())
    }

    /// How much of the light from the surface `off` metres ahead of the fuselage at `at` reaches its pilot's eyes, and what hangs in the air there, g/m³.
    pub(super) fn hides(&self, at: DVec3, off: f64) -> [f64; 2] {
        let eyes = at + DVec3::Y * EYES;
        let ahead = DVec3::new(at.x + off, LEVEL, at.z);
        [self.skim.lets_through(ahead, eyes), 1e3 * self.skim.at(eyes).value()]
    }
}

/// The field and the dust over it.
pub(super) struct DryField {
    ground: Ground,
    dust: Dust,
}

impl DryField {
    pub(super) fn new() -> Self {
        let mut ground = Ground::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Silt, DEEP * METRE)])));
        for x in -PATCHES..PATCHES {
            (-PATCHES..PATCHES).for_each(|z| ground.make(PatchKey::at(x, z)));
        }
        let cells = PATCHES * PATCH_CELLS;
        for x in -cells..cells {
            (-cells..cells).for_each(|z| ground.deposit_wide(CellPos::new(x, z), SoilKind::Silt, LOOSE));
        }
        Self { ground, dust: Dust::default() }
    }

    /// A picture's time under `craft`.
    pub(super) fn frame(&mut self, craft: &LightHelicopter) {
        let (rotors, medium) = craft.blowing();
        let rotors: Vec<DownwashEmitter> = rotors.collect();
        let blows =
            Blows { wind: medium.wind, density: medium.density, rain: MetersPerSecond::new(0.0), rotors: &rotors };
        self.dust.step(&self.ground, &blows, &[], FRAME);
    }

    /// Its dust.
    pub(super) const fn cloud(&self) -> &Cloud {
        self.dust.cloud()
    }

    /// How much of the light from the ground `off` metres ahead of the fuselage at `at` reaches its pilot's eyes, and the dust
    /// the pilot breathes, g/m³.
    pub(super) fn browned(&self, at: DVec3, off: f64) -> Option<[f64; 2]> {
        let eyes = at + DVec3::Y * EYES;
        let ahead = DVec3::new(at.x + off, 0.0, at.z);
        Some([self.dust.lets_through(ahead, eyes), 1e3 * self.dust.at(&self.ground, eyes).value()])
    }
}
