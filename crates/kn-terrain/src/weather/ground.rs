//! The weather in the ground itself (`terrain.md` §3.6): each cell's topsoil soaks, drains and dries, and frost goes down into it and comes out.
//!
//! The topsoil is one layer of water ([`SoilWater`]). What stands on it soaks in as fast as Green and Ampt's front takes it, what it holds over its
//! field capacity drains, and what the air asks beyond the water standing on it comes out of it.
//!
//! Frost goes down by Stefan's equation from the bare ground's own temperature, through whatever snow lies on it (Yen's conductivity, "Review of
//! thermal properties of snow, ice and sea ice", CRREL Report 81-10, 1981: `2.224 ρ^1.885`), and thaws from the top once the snow is gone. Frozen ground takes no
//! water in and lets none out. Thawed on top it takes some, but it cannot drain through the frost under it: the mud season.
//! A thawed top that freezes again does so as fast as a 4 cm crust would thicken, the mean of the first night's, and no crust is kept over thawed soil: an
//! estimate.

use kn_terrain_soil::{MELTING_POINT, SoilKind, SoilWater, TOPSOIL, conductivity, front_advance};
use kn_terrain_world::{Depths, SnowCover};
use kn_units::{Kelvin, Meters, MetersPerSecond, Seconds};

use super::tick::nanometres;

/// How thick the crust is that a thawed top freezes again under.
const CRUST: Meters = Meters::new(0.04);
/// The least water, by volume, the frost line has to freeze on its way: ground is never drier than this under its skin.
const LEAST_WATER: f64 = 0.02;

/// One cell's ground and what stands on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Cell {
    pub kind: SoilKind,
    pub moisture: u8,
    pub depths: Depths,
    pub standing: u32,
    pub snow: SnowCover,
}

/// What a tick of weather does to a cell.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Falls {
    /// Rain, and what open water would lose to the air, nm.
    pub rain: u32,
    pub evaporation: u32,
    /// The bare ground's temperature, where the weather gives one.
    pub skin: Option<Kelvin>,
    pub dt: Seconds,
}

impl Cell {
    /// The cell after `falls`; as it was for snow, which has no pores to soak.
    pub fn weathered(mut self, falls: &Falls) -> Self {
        let Some(soil) = SoilWater::of(self.kind) else { return self };
        if let Some(skin) = falls.skin {
            self.freeze(soil, skin, falls.dt);
        }
        self.soak(soil, falls);
        self
    }

    fn soak(&mut self, soil: &SoilWater, falls: &Falls) {
        let step = nanometres(MetersPerSecond::new(soil.full().value() / 255.0), Seconds::new(1.0)).max(1);
        let full = step * 255;
        let mut held = (u32::from(self.moisture) * step).saturating_add_signed(self.depths.damp).min(full);
        let saturation = f64::from(held) / f64::from(full);
        let frost = self.depths.frozen > 0;
        let hard = frost && self.depths.thawed == 0;
        let mut standing = self.standing.saturating_add(falls.rain);
        if !frost {
            held -= nanometres(soil.draining(saturation), falls.dt).min(held);
        }
        if !hard {
            // Over frozen ground only the pores of what has thawed fill: what is frozen under it is taken to have drained before it froze.
            let deep = (f64::from(self.depths.thawed) * 1e-9 / TOPSOIL.value()).min(1.0);
            let open = if frost { deep + (1.0 - deep) * soil.field / soil.porosity } else { 1.0 };
            let most = nanometres(MetersPerSecond::new(f64::from(full) * 1e-9 * open), Seconds::new(1.0));
            let room = most.saturating_sub(held);
            let soaked = nanometres(soil.intake(saturation), falls.dt).min(standing).min(room);
            standing -= soaked;
            held += soaked;
        }
        let off = falls.evaporation.min(standing);
        standing -= off;
        if !hard {
            let asked = f64::from(falls.evaporation - off) * soil.drying(f64::from(held) / f64::from(full));
            held -= nanometres(MetersPerSecond::new(asked * 1e-9), Seconds::new(1.0)).min(held);
        }
        self.standing = standing;
        self.moisture = u8::try_from((held + step / 2) / step).unwrap_or(u8::MAX);
        self.depths.damp = held.cast_signed() - (u32::from(self.moisture) * step).cast_signed();
    }

    fn freeze(&mut self, soil: &SoilWater, skin: Kelvin, dt: Seconds) {
        let degrees = skin.value() - MELTING_POINT.value();
        let wet = f64::from(self.moisture) / 255.0;
        let water = (wet * soil.porosity).max(LEAST_WATER);
        let through = |frozen: bool| conductivity(self.kind, wet, frozen).unwrap_or(0.0);
        let on = |from: u32, by: Meters| {
            from.saturating_add(nanometres(MetersPerSecond::new(by.value()), Seconds::new(1.0)))
        };
        // How far a front gets this tick from `depth` under the surface.
        let gets = |depth: Meters, degrees: f64, k: f64| front_advance(depth, degrees, k, water, dt) - depth;
        let Depths { frozen, thawed, .. } = self.depths;
        let metres = |nm: u32| Meters::new(f64::from(nm) * 1e-9);
        if degrees < 0.0 {
            let k = through(true);
            if thawed > 0 {
                let back = on(0, gets(CRUST, -degrees, k));
                self.depths.thawed = thawed.saturating_sub(back);
            } else {
                // The snow over it is worth the frozen ground that would hold the heat as well.
                let blanket = self.snow.depth().value() * k / snow_conductivity(self.snow);
                self.depths.frozen = on(frozen, gets(metres(frozen) + Meters::new(blanket), -degrees, k));
            }
        } else if frozen > 0 && self.snow.mm == 0 {
            let down = on(thawed, gets(metres(thawed), degrees, through(false)));
            if down >= frozen {
                (self.depths.frozen, self.depths.thawed) = (0, 0);
            } else {
                self.depths.thawed = down;
            }
        }
    }
}

/// Yen's conductivity of snow by its density, W/(m·K).
fn snow_conductivity(snow: SnowCover) -> f64 {
    2.223_62 * libm::pow(snow.density().value() * 1e-3, 1.885)
}

#[cfg(test)]
mod tests;
