//! What the bank holds together with down a face, by the water and the frost in it (`terrain.md` §3.6, §4.3): the weather's in the topsoil, the
//! macro ground's own moisture under it, and all its pores full under the water table and where open water stands or has just stood.

use kn_terrain_soil::{Condition, SoilKind, TOPSOIL, repose};
use kn_units::{Meters, Pascals, Radians};

use super::World;
use crate::coord::{BlockKey, CellPos, PatchKey, UNIT};
use crate::patch::Depths;
use crate::relax::loose_units;

/// How many steps of its moisture byte a cell's soil changes by before its faces are looked at again: 3 % of its pores, under 7 % of a
/// clay's cohesion.
const NOTICED: u8 = 8;

/// The angle a heap frozen at its top stands at: a damp heap's, since its water is ice and neither runs nor lets go. (What is dumped on
/// frozen ground slides to it as well, which it would thawed too.)
const CRUST: f64 = 45.0 * core::f64::consts::PI / 180.0;

/// The moisture byte that ground has to fall under before it is no longer full: 3 % of its pores empty, the step its faces are looked at again
/// on.
const FULL: u8 = 248;

/// What a bank holds together with, layer by layer from its surface down.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Held {
    /// How deep each layer's foot lies, m, the last one's without end, its cohesion, Pa, and the slope of its friction.
    layers: [[f64; 3]; 5],
}

impl Held {
    /// The mean cohesion, Pa, and slope of friction between two depths, m.
    pub(crate) fn mean(&self, [top, foot]: [f64; 2]) -> (f64, f64) {
        let top = top.max(0.0);
        let foot = foot.max(top + 1e-3);
        let (mut from, mut cohesion, mut slope) = (top, 0.0, 0.0);
        for [end, holds, rubs] in self.layers {
            let to = end.clamp(top, foot);
            cohesion += (to - from) * holds;
            slope += (to - from) * rubs;
            from = to;
        }
        (cohesion / (foot - top), slope / (foot - top))
    }
}

impl World {
    /// The cohesion and friction of `cell`'s bank, of `kind`, on the mean between two depths under its surface.
    #[must_use]
    pub fn hold(&self, cell: CellPos, kind: SoilKind, [top, foot]: [Meters; 2]) -> (Pascals, Radians) {
        let (cohesion, slope) = self.held(cell, kind).mean([top.value(), foot.value()]);
        (Pascals::new(cohesion), Radians::new(libm::atan(slope)))
    }

    /// What `cell`'s bank, of `kind`, holds together with from its surface down.
    pub(crate) fn held(&self, cell: CellPos, kind: SoilKind) -> Held {
        self.held_over(cell, kind, if self.flooded(cell) > 0.0 { 0.0 } else { f64::INFINITY })
    }

    /// [`Self::held`], every pore full from `drowned` metres under the surface down, and under the water table.
    pub(crate) fn held_over(&self, cell: CellPos, kind: SoilKind, drowned: f64) -> Held {
        let state = self.condition(cell);
        let deep = f64::from(self.ground.base_moisture(cell)) / 255.0;
        let drowned = self.table(cell).map_or(drowned, |t| drowned.min((self.surface(cell) - t.value()).max(0.0)));
        let mut ends = [TOPSOIL.value(), state.thawed.value(), state.frozen.value(), drowned, f64::INFINITY];
        ends.sort_unstable_by(f64::total_cmp);
        let mut from = 0.0;
        let layers = ends.map(|to| {
            let middle = if to.is_finite() { 0.5 * (from + to) } else { from + 1.0 };
            from = to;
            let saturation = match middle {
                d if d > drowned => 1.0,
                d if d < TOPSOIL.value() => state.saturation,
                _ => deep,
            };
            let hard = middle > state.thawed.value() && middle < state.frozen.value();
            let frozen = Meters::new(if hard { f64::INFINITY } else { 0.0 });
            let layer = Condition { saturation, frozen, thawed: Meters::new(0.0), chill: state.chill };
            let soil = layer.soil(kind, Meters::new(1.0));
            [to, soil.cohesion.value(), libm::tan(soil.friction.value())]
        });
        Held { layers }
    }

    /// How deep the loose soil lies on `cell`.
    #[must_use]
    pub fn loose_deep(&self, cell: CellPos) -> Meters {
        Meters::new(loose_units(self.loose_ticks(cell)) * UNIT.value())
    }

    /// The angle that `deep` of loose soil, mostly of `kind`, lies at on `cell`: what the weather has wetted lies as flat as its water has it
    /// ([`repose`]), the core under it at the ground's own moisture (`terrain.md` §3.6). Frozen at its top with water in it, it stands as
    /// steep as a damp one.
    #[must_use]
    pub fn lies(&self, cell: CellPos, kind: SoilKind, deep: Meters) -> Radians {
        if kind != SoilKind::Snow && self.moisture(cell) > 0 && self.condition(cell).hard() {
            return Radians::new(CRUST.max(kind.params().repose.value()));
        }
        let part = |byte: u8| libm::tan(repose(kind, f64::from(byte) / 255.0).value());
        let (skin, core) = (part(self.moisture(cell)), part(self.ground.base_moisture(cell)));
        let wetted = if deep > TOPSOIL { TOPSOIL.value() / deep.value() } else { 1.0 };
        Radians::new(libm::atan(core + (skin - core) * wetted))
    }

    /// Whether neither water nor frost has changed what `kind` holds together with at `cell` from what it does in its own state.
    #[must_use]
    pub fn plain(&self, cell: CellPos, kind: SoilKind) -> bool {
        let (own, state) = (kind.params(), self.condition(cell));
        let deep = Condition::wet(f64::from(self.ground.base_moisture(cell)) / 255.0);
        let same = |c: Condition| {
            let soil = c.soil(kind, TOPSOIL);
            soil.cohesion == own.cohesion && soil.friction == own.friction
        };
        self.flooded(cell) <= 0.0
            && self.table(cell).is_none()
            && state.frozen.value() <= 0.0
            && same(state)
            && same(deep)
    }

    /// Sets the moisture byte and the frost of `cell`, and has its patch's faces and its loose soil looked at where that has changed what
    /// they hold by.
    pub fn set_ground(&mut self, cell: CellPos, moisture: u8, depths: Depths) {
        let key = PatchKey::of(cell);
        let Some(patch) = self.patches.get_mut(key) else { return };
        let was = (patch.moisture_frost(cell), patch.depths(cell));
        patch.set_ground(cell, moisture, depths);
        if moisture < FULL && patch.soaked_mm(cell) > 0 {
            patch.soak(cell, 0);
        }
        let wetter = was.0.is_some_and(|(byte, _)| byte / NOTICED != moisture / NOTICED);
        let centimetres = |d: Depths| (d.frozen / 10_000_000, d.thawed / 10_000_000);
        if wetter || centimetres(was.1) != centimetres(depths) {
            self.unsettle(key);
        }
        let hard = |d: Depths| d.frozen > 0 && d.thawed == 0;
        if wetter || (hard(was.1) && !hard(depths)) {
            self.wake(BlockKey::of(cell));
        }
    }
}
