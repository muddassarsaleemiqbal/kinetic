//! What the bank holds together with down a face, by the water and the frost in it (`terrain.md` §3.6, §4.3): the weather's in the topsoil, the
//! macro ground's own moisture under it, and all its pores full under the water table and where open water stands or has just stood.

use std::sync::LazyLock;

use kn_terrain_soil::{Condition, SoilKind, TOPSOIL, repose};
use kn_units::{Meters, Pascals, Radians};

use super::World;
use crate::cave::Stir;
use crate::coord::{BLOCK_CELLS, BlockKey, CellPos, PatchKey, UNIT};
use crate::patch::{Depths, FinePatch};

/// How many steps of its moisture byte a cell's soil changes by before its faces are looked at again: 3 % of its pores, under 7 % of a
/// clay's cohesion.
const NOTICED: u8 = 8;

/// The angle a heap frozen at its top stands at: a damp heap's, since its water is ice and neither runs nor lets go. (What is dumped on
/// frozen ground slides to it as well, which it would thawed too.)
const CRUST: f64 = 45.0 * core::f64::consts::PI / 180.0;

/// The moisture byte that ground has to fall under before it is no longer full: 3 % of its pores empty, the step its faces are looked at again
/// on.
const FULL: u8 = 248;

/// How steep loose soil lies.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum Slope {
    /// By an angle, rad.
    Stiff(f64),
    /// By a rise over a run.
    Rises(f64),
}

impl Slope {
    /// Its angle.
    pub(crate) fn angle(self) -> Radians {
        Radians::new(match self {
            Self::Stiff(angle) => angle,
            Self::Rises(slope) => libm::atan(slope),
        })
    }
}

/// The slope each kind lies at by each moisture byte ([`repose`]), found once.
pub(crate) fn lies_table() -> &'static [[f64; 256]; 8] {
    static TABLE: LazyLock<[[f64; 256]; 8]> = LazyLock::new(|| {
        let mut out = [[0.0; 256]; 8];
        for (row, kind) in out.iter_mut().zip(SoilKind::ALL) {
            for (slope, byte) in row.iter_mut().zip(0..=u8::MAX) {
                *slope = libm::tan(repose(kind, f64::from(byte) / 255.0).value());
            }
        }
        out
    });
    &TABLE
}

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
        // Under the bank's own top, whatever loose soil lies on it.
        let drowned = self.table(cell).map_or(drowned, |t| {
            let top = i32::try_from(self.solid_units(cell)).map_or(0.0, f64::from) * UNIT.value();
            drowned.min((top - t.value()).max(0.0))
        });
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
        Meters::new(self.loose_high(cell) * UNIT.value())
    }

    /// The angle that `deep` of loose soil, mostly of `kind`, lies at on `cell`: what the weather has wetted lies as flat as its water has it
    /// ([`repose`]), the core under it at the ground's own moisture (`terrain.md` §3.6). Frozen at its top with water in it, it stands as
    /// steep as a damp one.
    #[must_use]
    pub fn lies(&self, cell: CellPos, kind: SoilKind, deep: Meters) -> Radians {
        self.wetness(cell).slope(cell, kind, deep).angle()
    }

    /// [`Self::lies`] to be asked for along some way, a block's moisture looked up once and an angle worked out once where the soil lies alike.
    #[must_use]
    pub const fn lying(&self) -> Lying<'_> {
        Lying { world: self, at: None, last: [None; 8] }
    }

    /// What makes loose soil lie as it does in the block of `cell`: its patch, and the ground's own moisture, which is one for all of it.
    pub(crate) fn wetness(&self, cell: CellPos) -> Wetness<'_> {
        Wetness { world: self, patch: self.patches.get(PatchKey::of(cell)), base: self.ground.base_moisture(cell) }
    }
}

/// How steep the loose soil lies at one cell after another ([`World::lying`]).
#[derive(Clone, Copy)]
pub struct Lying<'a> {
    world: &'a World,
    /// The column and the row of blocks the last cell lay in, with its block's moisture.
    at: Option<([i64; 2], Wetness<'a>)>,
    /// The slope each kind lay at when last asked for, with its angle's tangent.
    last: [Option<(Slope, f64)>; 8],
}

impl Lying<'_> {
    /// The tangent of [`World::lies`].
    pub fn tangent(&mut self, cell: CellPos, kind: SoilKind, deep: Meters) -> f64 {
        let block = [cell.x, cell.z].map(|at| at.div_euclid(BLOCK_CELLS));
        let wetness = match self.at {
            Some((was, wetness)) if was == block => wetness,
            _ => self.at.insert((block, self.world.wetness(cell))).1,
        };
        let slope = wetness.slope(cell, kind, deep);
        let tangent = |slope: Slope| libm::tan(slope.angle().value());
        match self.last.get_mut(kind.index()) {
            Some(Some((was, tangent))) if *was == slope => *tangent,
            Some(last) => last.insert((slope, tangent(slope))).1,
            None => tangent(slope),
        }
    }
}

/// See [`World::wetness`].
#[derive(Clone, Copy)]
pub(crate) struct Wetness<'a> {
    world: &'a World,
    patch: Option<&'a FinePatch>,
    base: u8,
}

impl Wetness<'_> {
    /// [`World::lies`] on `cell` of its block, as it is found.
    pub(crate) fn slope(&self, cell: CellPos, kind: SoilKind, deep: Meters) -> Slope {
        let (patch, base) = (self.patch, self.base);
        let moisture = patch.and_then(|p| p.moisture_frost(cell)).map_or(base, |(m, _)| m);
        let frozen = patch.is_some_and(|p| p.depths(cell).frozen > 0);
        if frozen && kind != SoilKind::Snow && moisture > 0 && self.world.condition(cell).hard() {
            return Slope::Stiff(CRUST.max(kind.params().repose.value()));
        }
        let row = lies_table().get(kind.index());
        let part = |byte: u8| row.and_then(|r| r.get(usize::from(byte))).copied().unwrap_or(0.0);
        let (skin, core) = (part(moisture), part(base));
        let wetted = if deep > TOPSOIL { TOPSOIL.value() / deep.value() } else { 1.0 };
        Slope::Rises(core + (skin - core) * wetted)
    }
}

impl World {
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
        let [faces, soil] = change(patch, cell, moisture, depths);
        if faces && let Some(stir) = self.unstable.get_or_insert_with(key, Stir::default) {
            stir.weaken_at(cell);
        }
        if soil {
            self.wake(BlockKey::of(cell));
        }
    }

    /// Lays on each of the patches `each`, in key order, what the weather has made of its cells ([`Self::set_ground`]), the patches at once.
    pub fn lay_grounds(&mut self, each: &[(PatchKey, Vec<Laid>)]) {
        let keys: Vec<PatchKey> = each.iter().filter(|(_, cells)| !cells.is_empty()).map(|(key, _)| *key).collect();
        let lay = |key: PatchKey, patch: &mut FinePatch| {
            let (mut faces, mut soil) = (Stir::default(), Vec::new());
            let at = each.binary_search_by_key(&key, |e| e.0).ok();
            for laid in at.and_then(|at| each.get(at)).map_or(&[][..], |e| &e.1) {
                let [looked, wakes] = change(patch, laid.cell, laid.moisture, laid.depths);
                if looked {
                    faces.weaken_at(laid.cell);
                }
                let block = BlockKey::of(laid.cell);
                if wakes && !soil.contains(&block) {
                    soil.push(block);
                }
                patch.set_puddle_nm(laid.cell, laid.puddle_nm);
                if let Some(pressure) = laid.pressure {
                    patch.remould(laid.cell, |_| pressure);
                }
            }
            (key, faces, soil)
        };
        for (key, faces, soil) in self.patches.par_pick_mut(&keys, 10, lay).into_iter().flatten() {
            if faces != Stir::default()
                && let Some(stir) = self.unstable.get_or_insert_with(key, Stir::default)
            {
                stir.join(&faces);
            }
            soil.into_iter().for_each(|block| self.wake(block));
        }
    }
}

/// What a tick of the weather leaves of a cell.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Laid {
    /// The cell.
    pub cell: CellPos,
    /// Its moisture byte, and the rest of its water and its frost.
    pub moisture: u8,
    /// The water and frost in its ground.
    pub depths: Depths,
    /// The water standing on it, nm.
    pub puddle_nm: u32,
    /// The pressure it remembers from now on, where that has changed and it remembers any.
    pub pressure: Option<Pascals>,
}

impl Laid {
    /// Whether `patch` has its cell so already.
    #[must_use]
    pub fn is_on(&self, patch: &FinePatch) -> bool {
        patch.moisture_frost(self.cell) == Some((self.moisture, self.depths.frost_cm()))
            && patch.depths(self.cell) == self.depths
            && patch.puddle_nm(self.cell) == Some(self.puddle_nm)
            && self.pressure.is_none()
            && (self.moisture >= FULL || patch.soaked_mm(self.cell) == 0)
    }
}

/// Sets the moisture byte and the frost of `cell` in its `patch`: whether its patch's faces, and its loose soil, are to be looked at for it.
fn change(patch: &mut FinePatch, cell: CellPos, moisture: u8, depths: Depths) -> [bool; 2] {
    let was = (patch.moisture_frost(cell), patch.depths(cell));
    patch.set_ground(cell, moisture, depths);
    if moisture < FULL && patch.soaked_mm(cell) > 0 {
        patch.soak(cell, 0);
    }
    let wetter = was.0.is_some_and(|(byte, _)| byte / NOTICED != moisture / NOTICED);
    let centimetres = |d: Depths| (d.frozen / 10_000_000, d.thawed / 10_000_000);
    let hard = |d: Depths| d.frozen > 0 && d.thawed == 0;
    [wetter || centimetres(was.1) != centimetres(depths), wetter || (hard(was.1) && !hard(depths))]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::macro_tile::MacroMap;
    use crate::strata::Strata;

    /// Clay with its water a metre down holds the same between one metre and two whether or not half a metre of loose soil lies on it, and less than dry clay.
    #[test]
    fn a_heap_on_the_bank_leaves_its_water_where_it_stands() {
        let mut world = World::new(MacroMap::flat(0, Strata::new(&[(SoilKind::Clay, 125_000)])));
        let cell = CellPos::new(3, 3);
        let under = |w: &World| w.hold(cell, SoilKind::Clay, [1.0, 2.0].map(Meters::new));
        let dry = under(&world);
        world.make(PatchKey::of(cell));
        world.set_tables(vec![(PatchKey::of(cell), Meters::new(-1.0))]);
        let wet = under(&world);
        let half_a_metre = SoilKind::Clay.params().loose_density.value() * 0.5 / UNIT.value();
        assert!(world.deposit(
            cell,
            SoilKind::Clay,
            crate::relax::floor_u64(half_a_metre).unwrap().try_into().unwrap()
        ));
        assert_eq!(under(&world), wet);
        assert!(wet.0 < dry.0, "{wet:?} {dry:?}");
    }
}
