//! A cell's fill: its layers, and what the world does with them (`docs/decisions.md` §493).

use kn_terrain_soil::{Ledger, SoilKind};
use kn_units::KilogramsPerCubicMeter;

use super::roll::Rolled;
use crate::coord::{CellPos, PatchKey, UNIT};
use crate::relax::floor_u64;
use crate::save::RegionKey;
use crate::world::World;

/// Layers a cell holds at most; soil tilled onto a cell holding this many stays loose.
const MOST: usize = 8;

/// A layer of soil laid on a cell: `ticks` of `kind` standing `units` (40 µm) thick. One unit of soil at `ρ` kg/m³
/// weighs `ρ` ticks (`terrain.md` §2.4), so its density is `ticks / units`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Layer {
    /// Its soil.
    pub kind: SoilKind,
    /// Its mass, in ticks of 625 µg.
    pub ticks: u32,
    /// Its thickness, in 40 µm units: more than none.
    pub units: u32,
}

impl Layer {
    /// `ticks` of `kind` at its loose density, whole units of it, and the ticks left over; `None` where they make no
    /// unit.
    fn tilled(kind: SoilKind, ticks: u32) -> Option<(Self, u32)> {
        let rho = density(kind.params().loose_density.value())?;
        let units = ticks / rho;
        (units > 0).then(|| (Self { kind, ticks: units * rho, units }, ticks % rho))
    }

    /// Whether it stands at its loose density, as it was tilled, to the ticks.
    pub(super) fn is_tilled(&self) -> bool {
        density(self.kind.params().loose_density.value())
            .is_some_and(|rho| u64::from(self.units) * u64::from(rho) == u64::from(self.ticks))
    }

    /// Its density.
    #[must_use]
    pub fn density(&self) -> KilogramsPerCubicMeter {
        KilogramsPerCubicMeter::new(f64::from(self.ticks) / f64::from(self.units.max(1)))
    }

    /// The ticks in its top `units`: their share of its mass, whole ticks, and all of it for all its units.
    fn top(&self, units: u32) -> u32 {
        let share = u64::from(self.ticks) * u64::from(units.min(self.units)) / u64::from(self.units.max(1));
        u32::try_from(share).unwrap_or(self.ticks)
    }
}

/// A patch's fill: the layers of each cell that holds any, bottom first, by the cell's place in the patch, in order.
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Fill {
    cells: Vec<(u16, Vec<Layer>)>,
}

impl Fill {
    /// Whether no cell holds any.
    #[must_use]
    pub const fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }

    /// The layers at place `i` in the patch, bottom first.
    #[must_use]
    pub fn at(&self, i: usize) -> &[Layer] {
        self.place(i).and_then(|p| p.ok()).and_then(|p| self.cells.get(p)).map_or(&[], |(_, l)| l.as_slice())
    }

    /// Every layer of every cell.
    pub fn layers(&self) -> impl Iterator<Item = &Layer> {
        self.cells.iter().flat_map(|(_, l)| l)
    }

    /// Sets the layers at place `i`.
    fn set(&mut self, i: usize, layers: Vec<Layer>) {
        let Some(place) = self.place(i) else { return };
        match place {
            Ok(p) if layers.is_empty() => {
                self.cells.remove(p);
            }
            Ok(p) => {
                if let Some((_, l)) = self.cells.get_mut(p) {
                    *l = layers;
                }
            }
            Err(p) => {
                if let Ok(i) = u16::try_from(i)
                    && !layers.is_empty()
                {
                    self.cells.insert(p, (i, layers));
                }
            }
        }
    }

    /// Where place `i` is, or would go, among the cells.
    fn place(&self, i: usize) -> Option<Result<usize, usize>> {
        let i = u16::try_from(i).ok()?;
        Some(self.cells.binary_search_by_key(&i, |(c, _)| *c))
    }
}

impl World {
    /// The fill's layers at `cell`, bottom first.
    #[must_use]
    pub fn fill(&self, cell: CellPos) -> &[Layer] {
        self.patches.get(PatchKey::of(cell)).map_or(&[], |p| p.fill.at(cell.in_patch()))
    }

    /// How thick the fill at `cell` stands, in 40 µm units.
    #[must_use]
    pub fn fill_units(&self, cell: CellPos) -> i64 {
        self.fill(cell).iter().map(|l| i64::from(l.units)).sum()
    }

    /// The soil of the ground at `cell` just under `height` (40 µm units): the fill's layer there, or the native
    /// strata's under it; the top of the ground's where `height` is over it, `None` in bedrock. Loose soil lying on the
    /// ground does not count.
    #[must_use]
    pub fn kind_at(&self, cell: CellPos, height: i64) -> Option<SoilKind> {
        if let Some(layer) = self.fill_at(cell, height) {
            return Some(layer.kind);
        }
        let native = self.solid_units(cell) - self.fill_units(cell);
        self.strata(cell)?.kind_at(self.original_units(cell) - height.min(native))
    }

    /// The layer of the fill at `cell` just under `height` (40 µm units), its top where `height` is over it: `None` in the
    /// native ground.
    #[must_use]
    pub fn fill_at(&self, cell: CellPos, height: i64) -> Option<&Layer> {
        let mut top = self.solid_units(cell);
        self.fill(cell).iter().rev().find(|layer| {
            top -= i64::from(layer.units);
            height > top
        })
    }

    /// What the fill at `cell` gives up when its top `units` are cut: its ticks by kind, and what is left of it.
    pub(crate) fn fill_cut(&self, cell: CellPos, units: i64) -> ([u64; 8], Vec<Layer>) {
        let mut ticks = [0u64; 8];
        let mut left = self.fill(cell).to_vec();
        let mut more = units.max(0);
        while more > 0
            && let Some(layer) = left.last_mut()
        {
            let n = u32::try_from(more).map_or(layer.units, |n| n.min(layer.units));
            let out = layer.top(n);
            if let Some(t) = ticks.get_mut(layer.kind.index()) {
                *t += u64::from(out);
            }
            layer.ticks -= out;
            layer.units -= n;
            more -= i64::from(n);
            if layer.units == 0 {
                left.pop();
            }
        }
        (ticks, left)
    }

    /// Sets the fill's layers at `cell`, whose patch is made.
    pub(crate) fn set_fill(&mut self, cell: CellPos, layers: Vec<Layer>) {
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
            p.fill.set(cell.in_patch(), layers);
        }
    }

    /// Turns the loose soil lying on `cell` into tilled ground: the fractured soil a plough's share or a ripper's shank
    /// broke, standing at its loose density as a layer of fill of its own kind (`terrain.md` §3.7, `κ = 0`). The
    /// surface stays where it was, no tick is lost (what makes no whole 40 µm unit stays loose), and the ground forgets
    /// the pressure it carried: this soil has carried none.
    pub fn till(&mut self, cell: CellPos) {
        let loose = self.loose_ticks(cell);
        if loose.iter().all(|&n| n == 0) {
            return;
        }
        self.make_near(cell);
        let mut layers = self.fill(cell).to_vec();
        let mut kept = loose;
        let mut risen = 0i64;
        for (kind, n) in SoilKind::ALL.into_iter().zip(&mut kept) {
            let Some((new, rest)) = Layer::tilled(kind, *n) else { continue };
            // Onto the soil of its kind tilled there already, so that ploughing a field again and again adds no layers.
            let tilled = layers.iter().rposition(|l| !l.is_tilled()).map_or(0, |p| p + 1);
            let onto = layers.iter().skip(tilled).position(|l| l.kind == kind).map(|p| p + tilled);
            let room = layers.len() < MOST;
            match onto.and_then(|p| layers.get_mut(p)) {
                Some(l) => {
                    let Some(ticks) = l.ticks.checked_add(new.ticks) else { continue };
                    l.ticks = ticks;
                    l.units += new.units;
                }
                None if room => layers.push(new),
                None => continue,
            }
            risen += i64::from(new.units);
            *n = rest;
        }
        let Ok(top) = i32::try_from(self.solid_units(cell) + risen) else { return };
        let _ = self.lift_loose(cell);
        for (kind, n) in SoilKind::ALL.into_iter().zip(kept) {
            self.deposit_wide(cell, kind, u64::from(n));
        }
        self.set_fill(cell, layers);
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
            p.set_bank(cell, top);
        }
        self.stands(cell);
        self.forget(cell);
        self.shaken(cell);
    }

    /// Squeezes the fill at `cell` by up to `units`, its top layers first, none past the density `load` leaves it at,
    /// keeping every tick in the cell, and lowers the ground by what it gave (`terrain.md` §3.3, §3.7: soil compacted
    /// in place). Returns the units it gave.
    pub(crate) fn squeeze(&mut self, cell: CellPos, units: i64, load: &Rolled) -> i64 {
        let mut layers = self.fill(cell).to_vec();
        let mut left = units.max(0);
        let mut depth = 0.0;
        for layer in layers.iter_mut().rev() {
            let room = layer.units - load.leaves(layer, depth);
            depth += f64::from(layer.units) * UNIT.value();
            let give = u32::try_from(left).map_or(room, |n| n.min(room));
            layer.units -= give;
            left -= i64::from(give);
        }
        let gave = units.max(0) - left;
        if gave > 0
            && let Ok(top) = i32::try_from(self.solid_units(cell) - gave)
        {
            self.set_fill(cell, layers);
            if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
                p.set_bank(cell, top);
            }
            self.shaken(cell);
            return gave;
        }
        0
    }

    /// The fill in the made patches of `region` (every region for `None`), by kind.
    pub(crate) fn fill_in(&self, region: Option<RegionKey>) -> Ledger {
        let mut sum = Ledger::default();
        for (_, p) in self.patches.iter().filter(|(k, _)| region.is_none_or(|r| RegionKey::of_patch(*k) == r)) {
            for l in p.fill.layers() {
                let _ = sum.add(l.kind, u64::from(l.ticks));
            }
        }
        sum
    }
}

/// A whole density, kg/m³, as the ticks a unit of soil weighs.
fn density(rho: f64) -> Option<u32> {
    floor_u64(rho).and_then(|r| u32::try_from(r).ok()).filter(|&r| r > 0)
}
