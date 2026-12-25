//! What each edit does to the ground, once it is its turn.

use kn_terrain_soil::{Ledger, REFERENCE_WIDTH, SoilKind};
use kn_terrain_world::{CELL, CellPos, World};
use kn_units::{Meters, Seconds};

use super::run::{Commit, Edit, TRODDEN};
use crate::contact::bank_law;

/// The ground that edits change, and what they cut from it for each body, by body.
pub(super) struct Hands<'a> {
    pub(super) world: &'a mut World,
    pub(super) cut: &'a mut Vec<(u32, Ledger)>,
}

impl Hands<'_> {
    pub(super) fn apply(&mut self, commit: Commit, dt: Seconds) {
        match commit.edit {
            Edit::Bank { cell, units } => self.world.set_bank(cell, units),
            Edit::Cut { cell, units } => self.cut_bank(commit.body, cell, units),
            Edit::Scoop { cell, floor, part } => {
                let out = self.world.scoop(cell, floor, part);
                if !self.keep(commit.body, out.map(u64::from)) {
                    self.world.deposit_all(cell, out.map(u64::from));
                }
            }
            Edit::Shift { cell, leave, to } => {
                let moved = self.world.skim_loose(cell, leave);
                self.world.deposit_all(to, moved.map(u64::from));
            }
            Edit::Press { cell, floor, pressure, berms: [left, right], right: share } => {
                self.world.pack_snow(cell, TRODDEN, 0);
                // The berms lie a cell's middle out from either edge of the contact.
                let [x, z] = [right.x - left.x, right.z - left.z].map(|n| i32::try_from(n).map_or(0.0, f64::from));
                let breadth = Meters::new((kn_math::det::hypot(x, z) - 1.0).max(1.0) * CELL.value());
                let out = self.packing(cell, |world| world.press(cell, floor, (pressure, breadth)));
                if out == [0; 8] {
                    return;
                }
                let to_right =
                    out.map(|n| u64::try_from(u128::from(n) * u128::from(share) / 65_535).unwrap_or(n).min(n));
                let mut to_left = out;
                for (left, right) in to_left.iter_mut().zip(to_right) {
                    *left -= right;
                }
                let across = [right.x - left.x, right.z - left.z];
                self.world.heap(right, across, to_right);
                self.world.heap(left, across.map(|n| -n), to_left);
            }
            Edit::Dig { cell, floor, pressure, to } => {
                let out = self.packing(cell, |world| world.press(cell, floor, (pressure, CELL)));
                self.world.heap(to, [to.x - cell.x, to.z - cell.z], out);
            }
            Edit::Loosen { cell } => self.world.forget(cell),
            Edit::Till { cell } => self.world.till(cell),
            Edit::TreadIn { cell, breadth } => self.world.tread_in(cell, breadth),
            Edit::Knead { cell, pressure, sides } => {
                self.packing(cell, |world| world.knead(cell, (pressure, sides), dt));
            }
            Edit::Clear { cell, leave, to } => self.world.clear_snow(cell, leave, to),
            Edit::Pack { cell, density, glaze } => self.world.pack_snow(cell, density, glaze),
            Edit::Deposit { cell, kind, ticks } => self.world.deposit_wide(cell, kind, u64::from(ticks)),
            // The step hands the loads to the faces' check.
            Edit::Bear { .. } => {}
            Edit::Launch { kind, ticks, position, velocity } => {
                let _ = self.world.launch(kind, ticks, position, velocity);
            }
            Edit::Catch { parcel, .. } => {
                let _ = self.world.catch_parcel(parcel);
            }
        }
    }

    /// Does `press` to `cell`'s ground. Fill it packs is stiffer after, so the pressure the cell remembers is made over to stand for
    /// the depth it stood for: read through the denser fill's law as it was, each packing had the ground's memory shallower and
    /// what stood on it on fresh ground again, and a tyre fell through a ploughed field. Where the press goes through a layer, all of
    /// it pushed out, what the ground stands in is another soil, not the same one denser, and its memory stays the pressure it is.
    fn packing<T>(&mut self, cell: CellPos, press: impl FnOnce(&mut World) -> T) -> T {
        let law = |world: &World| bank_law(world, cell, world.solid_units(cell));
        let fill = |world: &World| {
            let layers = world.fill(cell);
            (layers.len(), layers.iter().map(|l| u64::from(l.ticks)).sum::<u64>())
        };
        let (layers, ticks) = fill(self.world);
        // On native ground alone nothing grows denser, and its law is asked for by nobody.
        if layers == 0 {
            return press(self.world);
        }
        let old = law(self.world);
        let done = press(self.world);
        let (left, still) = fill(self.world);
        if left > 0 && (left == layers || still == ticks) {
            let new = law(self.world);
            if new != old {
                self.world.remould(cell, |p| new.pressure(REFERENCE_WIDTH, old.sinkage(REFERENCE_WIDTH, p)));
            }
        }
        done
    }

    /// Lowers `cell` by up to `units` into `body`'s cut soil; a cell whose count would not fit the ledger is left as
    /// it is, so no tick is lost.
    fn cut_bank(&mut self, body: u32, cell: CellPos, units: i64) {
        let Some((lower, ticks)) = self.world.cut_ticks(cell, units) else { return };
        let Ok(bank) = i32::try_from(self.world.solid_units(cell) - lower) else { return };
        if self.keep(body, ticks) {
            self.world.set_bank(cell, bank);
        }
    }

    /// Puts `ticks` with what `body` has cut; false, and nothing kept, where its ledger would not hold them.
    fn keep(&mut self, body: u32, ticks: [u64; 8]) -> bool {
        let at = match self.cut.binary_search_by_key(&body, |(b, _)| *b) {
            Ok(at) => at,
            Err(at) => {
                self.cut.insert(at, (body, Ledger::default()));
                at
            }
        };
        let Some((_, held)) = self.cut.get_mut(at) else { return false };
        let mut more = *held;
        let fits = SoilKind::ALL.iter().zip(ticks).all(|(&k, n)| more.add(k, n));
        if fits {
            *held = more;
        }
        fits
    }
}
