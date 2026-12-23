//! The yard the loader works in: rolled gravel, and a stockpile on it.

use kn_terrain::{Commit, Edit, Terrain, Weather};
use kn_terrain_soil::{Ledger, SoilKind, ticks_in};
use kn_terrain_world::{CELL, CellPos, MacroMap};
use kn_units::{Kilograms, Seconds};

use crate::terrain::dozer::{cell, f64_of};
use crate::terrain::hauler::{ROLLED, road};
use crate::terrain::tillage::press_grounds;

/// The pile: where it starts and ends ahead, how wide it is either side, how high, m, and how steep it is laid, as a tangent under every
/// loose soil's repose.
pub const PILE: [f64; 2] = [6.0, 17.0];
const WIDE: f64 = 5.5;
const HIGH: f64 = 3.0;
const SLOPE: f64 = 0.55;
/// What of the yard is rolled, m along and across.
const ROLL: [[f64; 2]; 2] = [[-22.0, 18.0], [-18.0, 18.0]];

/// The yard's ground, as a haul road is made (`terrain::hauler::road`).
#[must_use]
pub fn floor() -> MacroMap {
    MacroMap::flat(0, road())
}

/// Rolls the yard and lays the pile of `kind` on it; what it laid.
pub fn pile(terrain: &mut Terrain, kind: SoilKind) -> Ledger {
    press_grounds(terrain, &[(ROLL[0], ROLL[1])], ROLLED);
    let c = CELL.value();
    let density = kind.params().loose_density.value();
    let (mut drops, mut placed) = (Vec::new(), Ledger::default());
    let middle = |n: i64| (f64_of(n) + 0.5) * c;
    for z in cell(-WIDE)..cell(WIDE) {
        for x in cell(PILE[0])..cell(PILE[1]) {
            let in_from = (middle(x) - PILE[0]).min(PILE[1] - middle(x)).min(WIDE - middle(z).abs());
            let high = (SLOPE * in_from).clamp(0.0, HIGH);
            let ticks = ticks_in(Kilograms::new(c * c * high * density)).map_or(0, |(t, _)| t);
            let Ok(ticks) = u32::try_from(ticks) else { continue };
            if ticks > 0 && placed.add(kind, u64::from(ticks)) {
                let sub = u32::try_from(drops.len()).unwrap_or(u32::MAX);
                drops.push(Commit { body: 0, sub, edit: Edit::Deposit { cell: CellPos::new(x, z), kind, ticks } });
            }
        }
    }
    let _ = terrain.step(drops, &Weather::default(), Seconds::new(1.0 / 240.0));
    placed
}
