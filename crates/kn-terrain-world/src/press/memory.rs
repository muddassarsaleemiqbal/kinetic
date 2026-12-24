//! The ground's memory of the greatest pressure on it, its pre-consolidation pressure `p_u` (`terrain.md` §2.4,
//! §3.3): a cell's `compaction` word holds it on a log scale, so a second wheel or road wheel in the rut reloads the
//! ground rather than meeting it fresh (Holm 1969).

use kn_units::{Meters, Pascals};

use crate::coord::{CellPos, PatchKey, UNIT};
use crate::patch::{Depths, FinePatch};
use crate::press::f64_of;
use crate::relax::floor_u64;
use crate::world::World;

/// The scale's low end: the pressure of the least word above zero. The scale runs six decades to
/// [`PRESSURE_HIGH`] (`terrain.md` §2.4) in 2²⁴ steps, 8·10⁻⁷ of the pressure a step.
///
/// The design's 16 bits are 0.021 % a step, which in wet clay (Wong's `n = 0.11`) is 0.19 % of the depth the pressure stands
/// for: 0.8 mm of a rut 0.4 m deep. A rut is pressed a few hundredths of a millimetre a step, each press rounding its
/// memory up, and a dozer that dug itself into mud so read its ground 0.2 m higher than it had ever stood.
pub const PRESSURE_LOW: Pascals = Pascals::new(10.0);
/// The scale's high end, 10 MPa (`terrain.md` §2.4): a greater pressure is remembered as this.
pub const PRESSURE_HIGH: Pascals = Pascals::new(10e6);

/// The width of what pressed a cell, as far as a cut into it is concerned: a truck's dual tyres, a crawler's shoe.
const STRIP: Meters = Meters::new(0.5);

/// Steps in the scale.
const STEPS: f64 = 16_777_215.0;
/// The scale's last word.
const HIGHEST: u32 = 16_777_215;
/// Decades in the scale.
const DECADES: f64 = 6.0;
/// The share of a step by which a pressure may sit over its word and still be read as it: 2·10⁻⁷ of the pressure,
/// over both the logarithm's rounding and the pressure a contact reads back from its
/// memory through the virgin curve and its own position (a picometre in depth is 10⁻⁹ of the pressure).
const ROUNDING: f64 = 0.25;

/// The pressure a word stands for: none for zero.
pub(crate) fn decode(word: u32) -> Pascals {
    if word == 0 {
        return Pascals::new(0.0);
    }
    Pascals::new(PRESSURE_LOW.value() * libm::pow(10.0, DECADES * (f64::from(word) - 1.0) / (STEPS - 1.0)))
}

/// The least word whose pressure is at or above `p` (so a recorded pressure is never under the one applied, to within
/// [`ROUNDING`]), within the scale's ends; zero for no pressure.
fn encode(p: Pascals) -> u32 {
    let v = p.value();
    if v.is_nan() || v <= 0.0 {
        return 0;
    }
    // A pressure read back from a word encodes to that word again: without the allowance, the logarithm's rounding
    // lifts it a step, and a load held on its own memory would ratchet the memory up step by step.
    let exact = libm::log10(v / PRESSURE_LOW.value()) * (STEPS - 1.0) / DECADES;
    let step = libm::ceil(exact - ROUNDING).clamp(0.0, STEPS - 1.0);
    floor_u64(step).and_then(|s| u32::try_from(s + 1).ok()).unwrap_or(HIGHEST)
}

/// `pressure` as a cell that remembers one remembers it: the memory's next step over it.
#[must_use]
pub fn as_remembered(pressure: Pascals) -> Pascals {
    decode(encode(pressure).max(1))
}

impl FinePatch {
    /// Gives `cell`'s memory the pressure `of` makes of it ([`World::remould`]); nothing where it remembers none.
    pub(crate) fn remould(&mut self, cell: CellPos, of: impl Fn(Pascals) -> Pascals) {
        if let Some(word) = self.compaction(cell).filter(|&w| w > 0) {
            self.set_compaction(cell, encode(of(decode(word))).max(1));
        }
    }
}

impl World {
    /// The greatest pressure `cell` has carried, its pre-consolidation pressure: none on ground nothing has pressed.
    #[must_use]
    pub fn preconsolidation(&self, cell: CellPos) -> Pascals {
        self.patches.get(PatchKey::of(cell)).and_then(|p| p.compaction(cell)).map_or(Pascals::new(0.0), decode)
    }

    /// Records that `cell` carried `pressure`: its memory rises where the pressure passes it, never falls.
    pub(crate) fn remember(&mut self, cell: CellPos, pressure: Pascals) {
        let word = encode(pressure);
        self.make_near(cell);
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell))
            && p.compaction(cell).is_some_and(|w| w < word)
        {
            p.set_compaction(cell, word);
        }
    }

    /// Gives `cell`'s memory the pressure `of` makes of it, up or down: the weather's, when it changes what the same rut stands for.
    pub fn remould(&mut self, cell: CellPos, of: impl Fn(Pascals) -> Pascals) {
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
            p.remould(cell, of);
        }
    }

    /// `cell`'s ground laid bare by a cut `depth` deep, in 40 µm units, in one soil: it remembers the share of the pressure
    /// that reached it there, `exp(-c / b)`, which is the two-to-one spread of a load with depth, `b / (b + c)` (Das,
    /// *Principles of Foundation Engineering*, 7th ed., 2010, §5.6), taken a little at a time, so that many thin cuts leave
    /// what one deep one does. Down to another soil (`None`) it forgets: that soil carried its share as itself, and a
    /// pressure read through another soil's law means another depth (`docs/decisions.md` §663).
    pub(crate) fn bare(&mut self, cell: CellPos, depth: Option<i64>) {
        let word = self.patches.get(PatchKey::of(cell)).and_then(|p| p.compaction(cell)).unwrap_or(0);
        if word == 0 {
            return;
        }
        let left = depth.map_or(0, |units| {
            let gone = f64_of(units) * UNIT.value() / STRIP.value() * core::f64::consts::LOG10_E;
            let steps = libm::round(gone * (STEPS - 1.0) / DECADES);
            floor_u64(steps).and_then(|n| u32::try_from(n).ok()).map_or(0, |n| word.saturating_sub(n))
        });
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
            p.set_compaction(cell, left);
        }
    }

    /// Forgets the pressure `cell` has carried: ground a ripper's shank or a plough's share has broken up, which no
    /// longer remembers the loads that pressed it (`terrain.md` §3.7, §4.2 C and D). Ground nothing has made a patch
    /// for remembers nothing already.
    pub fn forget(&mut self, cell: CellPos) {
        if let Some(p) = self.patches.get_mut(PatchKey::of(cell)) {
            p.set_compaction(cell, 0);
            // Broken up, its frost no longer cements it: blocks of frozen soil among loose.
            if let Some((moisture, _)) = p.moisture_frost(cell).filter(|_| p.depths(cell).frozen > 0) {
                p.set_ground(cell, moisture, Depths { frozen: 0, thawed: 0, ..p.depths(cell) });
            }
        }
    }
}
