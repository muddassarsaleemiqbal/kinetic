//! A plough's mouldboard: whether the furrow slice slides over it or sticks to it, and its rust (`docs/catalogue/farm.md`, Plough
//! bodies; `docs/decisions.md` §902).
//!
//! A board scours where the slice slips on its steel more easily than it shears within itself (P. C. J. Payne and E. R. Fountaine,
//! "The mechanism of scouring for cultivation implements", 1954; [`kn_terrain_soil::scours`]). Where it does not, soil builds up on
//! the board as the plough goes on, the slice shears over that soil, and the plough pushes it along its furrow instead of turning
//! it. On better ground the slice pulls it off again.
//!
//! A rusty board is rough, so the soil shears within itself where the rust is. The slice's own rubbing takes the rust off, by the
//! soil's grit. A board more than half rusted does not scour in soil that holds together.

use kn_terrain_soil::{SoilKind, grit, scours};
use kn_terrain_tool::{PloughBody, PloughForce, Tool, plough};
use kn_units::{Meters, Pascals, Radians};

/// How far a plough goes while soil builds up on its board by e, or comes off it, m (an estimate: about the board's own length).
const BUILDS: f64 = 1.0;
/// The rubbing by quartz that takes rust off by e, J/m² (an estimate: half a kilometre of sand).
const RUBS_OFF: f64 = 2.0e5;
/// The share of its board that is rust past which a plough no longer scours in soil that holds together (chosen).
const ROUGH: f64 = 0.5;

/// A mouldboard as it is now.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Board {
    /// The share of it that is rust.
    pub rust: f64,
    /// The share of it soil sticks to.
    pub clogged: f64,
}

impl Board {
    /// The soil's force on a body whose board, `length` long, turns the slice `share` cuts from `kind` through `turn`, `driven` metres
    /// on from the last step at `saturation`: soil builds up on the board or comes off it, and the slice rubs its rust.
    pub(super) fn turns(
        &mut self,
        share: Tool,
        (turn, length): (Radians, Meters),
        (kind, saturation): (SoilKind, f64),
        driven: Meters,
    ) -> Option<PloughForce> {
        // A slice `d` thick at `v` round a curve of radius `ℓ / ψ` presses it with `ρ v² d ψ / ℓ`.
        let (l, v) = (length.value().max(1e-3), share.speed.value());
        let presses = Pascals::new(share.density.value() * v * v * share.depth.value() * turn.value().abs() / l);
        let slips = scours(
            (kind, saturation),
            (share.cohesion, share.friction),
            (share.adhesion, share.tool_friction),
            presses,
        );
        let holds = matches!(kind, SoilKind::Clay | SoilKind::Loam | SoilKind::Silt | SoilKind::Peat);
        let to = if slips && !(holds && self.rust > ROUGH) { 0.0 } else { 1.0 };
        let way = driven.value().max(0.0);
        self.clogged += (to - self.clogged) * -libm::expm1(-way / BUILDS);
        let rubs = share.adhesion.value() + presses.value() * libm::tan(share.tool_friction.value());
        self.rust *= libm::exp(-rubs * way * grit(kind) / RUBS_OFF);
        plough(&PloughBody { share, turn, board: length, rust: self.rust, clogged: self.clogged })
    }
}
