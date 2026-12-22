//! What a freeze and a thaw do to ground that was pressed (`terrain.md` §10.2 Q5): ice grows between its grains and pushes
//! them apart, and as it melts the ground is left looser and the edges of its ruts slump.
//!
//! L. W. Gatto ("Freeze-thaw effects on vehicular ruts and natural rills: importance to soil-erosion and terrain modelling",
//! IAHS Publ. 249:71–79, 1998) froze and thawed ruts and a rill in clayey silt: three cycles
//! at 23 % water by volume took 9 % off the ruts' hydraulic radius and 35 % off their strength, two at 35 % took 33 % off
//! the rill's, and ruts at 34 % lost 81 % of their strength in no more than three. By the cycle those are the exponents 0.031
//! and 0.20 of the shape and 0.144 and 0.55 of the strength, taken as straight lines in the share of the pores the water
//! fills, the silt 46 % pores.
//!
//! A cycle is one that thaws [`SEAT`] of ground; a night's frost that goes less deep does its share of it, by the whole
//! centimetre. Sand and stones hold no ice lenses and stay as they are.

use kn_terrain_soil::SoilKind;
use kn_terrain_world::Depths;

/// The depth of thaw that counts as a cycle, in centimetres: the deepest rut the weather heals.
const SEAT: u32 = 5;
/// Nanometres in a centimetre.
const CENTIMETRE: u32 = 10_000_000;
/// The two waters Gatto's ruts held, as shares of the silt's pores, and each effect's exponents at them.
const WATERS: (f64, f64) = (0.50, 0.76);
const SHAPE: (f64, f64) = (0.031, 0.20);
const STRENGTH: (f64, f64) = (0.144, 0.55);

/// What a thaw did to a cell's soil, as exponents: how much of a rut's shape and of the ground's strength is gone, `1 − e^(−x)`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Heave {
    pub shape: f64,
    pub strength: f64,
}

/// The thaw of soil of `kind`, `saturation` full of water, between two ticks of its frost; none where no whole centimetre more
/// of it has thawed.
pub(super) fn heave(kind: SoilKind, saturation: f64, (was, now): (Depths, Depths)) -> Option<Heave> {
    let swells = matches!(kind, SoilKind::Loam | SoilKind::Clay | SoilKind::Silt | SoilKind::Peat);
    if !swells || was.frozen == 0 {
        return None;
    }
    let to = if now.frozen == 0 { was.frozen } else { now.thawed };
    let marks = |depth: u32| (depth / CENTIMETRE).min(SEAT);
    let gone = marks(to).saturating_sub(marks(was.thawed));
    let part = f64::from(gone) / f64::from(SEAT);
    let at = |(low, high): (f64, f64)| {
        (low + (high - low) * (saturation - WATERS.0) / (WATERS.1 - WATERS.0)).max(0.0) * part
    };
    (gone > 0).then(|| Heave { shape: at(SHAPE), strength: at(STRENGTH) })
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Gatto's three cycles at half full take `1 − e^(−0.093)`, 9 %, off a rut's shape and 35 % off its strength, and two at
    /// three quarters 33 % off a rill's; frost 2 cm deep does two fifths of a cycle, and one that goes on thawing deeper no more.
    #[test]
    fn it_does_what_gattos_ruts_did() {
        let thaw = |frozen: u32| (Depths { frozen: frozen * CENTIMETRE, ..Depths::default() }, Depths::default());
        let left = |s: f64, cycles: f64, frozen: u32| {
            let h = heave(SoilKind::Silt, s, thaw(frozen)).unwrap();
            (libm::exp(-cycles * h.shape), libm::exp(-cycles * h.strength))
        };
        let (shape, strength) = left(0.50, 3.0, 30);
        assert!((shape - 0.91).abs() < 0.005 && (strength - 0.65).abs() < 0.005, "{shape} {strength}");
        assert!((left(0.76, 2.0, 30).0 - 0.67).abs() < 0.005);
        assert!((left(0.76, 5.0, 2).0 - 0.67).abs() < 0.005);
        let deeper = |thawed: u32| Depths { frozen: 30 * CENTIMETRE, thawed: thawed * CENTIMETRE, damp: 0 };
        assert_eq!(heave(SoilKind::Silt, 0.76, (deeper(5), deeper(9))), None);
        assert_eq!(heave(SoilKind::Sand, 0.76, thaw(30)), None);
    }
}
