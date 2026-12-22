//! The snow cover on a patch's cells (`terrain.md` §2.4, §3.6): its depth in whole millimetres and its density as a byte
//! for 50 to 900 kg/m³, laid by the weather (`kn-couple-weather`), cleared by blades, packed by tyres and drifted by the
//! wind. It lies over the ground and is no part of its height.

use kn_units::{KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters};

/// The densities the byte's ends stand for, kg/m³.
const LIGHTEST: f64 = 50.0;
const DENSEST: f64 = 900.0;

/// One cell's snow cover.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub struct SnowCover {
    /// Its depth, mm.
    pub mm: u16,
    /// Its density, 0 to 255 for 50 to 900 kg/m³.
    pub packing: u8,
}

impl SnowCover {
    /// `mass` of snow at `density`, to the nearest millimetre and byte.
    #[must_use]
    pub fn new(mass: KilogramsPerSquareMeter, density: KilogramsPerCubicMeter) -> Self {
        let share = (density.value() - LIGHTEST) / (DENSEST - LIGHTEST);
        let packing = u8::try_from(whole(share * 255.0).min(255)).unwrap_or(u8::MAX);
        let flat = Self { mm: 0, packing };
        let mm = whole(mass.value() / flat.density().value() * 1e3);
        Self { mm: u16::try_from(mm).unwrap_or(u16::MAX), packing }.settled()
    }

    /// Its depth.
    #[must_use]
    pub fn depth(self) -> Meters {
        Meters::new(f64::from(self.mm) * 1e-3)
    }

    /// Its density.
    #[must_use]
    pub fn density(self) -> KilogramsPerCubicMeter {
        KilogramsPerCubicMeter::new(LIGHTEST + (DENSEST - LIGHTEST) * f64::from(self.packing) / 255.0)
    }

    /// Its mass.
    #[must_use]
    pub fn mass(self) -> KilogramsPerSquareMeter {
        KilogramsPerSquareMeter::new(self.depth().value() * self.density().value())
    }

    /// The same mass packed to `density`, or as it is where it is denser already.
    #[must_use]
    pub fn packed(self, density: KilogramsPerCubicMeter) -> Self {
        if density.value() > self.density().value() { Self::new(self.mass(), density) } else { self }
    }

    /// No snow has no density.
    const fn settled(self) -> Self {
        if self.mm == 0 { Self { mm: 0, packing: 0 } } else { self }
    }
}

/// The nearest whole number to `x`, none below nought.
fn whole(x: f64) -> u32 {
    let mut n = 0u32;
    for bit in (0..17).rev() {
        let next = n | (1 << bit);
        if f64::from(next) <= x + 0.5 {
            n = next;
        }
    }
    n
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 150 mm of fresh snow at 100 kg/m³ is 15 kg/m²; packed to 550 it lies 27 mm deep, and packing it to less than it is
    /// changes nothing.
    #[test]
    fn packing_keeps_the_mass() {
        let fresh = SnowCover::new(KilogramsPerSquareMeter::new(15.0), KilogramsPerCubicMeter::new(100.0));
        assert_eq!((fresh.mm, fresh.packing), (150, 15));
        let packed = fresh.packed(KilogramsPerCubicMeter::new(550.0));
        assert_eq!((packed.mm, packed.packing), (27, 150));
        assert_eq!(packed.packed(KilogramsPerCubicMeter::new(300.0)), packed);
    }
}
