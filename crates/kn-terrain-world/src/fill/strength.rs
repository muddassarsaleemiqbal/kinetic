//! How hard the ground stands packed over the depth a tool goes into it (`docs/decisions.md` §1268).

use kn_terrain_soil::{SoilKind, packed_strength};
use kn_units::{KilogramsPerCubicMeter, Meters, Pascals, Radians};

use crate::coord::{CellPos, UNIT};
use crate::world::World;

/// Ground as it stands packed: its density and what it holds together with, on the mean over a depth.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Packed {
    /// Its density.
    pub density: KilogramsPerCubicMeter,
    /// Its cohesion, at the water its kind's own is for.
    pub cohesion: Pascals,
    /// Its angle of internal friction, likewise.
    pub friction: Radians,
}

impl World {
    /// `kind`'s ground at `cell` over the top `depth` of it: each layer of its fill at the density it was laid or rolled to, and the native ground at its bank's. That
    /// remembers the greatest pressure on it but not how close it packed under it, so it is no harder to dig for its traffic. Ground of another kind in between does not
    /// count; `None` where none of it is `kind`.
    #[must_use]
    pub fn packed(&self, cell: CellPos, kind: SoilKind, depth: Meters) -> Option<Packed> {
        let own = kind.params();
        let deep = depth.value();
        let mut sum = [0.0; 4];
        let mut add = |density: KilogramsPerCubicMeter, thick: f64| {
            let (cohesion, friction) = packed_strength(kind, density);
            let of = [1.0, density.value(), cohesion.value(), libm::tan(friction.value())];
            for (s, of) in sum.iter_mut().zip(of) {
                *s += of * thick;
            }
        };
        let mut under = 0.0;
        for layer in self.fill(cell).iter().rev() {
            let thick = (f64::from(layer.units) * UNIT.value()).min(deep - under);
            if thick <= 0.0 {
                break;
            }
            if layer.kind == kind {
                add(layer.density(), thick);
            }
            under += thick;
        }
        if deep > under {
            add(own.bank_density, deep - under);
        }
        let [thick, density, cohesion, slope] = sum;
        (thick > 0.0).then(|| Packed {
            density: KilogramsPerCubicMeter::new(density / thick),
            cohesion: Pascals::new(cohesion / thick),
            friction: Radians::new(libm::atan(slope / thick)),
        })
    }
}
