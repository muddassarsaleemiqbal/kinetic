//! Aluminium beside a weld (`damage-wear-structure.md` §4.2 item 2): the heat of welding undoes the temper that made the
//! alloy strong, for some 20 to 30 mm each side, and a welded part gives there first.
//!
//! **How much** (EN 1999-1-1:2007 table 3.2b and §6.1.6): each alloy's strengths, `f_o` and `f_u`, and its heat-affected
//! ones. A 6082-T6 extrusion falls from 260 to 125 MPa and a 6061-T6 one from 240 to 115, under half; 7020-T6 from 280 to
//! 205, since it hardens again by itself; and 5083-O, the ship plate, which was never tempered, loses nothing (its harder
//! H116 falls back to O's). A weld across a part softens the whole section, one along it only its own strip.
//!
//! **How wide** (§6.1.6.3): 20 mm from the weld up to 6 mm thick, 30 to 12, 35 to 25 and 40 past it, by MIG.

use kn_body::Material;
use kn_math::det;
use kn_units::{Meters, Pascals, SquareMeters};

use crate::Member;

/// An alloy's strengths as it came and beside a weld.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tempered {
    /// 0.2 % proof and ultimate strength as it came, `f_o` and `f_u`.
    pub sound: [Pascals; 2],
    /// The same beside a weld, `f_o,haz` and `f_u,haz`.
    pub heated: [Pascals; 2],
}

/// Four strengths, MPa: as it came, then beside a weld.
const fn alloy(mpa: [f64; 4]) -> Tempered {
    let [o, u, heated_o, heated_u] = mpa;
    Tempered {
        sound: [Pascals::new(o * 1e6), Pascals::new(u * 1e6)],
        heated: [Pascals::new(heated_o * 1e6), Pascals::new(heated_u * 1e6)],
    }
}

impl Tempered {
    /// 6061-T6, extruded.
    pub const AL_6061_T6: Self = alloy([240.0, 260.0, 115.0, 175.0]);
    /// 6082-T6, extruded, 5 to 15 mm.
    pub const AL_6082_T6: Self = alloy([260.0, 310.0, 125.0, 185.0]);
    /// 7020-T6, extruded, to 15 mm.
    pub const AL_7020_T6: Self = alloy([280.0, 350.0, 205.0, 280.0]);
    /// 5083-O, plate.
    pub const AL_5083_O: Self = alloy([125.0, 275.0, 125.0, 275.0]);
    /// 5083-H116, plate.
    pub const AL_5083_H116: Self = alloy([215.0, 305.0, 125.0, 275.0]);

    /// How far the heat reaches from a weld in a part `thick` through.
    #[must_use]
    pub fn reach(thick: Meters) -> Meters {
        let t = thick.value() * 1e3;
        Meters::new(match t {
            t if t <= 6.0 => 0.020,
            t if t <= 12.0 => 0.030,
            t if t <= 25.0 => 0.035,
            _ => 0.040,
        })
    }

    /// The strengths of a section with `share` of its area in the heat, from nothing (0) to all of it (1): the softened
    /// part carries its own and the rest its own (§6.1.6.2, by strength rather than by thickness).
    #[must_use]
    pub fn strengths(&self, share: f64) -> [Pascals; 2] {
        let share = share.clamp(0.0, 1.0);
        let [(o, oh), (u, uh)] =
            [(self.sound[0], self.heated[0]), (self.sound[1], self.heated[1])].map(|(a, b)| (a.value(), b.value()));
        [o + (oh - o) * share, u + (uh - u) * share].map(Pascals::new)
    }

    /// `metal` with this alloy's strengths, `share` of its section in a weld's heat.
    #[must_use]
    pub fn of(&self, metal: Material, share: f64) -> Material {
        let [yield_strength, ultimate_strength] = self.strengths(share);
        Material { yield_strength, ultimate_strength, ..metal }
    }

    /// The share of `member`'s section in the heat of `beads` welds that run along it, each softening its [`Self::reach`]
    /// either side through a wall `thick`.
    #[must_use]
    pub fn along(member: &Member, beads: u32, thick: Meters) -> f64 {
        let strip = SquareMeters::new(2.0 * Self::reach(thick).value() * thick.value() * f64::from(beads));
        let area = member.section.area().value();
        if area > 0.0 { det::min(strip.value() / area, 1.0) } else { 1.0 }
    }
}
