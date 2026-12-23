//! A gear's teeth in bending (`machines-drivetrain.md` §4, ISO 6336-3:2019): the load that snaps one, and the turns it
//! lasts below that; and on their faces (ISO 6336-2:2019), the turns until they pit.
//!
//! The root of a tooth carrying `F_t` at its pitch circle is stressed `σ_F = F_t / (b m) · Y`, `Y` gathering the
//! standard's form, stress, contact-ratio and helix factors. It fails at `σ_FE Y_NT`: the material's allowable stress
//! number times a life factor that is 2.5 for a case-hardened tooth to 10³ loads and falls straight, on logarithmic
//! axes, to 1 at 3 × 10⁶ (ISO 6336-3 Table 1). So a tooth snaps at once at 2.5 `σ_FE`, and between its life at a torque
//! goes as that torque to the power −8.74. Damage adds up by Miner's rule, one load a turn.
//!
//! Where the faces roll and slide on each other they are pressed by `σ_H = Z √(F_t / (b d))`, `Z` gathering the zone,
//! elasticity, contact-ratio and gear-ratio factors. A case-hardened face stands `σ_Hlim` for 5 × 10⁷ loads and 1.6
//! times it for 10⁵ (ISO 6336-2 Table 2, no pits allowed), so its life goes as the torque to the power −6.61. At its
//! end pits cover 4 % of the face ([`PITTED`], the usual measure of a failed one), and a pitted face goes on working:
//! the box whines and rumbles, and what is left of the face carries more ([`Tooth::worn`]), so the pits spread
//! ever faster and the teeth, bearing on less of their width, snap at last. That their number grows with the share of
//! the life gone, and that what they take is width, is an **estimate** in keeping with that measure.

use kn_units::{Meters, NewtonMeters, Pascals};

/// Case-hardened steel's life factor for a static load.
const STATIC: f64 = 2.5;
/// The loads up to which it stands, and from which the life factor is 1.
const LOADS: (f64, f64) = (1e3, 3e6);
/// A face's life factor for a static load, the loads up to which it stands and from which it is 1.
const FACE: (f64, f64, f64) = (1.6, 1e5, 5e7);
/// The share of a face that is pits when its life is gone.
pub const PITTED: f64 = 0.04;

/// A gear pair's weaker teeth, its pinion's.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tooth {
    /// The pinion's teeth.
    pub teeth: f64,
    /// The module.
    pub module: Meters,
    /// The face width.
    pub width: Meters,
    /// The form, stress, contact-ratio and helix factors' product, `Y_F Y_S Y_ε Y_β`.
    pub form: f64,
    /// The allowable stress number, `σ_FE`.
    pub strength: Pascals,
    /// The faces' zone, elasticity, contact-ratio and gear-ratio factors' product, √Pa.
    pub contact: f64,
    /// The faces' allowable stress number, `σ_Hlim`.
    pub face: Pascals,
}

impl Tooth {
    /// A carburised helical pinion: `σ_FE` 920 MPa (ISO 6336-5's MQ grade, `σ_Flim` 460 MPa) and `Y` = 3.0 (a tip and
    /// root form of 4.3 at some 16 teeth, contact ratio 0.7). Its faces: `σ_Hlim` 1,500 MPa, and `Z` 437 √MPa (zone 2.30 at
    /// 25° of helix, steel on steel 189.8, contact ratio 0.816, a mate of twice its teeth 1.225).
    #[must_use]
    pub const fn carburised(teeth: f64, module: Meters, width: Meters) -> Self {
        Self {
            teeth,
            module,
            width,
            form: 3.0,
            strength: Pascals::new(920e6),
            contact: 437e3,
            face: Pascals::new(1500e6),
        }
    }

    /// The root's stress with `torque` on the pinion.
    #[must_use]
    pub fn stress(&self, torque: NewtonMeters) -> Pascals {
        Pascals::new(torque.value().abs() / self.section())
    }

    /// The torque on the pinion that snaps a tooth.
    #[must_use]
    pub fn breaks(&self) -> NewtonMeters {
        NewtonMeters::new(STATIC * self.strength.value() * self.section())
    }

    /// The share of a tooth's life one load of `torque` takes: none under the endurance limit, all of it at the static
    /// strength.
    #[must_use]
    pub fn spends(&self, torque: NewtonMeters) -> f64 {
        let over = self.stress(torque).value() / self.strength.value().max(1.0);
        if over >= STATIC {
            1.0
        } else if over <= 1.0 {
            0.0
        } else {
            let slope = libm::log(LOADS.1 / LOADS.0) / libm::log(STATIC);
            libm::pow(over, slope) / LOADS.1
        }
    }

    /// The stress between the faces with `torque` on the pinion.
    #[must_use]
    pub fn presses(&self, torque: NewtonMeters) -> Pascals {
        let d = (self.teeth * self.module.value()).max(1e-6);
        let force = 2.0 * torque.value().abs() / d;
        Pascals::new(self.contact * (force / (self.width.value().max(1e-6) * d)).sqrt())
    }

    /// The share of its faces' life one load of `torque` takes.
    #[must_use]
    pub fn pits(&self, torque: NewtonMeters) -> f64 {
        let over = self.presses(torque).value() / self.face.value().max(1.0);
        let (most, few, many) = FACE;
        if over <= 1.0 {
            0.0
        } else {
            let slope = libm::log(many / few) / libm::log(most);
            (libm::pow(over, slope) / many).min(1.0)
        }
    }

    /// The tooth with the share `pits` of its face gone.
    #[must_use]
    pub fn worn(self, pits: f64) -> Self {
        Self { width: self.width * (1.0 - pits.clamp(0.0, 0.99)), ..self }
    }

    /// The torque on the pinion for a unit root stress, `b m d / (2 Y)` with `d = z m`, m³.
    fn section(&self) -> f64 {
        let m = self.module.value();
        (0.5 * self.width.value() * m * m * self.teeth / self.form.max(1e-9)).max(1e-15)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 14-tooth pinion of module 3.5 mm, 30 mm wide: `F_t = σ b m / Y` = 2.5 × 920 MPa × 30 × 3.5 / 3 mm² = 80.5 kN
    /// at 24.5 mm, so 1,972 N·m snaps it. At 1.5 σ_FE it lasts 3 × 10⁶ × 1.5^(−8.738) = 86,800 loads, and at σ_FE for
    /// good.
    #[test]
    fn a_tooth_snaps_and_tires_where_iso_6336_puts_it() {
        let t = Tooth::carburised(14.0, Meters::new(3.5e-3), Meters::new(0.030));
        let most = t.breaks().value();
        assert!((most - 1972.25).abs() < 0.1, "{most}");
        assert!((t.stress(NewtonMeters::new(-most)).value() / 920e6 - 2.5).abs() < 1e-12);
        let at = |share: f64| t.spends(NewtonMeters::new(share * most / 2.5));
        assert!((1.0 / at(1.5) - 86_800.0).abs() < 300.0, "{}", 1.0 / at(1.5));
        assert!((1.0 / at(2.499_999) - 1e3).abs() < 1.0, "{}", 1.0 / at(2.499_999));
        assert!(at(0.99) <= 0.0 && (at(2.6) - 1.0).abs() < 1e-12);
    }

    /// The same pinion with 1,000 N·m on it: `F_t` = 2,000 / 0.049 = 40.8 kN on 30 × 49 mm of face, 437 √27.77 = 2,303 MPa,
    /// 1.535 of `σ_Hlim`: 5 × 10⁷ × 1.535^(−13.222) = 173,000 loads. Under 424 N·m, the square of its limit, it never pits.
    #[test]
    fn a_face_pits_where_iso_6336_puts_it() {
        let t = Tooth::carburised(14.0, Meters::new(3.5e-3), Meters::new(0.030));
        let on = NewtonMeters::new(1_000.0);
        assert!((t.presses(on).value() / 1e6 - 2302.8).abs() < 1.0, "{:?}", t.presses(on));
        assert!((1.0 / t.pits(on) / 173_000.0 - 1.0).abs() < 0.01, "{}", 1.0 / t.pits(on));
        assert!(t.pits(NewtonMeters::new(424.0)) <= 0.0 && t.pits(NewtonMeters::new(426.0)) > 0.0);
        assert!((t.worn(0.19).presses(on).value() / t.presses(on).value() - 1.0 / 0.9).abs() < 1e-12);
    }
}
