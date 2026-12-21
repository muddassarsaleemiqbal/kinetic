//! Brake pads and blocks: Archard wear (Archard 1953, *J. Appl. Phys.* 24(8), 981–988) at a coefficient that rises
//! past the compound's fade onset, and a friction coefficient that falls there.
//!
//! dV = k(T) F_n ds, with k(T) = k₀ [1 + c_T e^((T − T_fade)/ΔT_w)] (`damage-wear-wear-faults.md` §2.2), so wear
//! barely moves below the fade onset and climbs steeply past it, the severe-wear transition of Lim & Ashby's wear
//! maps (1987, *Acta Metall.* 35(1), 1–24). Friction holds its operating value to the onset and falls linearly to
//! the compound's hot value over the next 150 K. Worn to the backing plate, steel rubs on iron at μ = 0.18.

use kn_math::det;
use kn_units::{Joules, Kelvin, Meters, Newtons, SquareMeters};

/// How far past the fade onset friction reaches its hot value, in kelvin.
const FADE_SPAN: f64 = 150.0;

/// Steel backing plate on an iron disc.
const BACKING_PLATE: f64 = 0.18;

/// A brake pad or block's friction material.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pad {
    /// The rubbing face's area.
    pub area: SquareMeters,
    /// The friction material's thickness when new, down to the backing plate.
    pub lining: Meters,
    /// Archard's wear coefficient below the fade onset, k₀, in m³/(N·m).
    pub wear: f64,
    /// The share c_T of k₀ that the thermal term adds at the fade onset.
    pub thermal: f64,
    /// The temperature rise ΔT_w over which the thermal term grows e-fold, in kelvin.
    pub rise: f64,
    /// The fade onset, T_fade.
    pub fade: Kelvin,
    /// The operating friction coefficient.
    pub friction: f64,
    /// The friction coefficient once fully faded.
    pub hot_friction: f64,
    /// The thickness worn so far, in metres.
    worn: f64,
}

impl Pad {
    /// An organic (non-asbestos) pad of this face area and lining: k₀ = 1.5 × 10⁻¹⁴ m³/(N·m), μ = 0.40 (an
    /// SAE J866 code F, 0.35–0.45) fading from 300 °C, the middle of organics' 280–350 °C, to 0.30 (code E).
    #[must_use]
    pub fn organic(area: SquareMeters, lining: Meters) -> Self {
        Self {
            area,
            lining,
            wear: 1.5e-14,
            thermal: 0.05,
            rise: 25.0,
            fade: Kelvin::from_celsius(300.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
            friction: 0.40,
            hot_friction: 0.30,
            worn: 0.0,
        }
    }

    /// Fits new pads of the same lining: a service insert swapped (`damage-wear-wear-faults.md` §4.2).
    pub fn renew(&mut self) {
        self.worn = 0.0;
    }

    /// The thickness worn so far.
    #[must_use]
    pub const fn worn(&self) -> Meters {
        Meters::new(self.worn)
    }

    /// Whether the lining is gone and the backing plate rubs.
    #[must_use]
    pub fn on_backing(&self) -> bool {
        self.worn >= self.lining.value()
    }

    /// The friction coefficient at this interface temperature.
    #[must_use]
    pub fn friction_at(&self, temperature: Kelvin) -> f64 {
        if self.on_backing() {
            return BACKING_PLATE;
        }
        let past = det::clamp((temperature.value() - self.fade.value()) / FADE_SPAN, 0.0, 1.0);
        self.friction + (self.hot_friction - self.friction) * past
    }

    /// Archard's coefficient at this interface temperature, in m³/(N·m).
    #[must_use]
    pub fn wear_at(&self, temperature: Kelvin) -> f64 {
        self.wear * (1.0 + self.thermal * det::exp((temperature.value() - self.fade.value()) / self.rise))
    }

    /// Rubs `slide` under `normal` at this temperature, and gives the thickness worn.
    pub fn rub(&mut self, normal: Newtons, slide: Meters, temperature: Kelvin) -> Meters {
        let depth = self.wear_at(temperature) * normal.value() * slide.value().abs() / self.area.value();
        self.worn += depth;
        Meters::new(depth)
    }

    /// Absorbs `energy` of braking at this temperature: the normal force times the slide is the energy over μ.
    pub fn absorb(&mut self, energy: Joules, temperature: Kelvin) -> Meters {
        let work = energy.value().abs() / self.friction_at(temperature);
        self.rub(Newtons::new(work), Meters::new(1.0), temperature)
    }
}
