//! Discs that brake in oil, over a long hill (`damage-wear-wear-faults.md` §2.2 for dry ones; `machines-drivetrain.md` §3.2).
//!
//! The faces' heat goes into the steel plates between them, from the plates into the oil round them, and out of the oil through the axle's housing
//! and its cooler: two lumps on one way. A stop warms them by a few kelvin. A hill that the brakes hold by themselves goes on putting its power
//! in until the oil is as hot over the air as it takes to lose it all, which can be far more than the oil stands. So the cab warns by the oil, as
//! makers' do when a truck is held on its service brakes downhill (Caterpillar, *Understanding articulated truck braking systems*), and the
//! driver's way out is a lower gear and a retarder.
//!
//! The limits are **estimates** of the class: axle oil thins and ages quickly past 120 °C, and the faces keep their friction to 200 °C, lose half of
//! it by 350, and, once past 300, glaze and stay at 70 %, as [`crate::Clutch`]'s do.

use kn_units::{Joules, JoulesPerKelvin, Kelvin, Seconds, WattsPerKelvin};

/// The oil's warning, K, and the faces' limits, K: where their friction starts to fall, where half of it is gone, and where they glaze.
const WARNS: f64 = 393.15;
const FADES: [f64; 2] = [473.15, 623.15];
const GLAZES: f64 = 573.15;
/// A glazed face's friction, over a sound one's.
const GLAZED: f64 = 0.7;

/// What an axle's discs and their oil hold and pass.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OilDiscSpec {
    /// The plates' steel.
    pub steel: JoulesPerKelvin,
    /// The oil, with the housing that it wets.
    pub oil: JoulesPerKelvin,
    /// What the plates give the oil.
    pub passes: WattsPerKelvin,
    /// What the oil gives the air, through the housing and its cooler.
    pub cools: WattsPerKelvin,
}

/// An axle's brake discs in their oil.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OilDiscs {
    spec: OilDiscSpec,
    faces: f64,
    bath: f64,
    glazed: bool,
}

impl OilDiscs {
    /// Discs of `spec` with everything at `warmth`.
    #[must_use]
    pub const fn new(spec: OilDiscSpec, warmth: Kelvin) -> Self {
        Self { spec, faces: warmth.value(), bath: warmth.value(), glazed: false }
    }

    /// Takes the `heat` of a step of `dt`, with the `air` round the housing. Both lumps are solved together at the step's end.
    pub fn step(&mut self, heat: Joules, air: Kelvin, dt: Seconds) {
        let h = dt.value();
        let (steel, oil) = (self.spec.steel.value(), self.spec.oil.value());
        let (pass, cool) = (h * self.spec.passes.value(), h * self.spec.cools.value());
        // steel (f − f₀) = q − pass (f − b);  oil (b − b₀) = pass (f − b) − cool (b − a).
        let q = steel * self.faces + heat.value().max(0.0);
        let b0 = oil * self.bath + cool * air.value();
        let (a11, a22) = (steel + pass, oil + pass + cool);
        let det = a11 * a22 - pass * pass;
        if det > 0.0 {
            (self.faces, self.bath) = ((q * a22 + pass * b0) / det, (a11 * b0 + pass * q) / det);
        }
        self.glazed |= self.faces > GLAZES;
    }

    /// The faces' temperature.
    #[must_use]
    pub fn faces(&self) -> Kelvin {
        Kelvin::new(self.faces).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// The oil's.
    #[must_use]
    pub fn bath(&self) -> Kelvin {
        Kelvin::new(self.bath).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// What of a sound cool face's friction they have, 0 to 1.
    #[must_use]
    pub fn grip(&self) -> f64 {
        let [starts, half] = FADES;
        let left = 1.0 - 0.5 * ((self.faces - starts) / (half - starts)).clamp(0.0, 1.0);
        if self.glazed { left.min(GLAZED) } else { left }
    }

    /// Whether they have glazed.
    #[must_use]
    pub const fn glazed(&self) -> bool {
        self.glazed
    }

    /// Whether the cab warns of their oil.
    #[must_use]
    pub fn warns(&self) -> bool {
        self.bath > WARNS
    }
}
