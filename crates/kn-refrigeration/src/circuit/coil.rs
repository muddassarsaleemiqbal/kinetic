//! A finned coil with air blown through it.

use kn_math::det;
use kn_units::{CubicMeters, Kelvin, Kilograms, KilogramsPerSecond};

/// Air's heat, J/(kg·K), and pressure, Pa.
pub(super) const HEAT: f64 = 1_005.0;
const PRESSURE: f64 = 101_325.0;
const FREEZING: f64 = 273.15;
/// What a kilogram of vapour gives as it settles, J, and what of it freezes.
const SETTLES: f64 = 2.5e6;
const FREEZES: f64 = 0.334e6;

/// A coil's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Coil {
    /// Its metal, aluminium.
    pub metal: Kilograms,
    /// The room in its tubes.
    pub room: CubicMeters,
    /// How freely it takes heat from the air, W/K, with `rated` blown at it: it goes as the root of that.
    pub air: f64,
    /// The air it is rated with.
    pub rated: KilogramsPerSecond,
    /// How freely the refrigerant takes heat from its fins, W/K.
    pub inside: f64,
    /// The frost that shuts it.
    pub blocks: Kilograms,
}

/// Air blown at a coil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Blown {
    /// How much of it.
    pub flow: KilogramsPerSecond,
    /// Its temperature.
    pub at: Kelvin,
    /// The vapour in it, a share of its mass.
    pub damp: f64,
}

/// What a cold coil does to the air through it.
pub(super) struct Through {
    /// The air as it leaves.
    pub air: Blown,
    /// The heat its fins take, W, and the water they take out of the air, kg/s.
    pub takes: f64,
    pub dries: f64,
}

/// The vapour air at `t` K holds at most, a share of its mass: over water, and over ice below freezing (O. A. Alduchov and R. E. Eskridge, "Improved
/// Magnus form approximation of saturation vapor pressure", *Journal of Applied Meteorology* 35, 1996).
fn holds(t: f64) -> f64 {
    let c = t - FREEZING;
    let (a, b) = if c < 0.0 { (22.587, 273.86) } else { (17.625, 243.04) };
    let e = 610.94 * det::exp(a * c / (b + c));
    0.622 * e / (PRESSURE - 0.378 * e)
}

impl Coil {
    /// How near the air that goes through it comes to its fins, 0 to 1.
    fn contact(&self, flow: f64) -> f64 {
        let carries = flow * HEAT;
        let share = det::sqrt(flow / self.rated.value());
        1.0 - det::exp(-self.air * share / carries.max(1e-6))
    }

    /// What it gives `air` at `hot` with `shut` of it full of liquid, W.
    pub(super) fn warms(&self, air: &Blown, hot: Kelvin, shut: f64) -> f64 {
        let flow = air.flow.value().max(0.0);
        let carries = flow * HEAT * self.contact(flow) * (1.0 - shut);
        // What the refrigerant's own side lets through is in series with it.
        carries / (1.0 + carries / self.inside) * (hot.value() - air.at.value())
    }

    /// `dt` of `air` through it with `wet` of its fins cold: at `fins`' temperature, K, under so much frost, kg, which grows or melts.
    pub(super) fn cools(&self, air: &Blown, wet: f64, fins: &mut [f64; 2], dt: f64) -> Through {
        let [at, frost] = *fins;
        let flow = air.flow.value().max(0.0) * (1.0 - frost / self.blocks.value()).max(0.0);
        let touches = self.contact(flow) * wet;
        let dries = flow * touches * (air.damp - holds(at)).max(0.0);
        let sensible = flow * HEAT * touches * (air.at.value() - at);
        let (settles, melts) = if at < FREEZING {
            fins[1] = (frost + dries * dt).min(self.blocks.value());
            (SETTLES + FREEZES, 0.0)
        } else {
            // Its own warmth and what air there is past it thaw it.
            let melts = (0.5 * self.air * (at - FREEZING) / FREEZES).min(frost / dt);
            fins[1] = frost - melts * dt;
            (SETTLES, melts * FREEZES)
        };
        let carries = (flow * HEAT).max(1e-6);
        let leaves = air.at.value() - sensible / carries;
        Through {
            air: Blown {
                flow: KilogramsPerSecond::new(flow),
                at: Kelvin::new(leaves.max(150.0)).unwrap_or(air.at),
                damp: air.damp - if flow > 0.0 { dries / flow } else { 0.0 },
            },
            takes: sensible + dries * settles + melts,
            dries,
        }
    }
}
