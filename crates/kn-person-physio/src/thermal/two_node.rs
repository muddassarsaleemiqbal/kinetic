//! Gagge's two-node model: the body's core and skin as two heat stores, regulated by the skin's blood flow,
//! sweating and shivering (Gagge, Stolwijk & Nishi, "An effective temperature scale based on a simple model of human
//! physiological regulatory response", *ASHRAE Trans.* 77(1), 1971; the constants as ASHRAE Handbook — Fundamentals
//! (2021), ch. 9, gives them).

use kn_math::det;
use kn_units::{Kelvin, Kilograms, Seconds, SquareMeters, Watts};

use super::environment::{Clothing, Medium, Surroundings};

/// Skin colder than this is cold: the cold cue's threshold, 30 °C (`person-physiology-camera.md` §1.2).
pub const COLD_SKIN: Kelvin = match Kelvin::new(303.15) {
    Some(k) => k,
    None => Kelvin::ABSOLUTE_ZERO,
};
/// The skin's set point, °C.
const SKIN_SET: f64 = 33.7;
/// The core's set point, °C.
const CORE_SET: f64 = 36.8;
/// The skin's share of the body's mass at the neutral state, before the blood flow moves it.
const SKIN_SHARE: f64 = 0.1;
/// The body's specific heat, J/(kg·K): ASHRAE's 0.97 W·h/(kg·K).
const BODY_HEAT: f64 = 0.97 * 3_600.0;
/// The skin's neutral blood flow, L/(h·m²).
const BLOOD_NEUTRAL: f64 = 6.3;
/// The core-to-skin conduction without blood, W/(m²·K).
const TISSUE: f64 = 5.28;
/// The blood's heat capacity, W·h/(L·K).
const BLOOD_HEAT: f64 = 1.163;
/// Vasodilation's and vasoconstriction's drives.
const DILATE: f64 = 120.0;
/// Vasoconstriction's drive, 1/K.
const CONSTRICT: f64 = 0.5;
/// Regulatory sweating's drive, g/(h·m²·K).
const SWEAT: f64 = 170.0;
/// The most sweat, g/(h·m²).
const SWEAT_MAX: f64 = 500.0;
/// Shivering's drive, W/(m²·K²).
const SHIVER: f64 = 19.4;
/// The linear radiative coefficient in air, W/(m²·K).
const RADIATIVE: f64 = 4.7;
/// Convection in water, W/(m²·K): about 40 times air's (`person-physiology-camera.md` §4.2's 600, an estimate).
const WATER_CONVECTION: f64 = 600.0;
/// The Lewis ratio, K/kPa.
const LEWIS: f64 = 16.5;
/// The clothing's moisture permeability index.
const PERMEABILITY: f64 = 0.45;
/// The longest internal step: the skin's time constant in cold water is about 25 s, so 1 s keeps the explicit
/// steps accurate.
const SUBSTEP: f64 = 1.0;

/// The heat the body exchanged over a step, as mean power.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Exchange {
    /// Shivering's added metabolic heat.
    pub shivering: Watts,
    /// Heat lost dry from the skin, by convection and radiation through the clothing (negative when gained).
    pub dry: Watts,
    /// Heat lost by sweat and diffusion evaporating from the skin.
    pub evaporation: Watts,
    /// Heat lost by breathing.
    pub respiration: Watts,
}

/// The core's and the skin's temperatures and the regulation's state.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TwoNode {
    core: f64,
    skin: f64,
    blood: f64,
    share: f64,
    sweat: f64,
    shiver: f64,
}

impl Default for TwoNode {
    fn default() -> Self {
        Self::neutral()
    }
}

/// One instant's flows, W/m².
struct Flows {
    metabolic: f64,
    dry: f64,
    evaporation: f64,
    respiration: f64,
}

impl TwoNode {
    /// The neutral body: core 36.8 °C, skin 33.7 °C, no sweat or shiver.
    #[must_use]
    pub fn neutral() -> Self {
        Self { core: CORE_SET, skin: SKIN_SET, blood: BLOOD_NEUTRAL, share: SKIN_SHARE, sweat: 0.0, shiver: 0.0 }
    }

    /// The core's temperature.
    #[must_use]
    pub fn core(&self) -> Kelvin {
        kelvin(self.core)
    }

    /// The skin's mean temperature.
    #[must_use]
    pub fn skin(&self) -> Kelvin {
        kelvin(self.skin)
    }

    /// Whether the skin is colder than [`COLD_SKIN`]: the cold cue (shiver in the hands, the hint to warm up).
    #[must_use]
    pub fn cold(&self) -> bool {
        self.skin < COLD_SKIN.to_celsius()
    }

    /// Shivering's metabolic heat per square metre of skin at the present state, W/m².
    #[must_use]
    pub fn shivering(&self) -> f64 {
        self.shiver
    }

    /// Advances the body over `dt` in `around`, wearing `clothing`, at the activity's metabolic rate `metabolic`
    /// (shivering is added here) doing external work `mechanical`; `area` and `mass` are the body's. Internal steps
    /// are at most 1 s.
    pub fn step(
        &mut self,
        body: (SquareMeters, Kilograms),
        metabolic: Watts,
        mechanical: Watts,
        around: &Surroundings,
        clothing: Clothing,
        dt: Seconds,
    ) -> Exchange {
        let (area, mass) = (body.0.value().max(0.1), body.1.value().max(1.0));
        let total = dt.value().max(0.0);
        let mut done = 0.0;
        let mut sum = Exchange::default();
        while done < total {
            let h = det::min(SUBSTEP, total - done);
            let f = self.substep(area, mass, metabolic.value() / area, mechanical.value() / area, around, clothing, h);
            sum.shivering += Watts::new((f.metabolic - metabolic.value() / area) * area * h);
            sum.dry += Watts::new(f.dry * area * h);
            sum.evaporation += Watts::new(f.evaporation * area * h);
            sum.respiration += Watts::new(f.respiration * area * h);
            done += h;
        }
        let per = if total > 0.0 { 1.0 / total } else { 0.0 };
        Exchange {
            shivering: sum.shivering * per,
            dry: sum.dry * per,
            evaporation: sum.evaporation * per,
            respiration: sum.respiration * per,
        }
    }

    /// One explicit step of `h` seconds; every flow per square metre of skin.
    #[expect(clippy::too_many_arguments, reason = "one step's inputs, all plain numbers, used once each")]
    fn substep(
        &mut self,
        area: f64,
        mass: f64,
        activity: f64,
        work: f64,
        around: &Surroundings,
        clothing: Clothing,
        h: f64,
    ) -> Flows {
        let flows = self.flows(activity, around, clothing);
        let to_skin = (TISSUE + BLOOD_HEAT * self.blood) * (self.core - self.skin);
        let core_store = flows.metabolic - work - flows.respiration - to_skin;
        let skin_store = to_skin - flows.dry - flows.evaporation;
        let skin_heat = self.share * mass * BODY_HEAT;
        let core_heat = (1.0 - self.share) * mass * BODY_HEAT;
        self.skin += skin_store * area * h / skin_heat;
        self.core += core_store * area * h / core_heat;
        self.regulate();
        flows
    }

    /// The flows at the present state: metabolism with shivering, dry loss, evaporation and breathing, W/m².
    fn flows(&self, activity: f64, around: &Surroundings, clothing: Clothing) -> Flows {
        let metabolic = activity + self.shiver;
        let clo = clothing.effective();
        let r_cl = 0.155 * clo;
        let f_cl = 1.0 + 0.15 * clo;
        let air = around.temperature.to_celsius();
        let radiant = around.radiant.to_celsius();
        let (convective, radiative) = match around.medium {
            Medium::Water => (WATER_CONVECTION, 0.0),
            Medium::Air => (air_convection(around.air_speed.value().abs(), metabolic), RADIATIVE),
        };
        let operative = (radiative * radiant + convective * air) / (radiative + convective);
        let dry = (self.skin - operative) / (r_cl + 1.0 / (f_cl * (convective + radiative)));
        let vapour = match around.medium {
            Medium::Water => saturated(air),
            Medium::Air => det::clamp(around.humidity, 0.0, 1.0) * saturated(air),
        };
        let respiration = 0.0014 * metabolic * (34.0 - air) + 0.0173 * metabolic * (5.87 - vapour);
        let evaporation = match around.medium {
            Medium::Water => 0.0,
            Medium::Air => {
                let resistance = r_cl / (LEWIS * PERMEABILITY) + 1.0 / (f_cl * LEWIS * convective);
                let most = ((saturated(self.skin) - vapour) / resistance).max(0.0);
                let regulated = 0.68 * self.sweat;
                if regulated >= most { most } else { regulated + 0.06 * (most - regulated) }
            }
        };
        Flows { metabolic, dry, evaporation, respiration }
    }

    /// The regulation's response to the new temperatures: the skin's blood flow, sweat and shivering, and the
    /// skin's share of the body's mass.
    fn regulate(&mut self) {
        let cold_skin = (SKIN_SET - self.skin).max(0.0);
        let warm_skin = (self.skin - SKIN_SET).max(0.0);
        let cold_core = (CORE_SET - self.core).max(0.0);
        let warm_core = (self.core - CORE_SET).max(0.0);
        let body = self.share * self.skin + (1.0 - self.share) * self.core;
        let body_set = SKIN_SHARE * SKIN_SET + (1.0 - SKIN_SHARE) * CORE_SET;
        let warm_body = (body - body_set).max(0.0);
        self.blood = det::clamp((BLOOD_NEUTRAL + DILATE * warm_core) / (1.0 + CONSTRICT * cold_skin), 0.5, 90.0);
        self.sweat = det::min(SWEAT * warm_body * det::exp(warm_skin / 10.7), SWEAT_MAX);
        self.shiver = SHIVER * cold_skin * cold_core;
        self.share = 0.041_773_7 + 0.745_183_3 / (self.blood + 0.585_417);
    }
}

/// Convection in air at speed `speed` and metabolic rate `metabolic` W/m²: the larger of free and forced
/// convection, `max(3.0, 8.6 v^0.53)`, and of the body's own motion, `5.66 (met − 0.85)^0.39` (ASHRAE ch. 9).
fn air_convection(speed: f64, metabolic: f64) -> f64 {
    let forced = det::max(3.0, 8.6 * det::pow(speed, 0.53));
    let met = metabolic / 58.2;
    if met > 0.85 { det::max(forced, 5.66 * det::pow(met - 0.85, 0.39)) } else { forced }
}

/// Water's saturated vapour pressure at `celsius`, kPa (ASHRAE's two-node fit, `exp(18.6686 − 4030.183 / (T + 235))`
/// mmHg).
fn saturated(celsius: f64) -> f64 {
    0.133_322 * det::exp(18.6686 - 4_030.183 / (celsius + 235.0))
}

/// A temperature in °C as kelvin, absolute zero if impossible.
fn kelvin(celsius: f64) -> Kelvin {
    Kelvin::from_celsius(celsius).unwrap_or(Kelvin::ABSOLUTE_ZERO)
}
