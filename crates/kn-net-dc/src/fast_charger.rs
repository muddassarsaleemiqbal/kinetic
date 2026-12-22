//! A DC fast charger: the cabinet that turns the mains into what a battery asks for, through a cable a hand plugs in.
//!
//! The car is the one that asks (IEC 61851-23 and the talk of DIN 70121 and ISO 15118 on the pilot wire): its battery's
//! controller gives a voltage and a current, moment by moment, and the charger gives the least of that current, its own, and
//! its power at the voltage it finds, until the battery stands at the voltage asked and the current falls away by itself. It
//! gives nothing before it has locked the plug, tried the insulation with the car's contactors open (500 Ω a volt is good,
//! under 100 it stops), and brought its side of them within 20 V of the battery with 2 A at most, so that they close on nothing.
//! It lets the plug go only under 60 V.
//!
//! **The plug's pins** are the weak place: five hundred amperes through a tenth of a milliohm each is 50 W a side, more as
//! they wear. IEC 62196 lets them reach 90 °C, and the charger turns down to keep them there: a worn station
//! charges slowly, and slower on a hot day.

use kn_units::{Amps, Kelvin, Ohms, Volts, Watts};

use kn_net_core::stamp::{at, between};
use kn_net_core::{Branch, Ctx, Element, Node};

/// The insulation's test: how long it takes, s, and the Ω a volt it stops under and calls good.
const TRIES: f64 = 5.0;
const STOPS: f64 = 100.0;
const GOOD: f64 = 500.0;
/// The pre-charge: its most current, A, and how near the battery's voltage it must come, V.
const GENTLY: f64 = 2.0;
const NEAR: f64 = 20.0;
/// How fast the current climbs and falls, A/s (at least 20 up and 100 down).
const CLIMBS: f64 = 20.0;
const FALLS: f64 = 100.0;
/// How softly it holds its voltage, Ω.
const DROOP: f64 = 0.01;
/// The capacitance across its output, F, and the resistor that empties it, Ω.
const OUTPUT: f64 = 20e-6;
const EMPTIES: f64 = 10e3;
/// The voltage a plug may be pulled under, V.
const SAFE: f64 = 60.0;
/// One pin's heat capacity with its cable's end, J/K, and what it loses to the air and along the cable, W/K (for 500 A in
/// an uncooled cable's plug, estimates: 50 W warm it by 45 K in a quarter of an hour).
const WARMS: f64 = 330.0;
const LOSES: f64 = 1.1;
/// The hottest a pin may be, K, and how far under it the charger starts to turn down.
const HOTTEST: f64 = 363.15;
const EASES: f64 = 10.0;

/// What a charger can give.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rating {
    /// The most volts, amperes and watts out.
    pub volts: Volts,
    /// See above.
    pub amps: Amps,
    /// See above.
    pub power: Watts,
    /// The share of what it draws that goes out at full power.
    pub efficiency: f64,
}

impl Rating {
    /// A motorway station's cabinet: 920 V, 500 A, 350 kW.
    pub const MOTORWAY: Self =
        Self { volts: Volts::new(920.0), amps: Amps::new(500.0), power: Watts::new(350e3), efficiency: 0.95 };
    /// A shop's: 500 V, 125 A, 50 kW.
    pub const SHOP: Self =
        Self { volts: Volts::new(500.0), amps: Amps::new(125.0), power: Watts::new(50e3), efficiency: 0.94 };
}

/// What the car asks for and tells, over the pilot wire.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Request {
    /// The voltage not to pass, and the current it takes now.
    pub volts: Volts,
    /// See above.
    pub amps: Amps,
    /// What its battery stands at, behind its contactors.
    pub battery: Volts,
    /// Its insulation, either pole to the body.
    pub insulation: Ohms,
}

/// How far a charge has come.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Stage {
    /// Nothing in the car's socket, or let go of.
    Idle,
    /// The plug locked, the insulation tried, for this long now, s.
    Tries(f64),
    /// Its side brought up to the battery's voltage.
    Precharge,
    /// Charging.
    Charges,
    /// The current brought down, and then its side emptied.
    Stops,
    /// Stopped by a fault.
    Failed(Trouble),
}

/// Why it stopped.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Trouble {
    /// The insulation is under 100 Ω a volt.
    Insulation,
    /// The battery stands at more than the charger can give.
    Voltage,
    /// The car stopped talking.
    Silent,
}

/// The charger's DC side: positive, negative.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct FastCharger {
    terminals: [Node; 2],
    /// What it can give.
    pub rating: Rating,
    /// Each pin's resistance: 0.1 mΩ new, and more as it wears.
    pub pins: Ohms,
    /// The air's temperature at the plug.
    pub air: Kelvin,
    stage: Stage,
    asks: Option<Request>,
    /// The current it is ready to give, A; what it gives, V and A; and its pins' temperature, K.
    ramp: f64,
    volts: f64,
    amps: f64,
    hot: f64,
}

impl FastCharger {
    /// A charger between `positive` and `negative`, its plug in its holster.
    #[must_use]
    pub fn new(terminals: [Node; 2], rating: Rating) -> Self {
        let air = Kelvin::STANDARD_AMBIENT;
        Self {
            terminals,
            rating,
            pins: Ohms::new(1e-4),
            air,
            stage: Stage::Idle,
            asks: None,
            ramp: 0.0,
            volts: 0.0,
            amps: 0.0,
            hot: air.value(),
        }
    }

    /// Plugs it in: it locks and starts its checks. Nothing while one is under way.
    pub fn plug(&mut self) {
        if matches!(self.stage, Stage::Idle) {
            self.stage = Stage::Tries(0.0);
        }
    }

    /// What the car says this step, or nothing where it has gone silent.
    pub fn hears(&mut self, request: Option<Request>) {
        self.asks = request;
    }

    /// Brings the charge to its end: the button on it, or the car's.
    pub fn stop(&mut self) {
        if !matches!(self.stage, Stage::Idle | Stage::Failed(_)) {
            self.stage = Stage::Stops;
        }
    }

    /// Pulls the plug, which its lock allows only with under 60 V on it; whether it came out.
    pub fn unplug(&mut self) -> bool {
        let free = self.volts.abs() < SAFE && matches!(self.stage, Stage::Idle | Stage::Stops | Stage::Failed(_));
        if free {
            (self.stage, self.asks) = (Stage::Idle, None);
        }
        free
    }

    /// How far it has come.
    #[must_use]
    pub const fn stage(&self) -> Stage {
        self.stage
    }

    /// Whether the car's contactors are to be closed: they open on no current.
    #[must_use]
    pub const fn closes(&self) -> bool {
        matches!(self.stage, Stage::Charges) || (matches!(self.stage, Stage::Stops) && self.ramp > 0.0)
    }

    /// What it gave over the last step.
    #[must_use]
    pub const fn gives(&self) -> (Volts, Amps) {
        (Volts::new(self.volts), Amps::new(self.amps))
    }

    /// Its hotter pin.
    #[must_use]
    pub fn hottest_pin(&self) -> Kelvin {
        Kelvin::new(self.hot).unwrap_or(self.air)
    }

    /// What it draws from the mains: what it gives over its efficiency, and its fans and screen.
    #[must_use]
    pub fn draws(&self) -> Watts {
        Watts::new(self.volts * self.amps / self.rating.efficiency.max(0.1) + 200.0)
    }

    /// The voltage it holds and the most current it gives there.
    fn aims(&self) -> (f64, f64) {
        let most = self.rating.volts.value();
        let asked = |f: fn(&Request) -> f64| self.asks.as_ref().map_or(0.0, f);
        match self.stage {
            Stage::Tries(_) => (kn_math::det::min(500.0, most), GENTLY),
            Stage::Precharge => (kn_math::det::min(asked(|r| r.battery.value()), most), GENTLY),
            Stage::Charges => (kn_math::det::min(asked(|r| r.volts.value()), most), self.ramp),
            Stage::Stops if self.ramp > 0.0 => (most, self.ramp),
            _ => (0.0, 0.0),
        }
    }

    /// The current out at `v`, A, and its slope, S: the least of the three limits, never back.
    fn law(&self, v: f64) -> (f64, f64) {
        let (holds, most) = self.aims();
        let held = (holds - v) / DROOP;
        let shared = self.rating.power.value() / v.max(1.0);
        if held <= 0.0 || most <= 0.0 {
            (0.0, 0.0)
        } else if held < most && held < shared {
            (held, -1.0 / DROOP)
        } else if shared < most {
            (shared, if v > 1.0 { -shared / v } else { 0.0 })
        } else {
            (most, 0.0)
        }
    }

    /// Goes on to the next stage where this one is done, `dt` later.
    fn goes_on(&mut self, dt: f64) {
        let Some(asks) = self.asks else {
            if matches!(self.stage, Stage::Charges | Stage::Precharge) {
                (self.stage, self.ramp) = (Stage::Failed(Trouble::Silent), 0.0);
            }
            return;
        };
        self.stage = match self.stage {
            Stage::Tries(for_) if for_ + dt < TRIES => Stage::Tries(for_ + dt),
            Stage::Tries(_) if asks.insulation.value() < STOPS * asks.battery.value() => {
                Stage::Failed(Trouble::Insulation)
            }
            Stage::Tries(_) if asks.battery > self.rating.volts => Stage::Failed(Trouble::Voltage),
            Stage::Tries(_) => Stage::Precharge,
            Stage::Precharge if (self.volts - asks.battery.value()).abs() < NEAR => Stage::Charges,
            other => other,
        };
    }

    /// Whether the insulation it was last told of is short of good, though it charges.
    #[must_use]
    pub fn warns(&self) -> bool {
        self.asks.is_some_and(|r| r.insulation.value() < GOOD * r.battery.value())
    }

    /// Follows the current asked for at its slew, turned down for its pins.
    fn follows(&mut self, dt: f64) {
        let cool = kn_math::det::clamp((HOTTEST - self.hot) / EASES, 0.0, 1.0);
        let asked = match (self.stage, self.asks) {
            (Stage::Charges, Some(r)) => kn_math::det::clamp(r.amps.value(), 0.0, self.rating.amps.value() * cool),
            _ => 0.0,
        };
        self.ramp = kn_math::det::clamp(asked, self.ramp - FALLS * dt, self.ramp + CLIMBS * dt).max(0.0);
    }
}

impl Element<f64> for FastCharger {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn branches(&self) -> &[Branch] {
        &[Branch::Pair(0, 1)]
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let v = at(v, 0) - at(v, 1);
        let (out, slope) = self.law(v);
        // Its output capacitor by backward Euler, and the resistor that empties it.
        let holds = OUTPUT / ctx.dt.value().max(1e-9);
        let own = 1.0 / EMPTIES;
        between(flows, jac, 2, (0, 1), v * own + (v - self.volts) * holds - out, own + holds - slope);
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let dt = ctx.dt.value();
        self.volts = at(v, 0) - at(v, 1);
        self.amps = self.law(self.volts).0;
        let heat = self.amps * self.amps * self.pins.value();
        let settled = self.air.value() + heat / LOSES;
        self.hot = settled + (self.hot - settled) * kn_math::det::exp(-dt * LOSES / WARMS);
        self.goes_on(dt);
        self.follows(dt);
    }
}
