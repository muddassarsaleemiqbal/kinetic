//! A transmission's oil (`machines-drivetrain.md` §3.1, §4): one sump that the converter, the clutches and the gears
//! heat, and a cooler takes the heat from again.
//!
//! The oil and the iron it washes are one lump. Its step is the lump's own exponential, so a long step is as good as a
//! short one. Hot oil thins (ASTM D341) and slips back through the pump's clearances, whose laminar leak is as the
//! pressure over the viscosity: past the point where the leak takes the pump's whole flow the relief shuts and the
//! pressure falls with the viscosity and with the pump's speed. It also oxidises, twice as fast for every 10 K
//! ([`Oil`]).

use kn_math::det;
use kn_units::{
    Joules, JoulesPerKelvin, Kelvin, PascalSeconds, Pascals, RadiansPerSecond, Seconds, SquareMetersPerSecond,
    WattsPerKelvin,
};
use kn_wear::Oil;

/// A mineral oil's density, kg/m³.
const DENSITY: f64 = 860.0;
/// How hard a transmission shears its oil, of [`Oil::run`]'s hard running.
const SHEARING: f64 = 1.0;

/// A transmission oil's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GearOilSpec {
    /// The oil.
    pub oil: Oil,
    /// The heat the oil and the iron it washes take a kelvin.
    pub capacity: JoulesPerKelvin,
    /// What the cooler and the case give the air a kelvin.
    pub cooler: WattsPerKelvin,
    /// The pressure the relief holds.
    pub relief: Pascals,
    /// The pump's rated speed.
    pub rated: RadiansPerSecond,
    /// The viscosity at which the leak takes the whole flow at the rated speed and the relief's pressure.
    pub thinnest: SquareMetersPerSecond,
    /// The temperature its warning light comes on at.
    pub warns: Kelvin,
}

impl GearOilSpec {
    /// The oil of a gear case that splashes it and has no pump: its pressure is always nothing.
    #[must_use]
    pub const fn splash(oil: Oil, capacity: JoulesPerKelvin, cooler: WattsPerKelvin, warns: Kelvin) -> Self {
        let (rated, thinnest) = (RadiansPerSecond::new(1.0), SquareMetersPerSecond::new(1.0));
        Self { oil, capacity, cooler, relief: Pascals::new(0.0), rated, thinnest, warns }
    }
}

/// A transmission's oil.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GearOil {
    spec: GearOilSpec,
    oil: Oil,
    temperature: Kelvin,
    made: Option<f64>,
}

impl GearOil {
    /// New oil at `start`.
    #[must_use]
    pub const fn new(spec: GearOilSpec, start: Kelvin) -> Self {
        Self { spec, oil: spec.oil, temperature: start, made: None }
    }

    /// A step of `dt` in air at `air`, the parts it washes having `made` this much heat since they were built: what
    /// they have made since the last step goes into it.
    pub fn step(&mut self, made: Joules, air: Kelvin, dt: Seconds) {
        let h = dt.value();
        let gained = (made.value() - self.made.unwrap_or(made.value())).max(0.0);
        self.made = Some(made.value());
        let (c, g) = (self.spec.capacity.value(), self.spec.cooler.value());
        if !(h > 0.0 && c > 0.0 && gained.is_finite()) {
            return;
        }
        // Toward the temperature its cooler would settle at under this power.
        let was = self.temperature.value();
        let now = if g > 0.0 {
            let settles = air.value() + gained / h / g;
            settles + (was - settles) * det::exp(-g * h / c)
        } else {
            was + gained / c
        };
        self.temperature = Kelvin::new(now).unwrap_or(self.temperature);
        self.oil.run(dt, self.temperature, SHEARING);
    }

    /// Its temperature.
    #[must_use]
    pub const fn temperature(&self) -> Kelvin {
        self.temperature
    }

    /// Sets its temperature.
    pub const fn set_temperature(&mut self, to: Kelvin) {
        self.temperature = to;
    }

    /// Sets what its cooler and case give the air a kelvin (a blocked core, a fan off).
    pub const fn set_cooler(&mut self, to: WattsPerKelvin) {
        self.spec.cooler = to;
    }

    /// Its viscosity now.
    #[must_use]
    pub fn viscosity(&self) -> PascalSeconds {
        PascalSeconds::new(DENSITY * self.oil.viscosity(self.temperature).value())
    }

    /// The oil and its age.
    #[must_use]
    pub const fn oil(&self) -> &Oil {
        &self.oil
    }

    /// Whether its warning light is on.
    #[must_use]
    pub fn hot(&self) -> bool {
        self.temperature.value() >= self.spec.warns.value()
    }

    /// The pressure its pump holds, turning at `speed`.
    #[must_use]
    pub fn pressure(&self, speed: RadiansPerSecond) -> Pascals {
        let turning = speed.value().max(0.0) / self.spec.rated.value().max(1.0);
        let thick = self.oil.viscosity(self.temperature()).value() / self.spec.thinnest.value().max(1e-9);
        Pascals::new(self.spec.relief.value() * (turning * thick).min(1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A loader's: SAE 10W, 140 kJ/K, 430 W/K.
    fn oil() -> GearOil {
        let c = |v: f64| Kelvin::from_celsius(v).unwrap();
        let nu = SquareMetersPerSecond::new;
        let spec = GearOilSpec {
            oil: Oil::hydraulic(nu(38e-6), nu(6.1e-6)),
            capacity: JoulesPerKelvin::new(140e3),
            cooler: WattsPerKelvin::new(430.0),
            relief: Pascals::from_bar(14.0),
            rated: RadiansPerSecond::new(220.0),
            thinnest: nu(2.5e-6),
            warns: c(120.0),
        };
        GearOil::new(spec, c(20.0))
    }

    /// Under a steady 30 kW it warms as `T∞ − (T∞ − T₀) e^(−t G/C)` whatever the step, to 1e-9, and settles 30 kW over
    /// its cooler's 430 W/K above the air.
    #[test]
    fn a_steady_loss_settles_where_the_cooler_carries_it() {
        let air = Kelvin::from_celsius(20.0).unwrap();
        for steps in [10_u32, 1000] {
            let mut o = oil();
            let h = 600.0 / f64::from(steps);
            o.step(Joules::ZERO, air, Seconds::new(h));
            o.set_temperature(air);
            for k in 1..=steps {
                o.step(Joules::new(30e3 * h * f64::from(k)), air, Seconds::new(h));
            }
            let rise = 30e3 / 430.0;
            let want = air.value() + rise * (1.0 - (-600.0 * 430.0 / 140e3_f64).exp());
            assert!((o.temperature().value() - want).abs() < 1e-9 * want, "{} against {want}", o.temperature().value());
        }
    }

    /// Its pump holds the relief's pressure warm at any working speed, at idle loses some of it at 120 °C, and hot
    /// enough loses half of it at rated speed too.
    #[test]
    fn hot_oil_lets_the_pressure_go() {
        let mut o = oil();
        let bar = |o: &GearOil, w: f64| o.pressure(RadiansPerSecond::new(w)).value() / 1e5;
        let mut at = |celsius: f64, w: f64| {
            o.set_temperature(Kelvin::from_celsius(celsius).unwrap());
            bar(&o, w)
        };
        let seen = [at(80.0, 84.0), at(120.0, 84.0), at(120.0, 220.0), at(200.0, 220.0)];
        println!("{seen:?} bar");
        assert!((seen[0] - 14.0).abs() < 1e-9 && (seen[2] - 14.0).abs() < 1e-9);
        assert!(seen[1] < 13.0 && seen[1] > 5.0);
        assert!(seen[3] < 10.0);
    }
}
