//! The fuel decision and the books of a finished cycle.

use core::f64::consts::PI;

use kn_math::det;

use super::cylinder::{Cylinder, Finished};
use super::io::Inputs;
use super::lighting::Due;
use super::step::{EARLIEST, Engine};
use crate::combustion::{Burn, SPRAY, TDC, diesel_delay};
use crate::exhaust::formation::OIL_MIST;
use crate::exhaust::{nox_index, soot_index, spark_nox_index};
use crate::gas::{self, CP_AIR, CP_EXHAUST};
use crate::spec::Ignition;

/// Combustion efficiency of a lean or stoichiometric charge (Heywood 2018, Fig. 3.9: 95–98 %).
const COMBUSTION: f64 = 0.985;
/// What a dribbling injector does where a good one's spray does nothing: its burn longer by this part, this share of its
/// fuel left unburnt, and this many times more soot on top (estimates).
const DRIBBLE: [f64; 3] = [0.6, 0.15, 6.0];
/// The leanest mixture a spark lights, by `λ` (Heywood 2018, §9.4: a spark engine's lean limit is about 1.3 to 1.5).
const LEANEST: f64 = 1.45;
/// How much fuel over what it meters an ECU's oxygen sensor may have it add (the usual long and short trims' limit together).
const TRIMS: f64 = 0.25;
/// The least crank speed the ECU injects at, rad/s (60 rpm).
const CRANKING: f64 = 60.0 * PI / 30.0;
/// Diesel's heat of vaporisation, J/kg (about 250 kJ/kg; Heywood 2018, Table D.4).
const LATENT: f64 = 250e3;
/// Liquid diesel's specific heat, J/(kg·K) (about 2.1 kJ/(kg·K)), and the mid-boiling point it is heated to, K
/// (T50 of about 270 °C): the spray's sensible heating from the tank's temperature (an estimate of the whole spray
/// evaporating into the charge it ignites in).
const LIQUID: f64 = 2100.0;
/// See [`LIQUID`].
const BOILING: f64 = 545.0;

impl Engine {
    /// The fuel decision for cylinder `c`, the layout's `k`th: the charge's fuel and burn, then the cycle's integration.
    pub(super) fn fuel(&mut self, c: &mut Cylinder, i: &Inputs, k: usize) -> Finished {
        let mut lighting = self.lighting.take();
        let s = &self.spec;
        // The dry air in the charge: water vapour displaces its own share of the pressure and burns nothing.
        let air = c.closed.m_ivc * (1.0 - self.air.x_egr) * (1.0 - i.vapour.clamp(0.0, 1.0));
        let spray = c.condition.spray.clamp(0.0, 1.0);
        let (injector, supply) = (c.condition.injector.max(0.0), i.fuel_supply.clamp(0.0, 1.0));
        // The oil mist one cylinder draws in a cycle.
        let mist = i.oil_mist.max(0.0) * self.table.period / (s.geometry.count() * i.omega.max(CRANKING));
        // The ECU injects only once the crank turns at cranking speed and the cam is read.
        let slowed = self.slowing.is_some_and(|s| s.releasing());
        let on = i.fuel_on && i.omega > CRANKING && !slowed;
        let (asked, mass, burn) = match s.fuel.ignition {
            Ignition::Compression { .. } => {
                let limit = air / (s.fuel.stoich * s.injection.smoke_lambda);
                let asked = if on { (self.rack * s.injection.full).min(limit).max(0.0) } else { 0.0 };
                let asked = asked * injector;
                let m = asked * supply + mist.min(air / s.fuel.stoich);
                let phi = m * s.fuel.stoich / air.max(1e-12);
                let duration = (25.0 + 35.0 * det::sqrt(phi)) * PI / 180.0 * (1.0 + DRIBBLE[0] * (1.0 - spray));
                let heat = LATENT + LIQUID * (BOILING - i.t_ambient).max(0.0);
                let cooling = m * heat / (c.closed.m_ivc * gas::cv(800.0)).max(1e-12);
                let aid = if i.glow { s.injection.glow } else { 0.0 };
                let soi = self.injection_timing(c, (aid, cooling), i.omega);
                let lit = m > 0.0 && c.condition.lights(&s.geometry);
                (asked, m, if lit { Burn::Diesel { soi, duration, aid, cooling } } else { Burn::None })
            }
            Ignition::Spark { ron } => {
                let metered = self.metered(i.intake_leak);
                let asked = if on { metered * air / (s.fuel.stoich * s.spark.lambda) * injector } else { 0.0 };
                let m = asked * supply;
                let fires = m > 0.0 && c.condition.spark && air < m * s.fuel.stoich * LEANEST;
                let spark = -(s.spark.advance - self.retard);
                let volume = self.table.volume.first().copied().unwrap_or(1.0);
                let charge = [c.closed.p_ivc, c.closed.t_ivc, volume, spark];
                let due = Due { spec: s, omega: i.omega, charge };
                let (jumps, early) = match &mut lighting {
                    Some(l) if fires => l.fires(k, &due),
                    _ => (fires, 0.0),
                };
                let (fires, spark) = (fires && jumps, spark - early);
                (asked, m, if fires { Burn::Spark { spark, duration: s.spark.duration, ron } } else { Burn::None })
            }
        };
        let lambda = if mass > 0.0 { air / (mass * s.fuel.stoich) } else { 100.0 };
        let chemical = mass * s.fuel.lhv;
        let burns = !matches!(burn, Burn::None);
        let available =
            if burns { chemical * COMBUSTION * lambda.min(1.0) * (1.0 - DRIBBLE[1] * (1.0 - spray)) } else { 0.0 };
        let env = self.surroundings(i.omega, (c.wall, &c.condition), i.p_ambient);
        let cycle = s.geometry.cycle;
        let mut f =
            c.fuel(&self.table, cycle, burn, (mass, chemical, available), &env, self.air.p_exhaust, self.air.p_intake);
        f.leaked = c.condition.shares(s.leak * s.geometry.bore);
        if let Some(l) = &mut lighting {
            let lasted = self.table.period / i.omega.max(CRANKING);
            l.worked(k, &f, (lambda, lasted), (c.wall, i.t_coolant - i.t_ambient), self.spec.geometry.bore);
        }
        self.lighting = lighting;
        self.lambda = lambda;
        self.last_fuel = mass;
        self.asked = asked;
        f
    }

    /// The share of its air that a petrol engine gives fuel to with a hole of `leak`, m², behind its throttle: what comes by the
    /// throttle, where its jet or its meter sees it. An engine with an ECU smells the oxygen left over and gives up to a quarter more.
    fn metered(&self, leak: f64) -> f64 {
        let (leak, by) = (leak.max(0.0), self.spec.air.passes(self.rack));
        if leak <= 0.0 {
            return 1.0;
        }
        let share = by / (by + leak);
        if self.spec.spark.knock_control { (share * (1.0 + TRIMS)).min(1.0) } else { share }
    }

    /// The ECU's start of injection: its aimed start of combustion less the delay it estimates at the motored TDC
    /// state (Wolfer's correlation, `combustion::diesel_delay`), with the glow `aid` (K) and the `cooling` (K) of what of the
    /// spray goes in over that delay, half of it on the mean.
    fn injection_timing(&self, c: &Cylinder, (aid, cooling): (f64, f64), omega: f64) -> f64 {
        let ratio =
            self.table.volume.first().copied().unwrap_or(1.0) / self.table.volume.get(TDC).copied().unwrap_or(1.0);
        let p = c.closed.p_ivc * det::pow(ratio, 1.35);
        let t = c.closed.t_ivc * det::pow(ratio, 0.35) + aid;
        let delay = |sprayed: f64| diesel_delay(p, (t - cooling * sprayed.min(1.0)).max(300.0));
        let delay = delay(0.5 * delay(1.0) / SPRAY);
        (self.spec.injection.soc - omega.max(0.0) * delay).max(-EARLIEST)
    }

    /// Books a finished cycle, and the ECU's knock control learns from it.
    pub(super) fn book(&mut self, f: &Finished, c: &mut Cylinder) {
        let b = &mut self.books;
        b.fuel += f.fuel;
        b.chemical += f.chemical;
        b.released += f.released;
        b.indicated += f.work;
        b.wall += f.wall;
        b.blowby += f.blowby;
        b.exhaust += f.exhaust;
        b.cycles += 1;
        b.knocks += u64::from(f.knock);
        let n = self.spec.geometry.count();
        self.p_max += (f.p_max - self.p_max) / n;
        let charge = f.air * CP_AIR * self.air.t_intake;
        self.t_cycle = ((charge + f.exhaust) / (f.exhaust_mass.max(1e-12) * CP_EXHAUST)).max(200.0);
        c.wall += f.wall / self.wall_capacity();
        let lhv = self.spec.fuel.lhv;
        c.condition.knocked(f);
        c.condition.revved(self.sensor.speed, self.spec.float_speed());
        let past = [f.leaked.rings, f.leaked.gasket].map(|share| share * f.blowby_mass);
        for (sum, kg) in self.leaked.iter_mut().zip(past) {
            *sum += kg;
        }
        let made = &mut self.made;
        let spray = c.condition.spray.clamp(0.0, 1.0);
        made.soot += f.fuel * soot_index(self.lambda) * (1.0 + DRIBBLE[2] * (1.0 - spray));
        made.unburnt += (f.chemical - f.released) / lhv;
        let nox = if self.spec.fuel.is_diesel() { nox_index } else { spark_nox_index };
        made.nox +=
            if f.fuel > 0.0 && f.released > 0.0 { f.fuel * nox(f.t_fresh, self.lambda, self.air.x_egr) } else { 0.0 };
        made.blue += OIL_MIST * past[0];
        let s = self.spec.spark;
        if !self.spec.fuel.is_diesel() && s.knock_control {
            self.retard = if f.knock { self.retard + s.retard_step } else { (self.retard - s.recover_step).max(0.0) };
        }
    }
}
