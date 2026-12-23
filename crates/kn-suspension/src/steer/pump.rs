//! The vane pump behind a hydraulic steering (`docs/catalogue/hydraulics.md`, `pump_vane`): its engine's belt turns it, a valve in it keeps its flow steady, and it whines when its oil is low.
//!
//! - **Vanes** slide out by their own weight's swing, so it gives nothing until it turns fast enough.
//! - **The flow valve** lets through what the steering is made for and sends the rest round inside, so that a fast engine makes the wheel no lighter. Its relief is what holds the pressure at full lock, with all the pump's flow going round through it: hot in minutes.
//! - **Its belt** carries only so much. Wet or slack it slips, squeals, and holds the pressure to what it can turn against.
//! - **Its oil:** under the mouth of its pipe it draws air with it. The air takes up part of each chamber, so it gives less, and groans.
//! - **Heat** thins the oil, so more leaks back, and past 135 °C the seals harden and begin to weep, which brings the oil down.

use core::f64::consts::TAU;

use kn_units::{CubicMeters, CubicMetersPerSecond, Kelvin, NewtonMeters, Pascals, RadiansPerSecond, Seconds, Watts};

/// The speeds its vanes begin to seal at and seal in full, rad/s.
const SEALS: (f64, f64) = (25.0, 55.0);
/// What leaks back at its relief with its oil at 80 °C, a share of its flow at 1,000 rev/min, and over how many kelvin that doubles.
const SLIPS: (f64, f64) = (0.10, 30.0);
/// How much of the flow its valve lets through at three times the speed it opens at: it droops, so that the wheel is firmer on a fast road.
const DROOPS: f64 = 0.75;
/// The oil's heat, J/m³K, and its iron's, J/K, and what they give the air round them, W/K (**estimates**).
const HOLDS: (f64, f64) = (1.65e6, 1_800.0);
const COOLS: f64 = 9.0;
/// The share of its full oil that its pipe's mouth is under, and how long air stays in the oil, s.
const MOUTH: f64 = 0.45;
const FROTHS: f64 = 12.0;
/// The most air it draws, a share.
const AIR: f64 = 0.6;
/// Where its seals harden, K, and how long at 10 K over that spoils them, s.
const HARDENS: (f64, f64) = (408.0, 240.0);
/// What a spoiled seal weeps at the relief's pressure, m³/s (a litre in ten minutes).
const WEEPS: f64 = 1.7e-6;
/// Its bearings' and its vanes' rub, N·m.
const RUBS: f64 = 0.5;

/// What it is made as.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct VanePumpSpec {
    /// What it moves for each radian.
    pub each: f64,
    /// The flow its valve lets through.
    pub steady: CubicMetersPerSecond,
    /// The pressure its relief opens at.
    pub relief: Pascals,
    /// The oil it is filled with, its lines and its cylinder too.
    pub oil: CubicMeters,
}

impl VanePumpSpec {
    /// A light truck's: 12 cm³ a turn, 9 L/min, 110 bar, a litre and a quarter.
    pub const LIGHT_TRUCK: Self = Self {
        each: 12e-6 / TAU,
        steady: CubicMetersPerSecond::new(9e-3 / 60.0),
        relief: Pascals::new(1.1e7),
        oil: CubicMeters::new(1.25e-3),
    };
}

/// What it gives.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pumped {
    /// The flow to the steering.
    pub flow: CubicMetersPerSecond,
    /// The most pressure that it and its belt hold.
    pub most: Pascals,
    /// What it takes of its pulley.
    pub torque: NewtonMeters,
    /// Whether its belt slips.
    pub slips: bool,
    /// How loud it groans, 0 to 1.
    pub groans: f64,
}

/// The pump and its oil.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct VanePump {
    /// What it is made as.
    pub spec: VanePumpSpec,
    /// The most torque that its belt turns it with.
    pub belt: NewtonMeters,
    /// A leak from its pressure line at its relief's pressure.
    pub leak: CubicMetersPerSecond,
    /// How full it is, a share; the air in its oil, a share; its heat, K; and how far its seals are spoilt, 0 to 1.
    full: f64,
    air: f64,
    heat: f64,
    spoilt: f64,
}

impl VanePump {
    /// A full one at `heat`, its belt good for `belt`.
    #[must_use]
    pub const fn new(spec: VanePumpSpec, belt: NewtonMeters, heat: Kelvin) -> Self {
        let leak = CubicMetersPerSecond::new(0.0);
        Self { spec, belt, leak, full: 1.0, air: 0.0, heat: heat.value(), spoilt: 0.0 }
    }

    /// How full its reservoir is, a share.
    #[must_use]
    pub const fn full(&self) -> f64 {
        self.full
    }

    /// The air in its oil, a share, its oil's temperature, K, and how far its seals are spoilt, 0 to 1.
    #[must_use]
    pub const fn state(&self) -> [f64; 3] {
        [self.air, self.heat, self.spoilt]
    }

    /// Fills it up. The air goes out of it by itself.
    pub const fn fill(&mut self) {
        self.full = 1.0;
    }

    /// New seals.
    pub const fn seal(&mut self) {
        self.spoilt = 0.0;
        self.leak = CubicMetersPerSecond::new(0.0);
    }

    /// A step turned at `shaft` against `pressure`, `out` of which goes into work on the rack, in air at `around`.
    pub fn step(
        &mut self,
        (shaft, pressure): (RadiansPerSecond, Pascals),
        out: Watts,
        around: Kelvin,
        dt: Seconds,
    ) -> Pumped {
        let (spec, h) = (self.spec, dt.value());
        let turns = shaft.value().max(0.0);
        let (from, to) = SEALS;
        let sealed = ((turns - from) / (to - from)).clamp(0.0, 1.0);
        let thin = libm::exp2((self.heat - 353.0) / SLIPS.1);
        let draws = spec.each * turns * sealed * (1.0 - self.air);
        let slides = SLIPS.0 * spec.each * 104.7 * thin;
        // What its belt can turn it against, and no more than its relief, which it does not come to with air to squeeze or with oil so thin that all it moves leaks back.
        let grips = (self.belt.value() - RUBS).max(0.0) / spec.each;
        let most = (spec.relief.value() * (1.0 - self.air).min(draws / slides)).min(grips);
        let p = pressure.value().clamp(0.0, most);
        let slips = p > 0.98 * grips && turns > 1.0;
        let moves = (draws - slides * p / spec.relief.value()).max(0.0);
        // Its valve opens at `steady`, and droops as more goes round.
        let steady = spec.steady.value() * (1.0 - self.air);
        let over = (0.5 * (moves / steady.max(1e-9) - 1.0)).clamp(0.0, 1.0);
        let flow = moves.min(steady * (1.0 - (1.0 - DROOPS) * over));
        let torque = if turns > 0.0 { p * spec.each + RUBS } else { 0.0 };
        let lost = self.lose((p / spec.relief.value(), draws), h);
        // An open hose holds no more pressure than drives the whole flow out of it.
        let open = draws / self.leaks().max(1e-12);
        let most = most.min(spec.relief.value() * open * open);
        // All that its pulley gives and the rack does not take heats its oil.
        let warms = torque * turns - out.value().max(0.0) - COOLS * (self.heat - around.value());
        self.heat += warms / (HOLDS.0 * spec.oil.value() * self.full + HOLDS.1) * h;
        let (hard, soon) = HARDENS;
        self.spoilt = (self.spoilt + ((self.heat - hard) / 10.0).max(0.0) / soon * h).min(1.0);
        let loud = self.air / AIR * (0.3 + 0.7 * p / spec.relief.value()) * sealed;
        Pumped {
            flow: CubicMetersPerSecond::new((flow - lost).max(0.0)),
            most: Pascals::new(most),
            torque: NewtonMeters::new(torque),
            slips,
            groans: loud.min(1.0),
        }
    }

    /// What its leak and its seals would lose at its relief's pressure, m³/s.
    fn leaks(&self) -> f64 {
        self.leak.value() + WEEPS * self.spoilt
    }

    /// The oil that they lose at `share` of its relief's pressure, no more than it `draws`, m³/s, and the air that it draws.
    fn lose(&mut self, (share, draws): (f64, f64), h: f64) -> f64 {
        let lost = (self.leaks() * libm::sqrt(share)).min(draws);
        self.full = (self.full - lost * h / self.spec.oil.value()).max(0.0);
        let takes = AIR * ((MOUTH - self.full) / (0.5 * MOUTH)).clamp(0.0, 1.0);
        self.air += (takes - self.air) * (h / FROTHS).min(1.0);
        lost
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);

    fn pump() -> VanePump {
        VanePump::new(VanePumpSpec::LIGHT_TRUCK, NewtonMeters::new(40.0), Kelvin::STANDARD_AMBIENT)
    }

    /// One step at `rpm` against `bar`.
    fn at(p: &mut VanePump, rpm: f64, bar: f64) -> Pumped {
        let turns = RadiansPerSecond::new(rpm * TAU / 60.0);
        p.step((turns, Pascals::new(bar * 1e5)), Watts::ZERO, Kelvin::STANDARD_AMBIENT, DT)
    }

    fn litres(q: Pumped) -> f64 {
        q.flow.value() * 6e4
    }

    /// 12 cm³ a turn: nothing at 200 rev/min, its 9 L/min from idle on, and less at 4,000. At 80 bar it takes 80e5 × 12e-6 / 2π = 15.3 N·m, and its rub.
    #[test]
    fn it_gives_a_steady_flow_from_idle_on() {
        let mut p = pump();
        let [still, idle, fast] = [200.0, 900.0, 4_000.0].map(|rpm| litres(at(&mut p, rpm, 20.0)));
        println!("{still:.1} {idle:.1} {fast:.1} L/min");
        assert!(still == 0.0 && (8.0..9.1).contains(&idle) && (6.0..8.0).contains(&fast));
        let torque = at(&mut p, 900.0, 80.0).torque.value();
        assert!((torque - RUBS - 80e5 * 12e-6 / TAU).abs() < 1e-9);
    }

    /// Held at its relief at 900 rev/min it takes some 2 kW, all of it into its oil: past 135 °C in five minutes or so, and an hour later its seals weep.
    #[test]
    fn at_full_lock_it_cooks_its_oil() {
        let mut p = pump();
        let mut t = 0.0;
        while p.heat < HARDENS.0 && t < 1_200.0 {
            at(&mut p, 900.0, 110.0);
            t += DT.value();
        }
        println!("{t:.0} s to 135 degrees");
        assert!((120.0..480.0).contains(&t));
        (0..240 * 1_200).for_each(|_| {
            at(&mut p, 900.0, 110.0);
        });
        println!("{:.2} full, {:?}", p.full, p.state());
        assert!(p.spoilt > 0.9 && p.full < 0.5);
    }

    /// A wet belt holds the pressure to what it can turn against; a burst line empties it within the minute, and it groans and gives little.
    #[test]
    fn a_wet_belt_slips_and_low_oil_groans() {
        let mut p = pump();
        p.belt = NewtonMeters::new(8.0);
        let wet = at(&mut p, 900.0, 110.0);
        println!("{:.0} bar", wet.most.value() * 1e-5);
        assert!(wet.slips && (30.0..50.0).contains(&(wet.most.value() * 1e-5)));
        let mut p = pump();
        p.leak = CubicMetersPerSecond::new(6e-5);
        let last = (0..240 * 60).map(|_| at(&mut p, 900.0, 60.0)).last().unwrap();
        println!("{:.1} L/min, groans {:.2}, {:.2} full", litres(last), last.groans, p.full);
        assert!(litres(last) < 5.0 && last.groans > 0.4 && p.full < 0.1);
        p.seal();
        p.fill();
        let last = (0..240 * 60).map(|_| at(&mut p, 900.0, 60.0)).last().unwrap();
        assert!(litres(last) > 8.0 && last.groans < 0.02);
    }
}
