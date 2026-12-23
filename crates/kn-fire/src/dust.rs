//! Dust that burns, hanging in the air of a closed leg, bin or mill, and what lighting it does (`damage-wear-impacts.md` §7).
//!
//! - **What burns.** Flour, grain, sugar, wood and coal ground fine, once there is enough of it in the air: some 60 g to a cubic metre, a fog in which an arm's end is not seen.
//! - **What lights it.** A layer of it on something hot smoulders, a cloud needs it hotter: 290 °C and 400 °C for grain's (Eckhoff, *Dust Explosions in the Process Industries*, 3rd ed., table A.1).
//! - **How hard.** Shut in, it reaches some nine bar whatever the room, and gets there the slower the larger the room is: the fastest rise times the cube root of the volume is the dust's own, `K_St` (EN 14034-2). That is a
//!   ball of flame that burns its way outward at one speed, and is worked out here as that, both gases at the room's one pressure.
//! - **What saves the room.** A panel that opens at a tenth of a bar lets gas out as the flame makes it. The rush out stirs what has not burnt, and it burns twice as fast from then on (an estimate, which puts the pressures that this gives with the
//!   panels of EN 14491's formula within a factor of two of that formula's). Too small a panel, or none, and the room bursts at what it holds.

use kn_math::det;
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Pascals, Seconds, SquareMeters};

/// Air at sea level: its pressure, Pa, temperature, K, gas constant, J/(kg·K), and the ratio of its specific heats.
const AIR: (f64, f64, f64, f64) = (101_325.0, 293.15, 287.05, 1.4);
/// How much faster it burns once a panel is open, and the share of an opening that flows.
const STIRRED: f64 = 2.0;
const FLOWS: f64 = 0.7;
/// The share that a spark sets alight.
const SPARK: f64 = 1e-5;
/// The longest step it is worked out in, s.
const STEP: f64 = 5e-5;

/// A dust.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dust {
    /// The most pressure over the air outside that it gives in a closed room.
    pub most: Pascals,
    /// Its fastest rise of pressure times the cube root of the room, Pa·m/s.
    pub fierce: f64,
    /// The least of it in the air that burns.
    pub least: KilogramsPerCubicMeter,
    /// What a layer of 5 mm begins to smoulder on, and what a cloud takes fire from, °C.
    pub smoulders: f64,
    /// See `smoulders`.
    pub lights: f64,
}

/// Grain's: wheat's and maize's, sifted fine (Eckhoff, table A.1: 8 to 9 bar, 100 to 130 bar m/s).
pub const GRAIN: Dust = Dust {
    most: Pascals::new(9.0e5),
    fierce: 1.12e7,
    least: KilogramsPerCubicMeter::new(0.060),
    smoulders: 290.0,
    lights: 400.0,
};

/// A room that it burns in.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bin {
    /// Its volume.
    pub volume: CubicMeters,
    /// Its panels' area, and the pressure over the air outside that opens them.
    pub panels: SquareMeters,
    /// See `panels`.
    pub opens: Pascals,
    /// The pressure over the air outside that bursts it.
    pub holds: Pascals,
}

/// A cloud burning in a room.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Burning {
    /// What has not burnt and what has, of the air the room began with.
    fresh: f64,
    burnt: f64,
    open: bool,
    burst: bool,
    /// The most pressure over the air outside there has been, Pa, and its fastest rise, Pa/s.
    most: f64,
    rose: f64,
}

impl Dust {
    /// What lighting a cloud of `hangs` does, `None` for one too thin to burn.
    #[must_use]
    pub fn lit(&self, hangs: KilogramsPerCubicMeter) -> Option<Burning> {
        (hangs.value() >= self.least.value()).then_some(Burning {
            fresh: 1.0 - SPARK,
            burnt: SPARK,
            open: false,
            burst: false,
            most: 0.0,
            rose: 0.0,
        })
    }

    /// How many times its room's air what it burns to would fill, and how fast its flame goes into what has not burnt, m/s, as they follow from its two figures.
    fn flame(&self) -> (f64, f64) {
        let swells = 1.0 + self.most.value() / AIR.0;
        (swells, self.fierce / (det::pow(36.0 * core::f64::consts::PI, 1.0 / 3.0) * self.most.value() * swells))
    }
}

impl Burning {
    /// The pressure over the air outside, now and at the most.
    #[must_use]
    pub fn pressure(&self, dust: &Dust) -> [Pascals; 2] {
        [Pascals::new(self.over(dust.flame().0)), Pascals::new(self.most)]
    }

    /// Its fastest rise, Pa/s.
    #[must_use]
    pub const fn rose(&self) -> f64 {
        self.rose
    }

    /// Whether its panels have opened, and whether its room has burst.
    #[must_use]
    pub const fn opened(&self) -> (bool, bool) {
        (self.open, self.burst)
    }

    /// Whether it is over: nothing left to burn and the pressure gone or shut in.
    #[must_use]
    pub fn over_with(&self, dust: &Dust) -> bool {
        self.fresh < 1e-4 && (!(self.open || self.burst) || self.over(dust.flame().0) < 1e3)
    }

    fn over(&self, swells: f64) -> f64 {
        AIR.0 * (self.fresh + swells * self.burnt - 1.0)
    }

    /// Follows it for `dt`.
    pub fn step(&mut self, dust: &Dust, bin: &Bin, dt: Seconds) {
        let mut left = dt.value();
        while left > 0.0 {
            let step = left.min(STEP);
            self.burn(dust, bin, step);
            left -= STEP;
        }
    }

    fn burn(&mut self, dust: &Dust, bin: &Bin, dt: f64) {
        let (still, cold, gas, gamma) = AIR;
        let (swells, flame) = dust.flame();
        let volume = bin.volume.value();
        let before = self.over(swells);
        let pressed = 1.0 + before / still;
        // The ball's share of the room, and with it its face.
        let ball = (1.0 - self.fresh / pressed).clamp(0.0, 1.0);
        let radius = det::pow(volume * 3.0 / (4.0 * core::f64::consts::PI), 1.0 / 3.0);
        let vented = self.open || self.burst;
        let flame = if vented { STIRRED * flame } else { flame };
        let face = det::pow(ball, 2.0 / 3.0);
        let burns = (3.0 * flame / radius * pressed * face * dt).min(self.fresh);
        self.fresh -= burns;
        self.burnt += burns;
        self.open |= bin.panels.value() > 0.0 && before >= bin.opens.value();
        self.burst |= before >= bin.holds.value();
        let area = if self.burst { det::pow(volume, 2.0 / 3.0) } else { bin.panels.value() };
        if vented && before > 0.0 {
            // A nozzle's flow of a gas, up to its choking (Anderson, *Modern Compressible Flow*, eq. 5.20 and 3.35).
            let choked = det::pow(2.0 / (gamma + 1.0), gamma / (gamma - 1.0));
            let ratio = (1.0 / pressed).max(choked);
            let flow =
                2.0 * gamma / (gamma - 1.0) * (det::pow(ratio, 2.0 / gamma) - det::pow(ratio, (gamma + 1.0) / gamma));
            let pressure = still * pressed;
            let whole = still / (gas * cold) * volume;
            let out = FLOWS * area * pressure * det::sqrt(flow.max(0.0) / (gas * cold)) / whole * dt;
            // Of each what stands by the opening, the burnt one hotter and so lighter; no more than leaves the air's pressure.
            let burnt = out / det::sqrt(swells);
            self.fresh -= ((1.0 - ball) * out).min(self.fresh);
            self.burnt -= (ball * burnt).min(self.burnt);
        }
        let now = self.over(swells);
        self.rose = self.rose.max((now - before) / dt);
        self.most = self.most.max(now);
    }
}

/// The panels that EN 14491:2012 (formula 1, a room as long as it is wide) asks for, for a room of `volume` that is to see no more than `reduced`, its panels opening at `opens`.
#[must_use]
pub fn panels(dust: &Dust, volume: CubicMeters, opens: Pascals, reduced: Pascals) -> SquareMeters {
    let bar = |p: f64| 1e-5 * p;
    let (most, fierce) = (bar(dust.most.value()), bar(dust.fierce));
    let (opens, reduced) = (bar(opens.value()), bar(reduced.value()));
    let whole =
        3.264e-5 * most * fierce * det::pow(reduced, -0.569) + 0.27 * (opens - 0.1).max(0.0) * det::pow(reduced, -0.5);
    SquareMeters::new(whole * det::pow(volume.value(), 0.753))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn bin(volume: f64, panels: f64) -> Bin {
        Bin {
            volume: CubicMeters::new(volume),
            panels: SquareMeters::new(panels),
            opens: Pascals::new(1e4),
            holds: Pascals::new(1e7),
        }
    }

    fn through(dust: &Dust, bin: &Bin) -> Burning {
        let mut b = dust.lit(KilogramsPerCubicMeter::new(0.2)).unwrap();
        while !b.over_with(dust) {
            b.step(dust, bin, Seconds::new(1e-3));
        }
        b
    }

    /// In a closed cubic metre and in a closed twenty litres it gives its nine bar, and the fastest rise times the cube root of the volume is its `K_St` in both; a cloud of 40 g to the cubic metre does not burn.
    #[test]
    fn it_goes_by_the_cube_root_of_its_room() {
        for volume in [0.02, 1.0, 27.0] {
            let b = through(&GRAIN, &bin(volume, 0.0));
            let fierce = b.rose() * volume.cbrt();
            println!("{volume} m³: {:?} {fierce:.0}", b.pressure(&GRAIN));
            assert!((b.pressure(&GRAIN)[1].value() / 9.0e5 - 1.0).abs() < 0.01);
            assert!((fierce / GRAIN.fierce - 1.0).abs() < 0.01);
        }
        assert!(GRAIN.lit(KilogramsPerCubicMeter::new(0.04)).is_none());
    }

    /// With the panels of EN 14491's formula it stays within a factor of two of the pressure they are for; and one of a fifth of that lets a sheet steel bin burst.
    #[test]
    fn panels_keep_it_to_what_the_standard_has_them_for() {
        for (volume, reduced) in [(1.0, 0.4e5), (10.0, 0.4e5), (10.0, 1.0e5), (60.0, 1.0e5)] {
            let area = panels(&GRAIN, CubicMeters::new(volume), Pascals::new(1e4), Pascals::new(reduced));
            let b = through(&GRAIN, &bin(volume, area.value()));
            let share = b.pressure(&GRAIN)[1].value() / reduced;
            println!("{volume} m³ with {:.3} m²: {share:.2} of {reduced} Pa", area.value());
            assert!(b.opened().0 && (0.4..2.3).contains(&share));
            let small = Bin { holds: Pascals::new(0.5e5), ..bin(volume, 0.2 * area.value()) };
            assert!(through(&GRAIN, &small).opened().1);
        }
    }
}
