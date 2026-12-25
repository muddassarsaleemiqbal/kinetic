//! Bench 3's water main (`machines-networks.md` §3): the site's 100 mm main, 200 m of it from the tank on the hill
//! to a valve at the foot, and what shutting that valve does.
//!
//! Everything the surge itself does is [`Surge`]'s ([`kn_net::fluid`]); the bench is the handle on it. Shut the
//! valve dead on 2 m/s and the main takes Joukowsky's 27 bar over its running pressure, which is more than a PN 16
//! main will hold, and it bursts. Shut it over a few seconds and the rise is a fraction of that. Put the air vessel
//! on the line and the gas takes the surge instead of the pipe.

use kn_net::fluid::{PipeSpec, Surge, Surged};
use kn_units::{Meters, MetersPerSecond, Seconds};

/// The tank's head above the valve, m, and the speed the main runs at.
const HEAD: f64 = 50.0;
const RUNS: f64 = 2.0;
/// How long the slow shut takes, s, and the air vessel's gas, m³.
const SLOWLY: f64 = 3.0;
const VESSEL: f64 = 0.05;

/// What the bench shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MainReading {
    /// What the line is doing.
    pub line: Surged,
    /// What the main is rated to hold, Pa, and what it ran at before the valve moved.
    pub rating: f64,
    /// See above.
    pub running: f64,
    /// Whether the air vessel is on the line.
    pub vessel: bool,
    /// How the valve was last shut: none yet, dead, or over so many seconds.
    pub shut: Option<f64>,
}

/// The main.
pub struct WaterMain {
    line: Surge,
    vessel: bool,
    running: f64,
    reading: MainReading,
    /// The time it has been asked to go on and has not yet, s: less than a step.
    owed: f64,
}

impl WaterMain {
    /// The main running at 2 m/s, its valve open and no air vessel. `None` if the line cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        Self::built(false)
    }

    /// The main as above, with the air vessel on the line or not.
    fn built(vessel: bool) -> Option<Self> {
        let mut line = Surge::new(PipeSpec::MAIN, Meters::new(HEAD), MetersPerSecond::new(RUNS))?;
        if vessel {
            line.vessel(VESSEL);
        }
        let running = line.reading().pressure;
        let reading =
            MainReading { line: line.reading(), rating: PipeSpec::MAIN.rating.value(), running, vessel, shut: None };
        Some(Self { line, vessel, running, reading, owed: 0.0 })
    }

    /// The step its reaches set, s.
    #[must_use]
    pub fn dt(&self) -> f64 {
        self.line.beat().value()
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> MainReading {
        self.reading
    }

    /// Shuts the valve dead.
    pub fn slam(&mut self) {
        self.line.shut(Seconds::new(0.0));
        self.reading.shut = Some(0.0);
    }

    /// Shuts the valve over a few seconds, as a hand would.
    pub fn ease(&mut self) {
        self.line.shut(Seconds::new(SLOWLY));
        self.reading.shut = Some(SLOWLY);
    }

    /// Puts the air vessel on the line, or takes it off, and starts the main again.
    pub fn air_vessel(&mut self) {
        if let Some(fresh) = Self::built(!self.vessel) {
            *self = fresh;
        }
    }

    /// Starts the main again with its valve open.
    pub fn again(&mut self) {
        if let Some(fresh) = Self::built(self.vessel) {
            *self = fresh;
        }
    }

    /// Goes on by `seconds`, in as many of its own steps as they hold; what is left over waits for the next call.
    pub fn run(&mut self, seconds: f64) {
        self.owed += seconds;
        while self.owed >= self.dt() {
            self.owed -= self.dt();
            self.step();
        }
    }

    /// One step of the line.
    pub fn step(&mut self) {
        self.line.step();
        self.reading = MainReading {
            line: self.line.reading(),
            rating: self.line.spec().rating.value(),
            running: self.running,
            vessel: self.vessel,
            shut: self.reading.shut,
        };
    }
}

#[cfg(test)]
mod tests;
