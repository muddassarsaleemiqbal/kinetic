//! The weather lab's cold-start stand (`weather.md` §8.2, bench 4): three of the machines lab's cold starts
//! (`crate::machines::cold`: a 4.5 L diesel on its starter and two batteries) soaked at the weather's own temperature:
//! one with no aid, one on its glow plugs, and one on its glow plugs with its jacket kept warm by a heater.

use kn_units::Kelvin;

use crate::machines::cold::{ColdReading, ColdSettings, ColdStart, Phase};

/// The coolant and the block with the jacket heater on, °C: a block heater's thermostat holds about this (an estimate).
const JACKET: f64 = 40.0;
/// 240 Hz steps a beat.
const PER_BEAT: u32 = 4;

/// What helps an engine start.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Aid {
    /// Nothing.
    Bare,
    /// 5 s of glow plugs before the crank and on through it.
    Glow,
    /// Glow plugs and a jacket heater.
    Jacket,
}

impl Aid {
    /// Each, in the order the engines stand.
    pub const ALL: [Self; 3] = [Self::Bare, Self::Glow, Self::Jacket];

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Bare => "no aid",
            Self::Glow => "glow plugs",
            Self::Jacket => "glow plugs and jacket heater",
        }
    }

    /// The cold start's settings on a day at `celsius`.
    fn settings(self, celsius: f64) -> ColdSettings {
        let plain = ColdSettings { celsius, ..ColdSettings::default() };
        match self {
            Self::Bare => ColdSettings { glow: false, pre_glow: 0.0, ..plain },
            Self::Glow => plain,
            Self::Jacket => ColdSettings { jacket: Some(JACKET.max(celsius)), ..plain },
        }
    }
}

/// The three engines.
pub struct Stand {
    engines: Vec<(Aid, ColdStart, Option<f64>)>,
    celsius: f64,
}

impl Stand {
    /// The engines, standing, soaked at `air`; an engine that cannot be built is left out.
    #[must_use]
    pub fn new(air: Kelvin) -> Self {
        let celsius = air.to_celsius();
        let engine = |aid: Aid| Some((aid, ColdStart::new(aid.settings(celsius))?, None));
        Self { engines: Aid::ALL.into_iter().filter_map(engine).collect(), celsius }
    }

    /// The day they are soaked at, °C.
    #[must_use]
    pub const fn celsius(&self) -> f64 {
        self.celsius
    }

    /// One 60 Hz beat of each: its plugs heat, its starter cranks it, and it runs or is let go.
    pub fn beat(&mut self) {
        for (_, engine, started) in &mut self.engines {
            for _ in 0..PER_BEAT {
                engine.step();
                if started.is_none() && engine.reading().phase == Phase::Running {
                    let glowed = engine.settings().pre_glow;
                    *started = Some(engine.reading().time - glowed);
                }
            }
        }
    }

    /// The engines, to draw.
    pub fn engines(&self) -> impl Iterator<Item = &ColdStart> {
        self.engines.iter().map(|(_, engine, _)| engine)
    }

    /// Each engine's aid, what it reads and, once it has started, how long it was cranked, s.
    pub fn readings(&self) -> impl Iterator<Item = (Aid, ColdReading, Option<f64>)> + '_ {
        self.engines.iter().map(|(aid, engine, started)| (*aid, engine.reading(), *started))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// How long each engine was cranked on a day at `celsius`, in [`Aid::ALL`]'s order; `None` where it did not start.
    fn cranked(celsius: f64) -> [Option<f64>; 3] {
        let mut stand = Stand::new(Kelvin::from_celsius(celsius).unwrap());
        for _ in 0..1_300 {
            stand.beat();
        }
        Aid::ALL.map(|of| stand.readings().find(|(aid, ..)| *aid == of).unwrap().2)
    }

    /// At −18 °C (ENG-02's morning) the engine with no aid only cranks; the two with plugs start, the one with its jacket warm the
    /// sooner, as its films are thin. At −36 °C the cold oil holds the first two fast, and it alone starts.
    #[test]
    fn a_warm_jacket_starts_where_cold_oil_holds_the_others() {
        let [bare, glow, jacket] = cranked(-18.0);
        assert!(bare.is_none(), "started bare after {bare:?} s");
        assert!(jacket.unwrap() < glow.unwrap() && glow.unwrap() < 2.0, "{glow:?} {jacket:?} s");
        let [bare, glow, jacket] = cranked(-36.0);
        assert!(bare.is_none() && glow.is_none() && jacket.is_some(), "{bare:?} {glow:?} {jacket:?}");
    }
}
