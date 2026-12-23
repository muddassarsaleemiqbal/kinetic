//! A level crossing that trains work by themselves (`world-places-validator.md` §7.1): when its lights change, when its barriers go down and when they rise.
//!
//! The times are the Irish Commission for Railway Regulation's for an automatic half barrier crossing (guideline RSC-G-006-B, section 5, §5.6): amber for five seconds, then red; the barriers start down
//! six to eight seconds after that, and the fastest train is there no sooner than 37 s after the first amber, a second more for each three metres past fifteen that the crossing is long.
//! The lights go on until the barriers are right up again. If the next train is already on its way and the road could not be open for nine seconds, it stays shut.
//!
//! **It fails shut.** With no power there are no lights and nothing holds the barriers up. A light that is out keeps them down.

use kn_units::{Meters, MetersPerSecond, Seconds};
use serde::{Deserialize, Serialize};

/// How long the amber shows, and the red before the barriers start down, s.
const AMBER: f64 = 5.0;
const RED: f64 = 7.0;
/// The least time from the first amber to a train on a crossing this long, s and m, and how many metres more ask for another second.
const WARNS: (f64, f64, f64) = (37.0, 15.0, 3.0);
/// The least time that the road is opened for, s.
const OPENS: f64 = 9.0;

/// How far before a crossing `long` across a train going at `fastest` must set it off.
#[must_use]
pub fn strikes_in(fastest: MetersPerSecond, long: Meters) -> Meters {
    let (least, short, each) = WARNS;
    Meters::new(fastest.value().abs() * (least + ((long.value() - short) / each).max(0.0)))
}

/// What the road's lights show.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum Lights {
    /// Nothing.
    #[default]
    Dark,
    /// Amber, and the bells.
    Amber,
    /// Red, one side and then the other, and the bells.
    Red,
}

/// What it finds.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Finds {
    /// Whether a train is between its strike-in and the crossing's far side.
    pub train: bool,
    /// How soon the next one after that will strike in, where one is known of.
    pub next: Option<Seconds>,
    /// Whether every barrier is right up.
    pub raised: bool,
    /// Whether all its lights are whole.
    pub whole: bool,
}

/// The crossing's own sequence.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Crossing {
    /// How long ago a train set it off, s.
    since: Option<f64>,
    /// Whether that train has gone, and its barriers are on their way up.
    rising: bool,
}

impl Crossing {
    /// What the lights show.
    #[must_use]
    pub fn lights(&self) -> Lights {
        match self.since {
            None => Lights::Dark,
            Some(t) if t < AMBER => Lights::Amber,
            Some(_) => Lights::Red,
        }
    }

    /// Whether its barriers are to stand up.
    #[must_use]
    pub fn up(&self) -> bool {
        self.rising || self.since.is_none_or(|t| t < AMBER + RED)
    }

    /// Goes on by `dt` by what it `finds`.
    pub fn step(&mut self, finds: &Finds, dt: Seconds) {
        let Some(since) = self.since else {
            if finds.train || !finds.whole {
                self.since = Some(0.0);
            }
            return;
        };
        self.since = Some(since + dt.value().max(0.0));
        let soon = finds.next.is_some_and(|t| t.value() < OPENS);
        if finds.train || !finds.whole {
            // Another train: down again, its lights red all along.
            if self.rising {
                (self.rising, self.since) = (false, Some(AMBER + RED));
            }
        } else if !soon || self.rising {
            self.rising = true;
            if finds.raised {
                *self = Self::default();
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(0.25);
    const QUIET: Finds = Finds { train: false, next: None, raised: true, whole: true };

    /// 130 km/h on a 12 m crossing must strike in 1,336 m off. Five seconds amber, seven red, then down. Once the train is by, up, red until they are.
    #[test]
    fn a_train_shuts_it_and_opens_it() {
        assert!((strikes_in(MetersPerSecond::new(130.0 / 3.6), Meters::new(12.0)).value() - 1_336.1).abs() < 0.1);
        assert!((strikes_in(MetersPerSecond::new(10.0), Meters::new(21.0)).value() - 390.0).abs() < 1e-9);
        let mut c = Crossing::default();
        c.step(&QUIET, DT);
        assert!(c.up() && c.lights() == Lights::Dark);
        let train = Finds { train: true, ..QUIET };
        let mut seen = Vec::new();
        for n in 0..200 {
            c.step(&train, DT);
            let now = (c.lights(), c.up());
            if seen.last().is_none_or(|(_, was)| *was != now) {
                seen.push((n, now));
            }
        }
        assert_eq!(seen, [(0, (Lights::Amber, true)), (20, (Lights::Red, true)), (48, (Lights::Red, false))]);
        let lowered = Finds { raised: false, ..QUIET };
        // Another strikes in in five seconds: it stays shut.
        c.step(&Finds { next: Some(Seconds::new(5.0)), ..lowered }, DT);
        assert!(!c.up());
        c.step(&lowered, DT);
        assert!(c.up() && c.lights() == Lights::Red);
        // One that comes while they rise sends them down at once.
        c.step(&Finds { train: true, ..lowered }, DT);
        assert!(!c.up() && c.lights() == Lights::Red);
        c.step(&lowered, DT);
        c.step(&QUIET, DT);
        assert_eq!(c, Crossing::default());
    }

    /// A light that is out shuts it until it is mended.
    #[test]
    fn a_dead_light_keeps_it_shut() {
        let mut c = Crossing::default();
        (0..300).for_each(|_| c.step(&Finds { whole: false, ..QUIET }, DT));
        assert!(!c.up());
        c.step(&QUIET, DT);
        assert!(c.up());
    }
}
