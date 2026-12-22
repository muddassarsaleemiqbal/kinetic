//! An automatic transfer switch's controller (IEC 60947-6-1; NFPA 110's times for a standby set): it watches the mains and a standby set,
//! starts the set when the mains go, and moves the load over and back.
//!
//! A dip is ridden out: only when the mains have been wrong for its **notice** is the set started, and only when the set has been right
//! for a while is the load put on it, the switch open between the two for its **dead time**, in which motors lose their flux and the two
//! supplies are never joined. When the mains have been right for minutes the load goes back, and the set runs on unloaded to cool its
//! turbocharger. Should the set fail while the mains are right, the load goes back at once.

use kn_units::Seconds;

/// What a supply stands at.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Supply {
    /// Its lowest phase's voltage, as a share of rated.
    pub volts: f64,
    /// Its frequency, Hz.
    pub hertz: f64,
}

/// What of a supply is right.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Window {
    /// The least and the most voltage, as a share of rated.
    pub volts: [f64; 2],
    /// The least and the most frequency, Hz.
    pub hertz: [f64; 2],
}

impl Window {
    /// 85 to 110 % of rated and 47 to 52 Hz.
    pub const USUAL: Self = Self { volts: [0.85, 1.10], hertz: [47.0, 52.0] };

    fn holds(&self, s: Supply) -> bool {
        let within = |x: f64, [low, high]: [f64; 2]| x >= low && x <= high;
        within(s.volts, self.volts) && within(s.hertz, self.hertz)
    }
}

/// A controller's settings.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// What it takes for a supply that is right.
    pub window: Window,
    /// How long the mains are wrong before it starts the set.
    pub notice: Seconds,
    /// How long the set is right before it takes the load.
    pub warms: Seconds,
    /// How long the switch stands open between the two.
    pub dead: Seconds,
    /// How long the mains are right before the load goes back.
    pub back: Seconds,
    /// How long the set runs on without it.
    pub cools: Seconds,
}

impl Settings {
    /// A small standby set's: a second's notice, two for the set to settle, half a second open; back after five minutes, and five to cool.
    pub const STANDBY: Self = Self {
        window: Window::USUAL,
        notice: Seconds::new(1.0),
        warms: Seconds::new(2.0),
        dead: Seconds::new(0.5),
        back: Seconds::new(300.0),
        cools: Seconds::new(300.0),
    };
}

/// Where the switch stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Position {
    /// The load on the mains.
    Mains,
    /// The load on neither.
    Open,
    /// The load on the set.
    Standby,
}

/// The controller.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Transfer {
    settings: Settings,
    position: Position,
    /// Where it is going, while open.
    toward: Position,
    runs: bool,
    /// How long the mains have been wrong, the mains right, the set right, the switch open and the set without its load, s.
    wrong: f64,
    right: f64,
    ready: f64,
    open: f64,
    idle: f64,
}

impl Transfer {
    /// A controller on the mains, the set at rest.
    #[must_use]
    pub const fn new(settings: Settings) -> Self {
        let (position, toward) = (Position::Mains, Position::Mains);
        Self { settings, position, toward, runs: false, wrong: 0.0, right: 0.0, ready: 0.0, open: 0.0, idle: 0.0 }
    }

    /// Where its switch stands.
    #[must_use]
    pub const fn position(&self) -> Position {
        self.position
    }

    /// Whether it wants the set to run.
    #[must_use]
    pub const fn runs(&self) -> bool {
        self.runs
    }

    /// How long the mains have been right, on the way to taking the load back.
    #[must_use]
    pub const fn right(&self) -> Seconds {
        Seconds::new(self.right)
    }

    /// Goes on by `dt`, the mains and the set as they are; gives where its switch is to stand.
    pub fn step(&mut self, mains: Supply, set: Supply, dt: Seconds) -> Position {
        let (s, h) = (self.settings, dt.value());
        let counts = |t: f64, on: bool| if on { t + h } else { 0.0 };
        let (good, sound) = (s.window.holds(mains), s.window.holds(set));
        self.wrong = counts(self.wrong, !good);
        self.right = counts(self.right, good);
        self.ready = counts(self.ready, sound);
        let leaves = match self.position {
            Position::Mains => {
                self.runs |= self.wrong >= s.notice.value();
                self.idle = counts(self.idle, self.runs && good);
                self.runs &= self.idle < s.cools.value();
                (!good && self.runs && self.ready >= s.warms.value()).then_some(Position::Standby)
            }
            Position::Standby => {
                let recalled = self.right >= s.back.value() || (good && !sound);
                recalled.then_some(Position::Mains)
            }
            Position::Open => {
                self.open += h;
                // A supply that goes while the switch is open is not joined; the other is, if it is right.
                let (to, other) = if self.toward == Position::Mains { (good, sound) } else { (sound, good) };
                if !to && other {
                    self.toward = if self.toward == Position::Mains { Position::Standby } else { Position::Mains };
                } else if to && self.open >= s.dead.value() {
                    (self.position, self.idle) = (self.toward, 0.0);
                }
                None
            }
        };
        if let Some(to) = leaves {
            (self.position, self.toward, self.open) = (Position::Open, to, 0.0);
        }
        self.position
    }
}

#[cfg(test)]
mod tests {
    use kn_units::Seconds;

    use super::{Position, Settings, Supply, Transfer};

    const GOOD: Supply = Supply { volts: 1.0, hertz: 50.0 };
    const DEAD: Supply = Supply { volts: 0.0, hertz: 0.0 };

    /// Steps of 0.1 s with the mains as `mains` and a set that is right 5 s after it is asked for; when each change came, s.
    fn plays(mains: impl Fn(f64) -> Supply, fails: f64, until: f64) -> Vec<(f64, Position, bool)> {
        let short = Settings { back: Seconds::new(20.0), cools: Seconds::new(30.0), ..Settings::STANDBY };
        let mut t = Transfer::new(short);
        let (mut time, mut ran, mut out) = (0.0, 0.0, vec![(0.0, Position::Mains, false)]);
        while time < until {
            time += 0.1;
            ran = if t.runs() { ran + 0.1 } else { 0.0 };
            let set = if ran > 5.0 && time < fails { GOOD } else { DEAD };
            t.step(mains(time), set, Seconds::new(0.1));
            let now = (t.position(), t.runs());
            if out.last().is_some_and(|l| (l.1, l.2) != now) {
                out.push(((time * 10.0).round() / 10.0, now.0, now.1));
            }
        }
        out
    }

    /// A dip of 0.8 s changes nothing. The mains gone from 10 to 60 s: the set asked for at 11, right at 16, the load on it at 18.5 or so; back at
    /// 80 with half a second open, and the set stopped 30 s after.
    #[test]
    fn a_mains_failure_is_bridged() {
        assert_eq!(plays(|t| if (5.0..5.8).contains(&t) { DEAD } else { GOOD }, 1e9, 20.0).len(), 1);
        let seen = plays(|t| if (10.05..60.05).contains(&t) { DEAD } else { GOOD }, 1e9, 130.0);
        println!("{seen:?}");
        let near = |k: usize, at: f64, p: Position, runs: bool| {
            assert!((seen[k].0 - at).abs() < 0.35 && (seen[k].1, seen[k].2) == (p, runs), "{k}: {:?}", seen[k]);
        };
        near(1, 11.0, Position::Mains, true);
        near(2, 18.0, Position::Open, true);
        near(3, 18.5, Position::Standby, true);
        near(4, 80.0, Position::Open, true);
        near(5, 80.5, Position::Mains, true);
        near(6, 110.5, Position::Mains, false);
        assert_eq!(seen.len(), 7);
    }

    /// The set runs out of fuel at 40 s with the mains back since 30: the load goes back at once, not after its twenty seconds.
    #[test]
    fn a_failed_set_gives_the_load_back() {
        let seen = plays(|t| if (10.0..30.0).contains(&t) { DEAD } else { GOOD }, 40.0, 60.0);
        println!("{seen:?}");
        assert!(seen.iter().any(|&(t, p, _)| p == Position::Mains && (40.4..41.0).contains(&t)));
    }
}
