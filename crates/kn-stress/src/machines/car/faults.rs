//! What goes wrong with its gearbox's valves: on the automatic, the solenoid that feeds pack A jams shut, or pack A's cylinder leaks, or the one that feeds pack C
//! jams open; on the belt, the cylinders that squeeze its pulleys leak. The twin clutch has none here.

use kn_drivetrain::gearbox::Solenoid;

use super::{CarRig, Fitted};

/// The pack a valve fails on: A, shut in first to fourth, or C, shut in second and sixth; and how wide its cylinder's leak is, against its feed.
const FORWARD: usize = 0;
const BRAKE: usize = 2;
const LEAK: f64 = 1.6;
/// How wide the pulleys' cylinders leak.
const SEEPS: f64 = 2.0;

/// Its gearbox's valves.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ValveReading {
    /// How the automatic's packs A and C are fed, or the belt's pulleys.
    pub fed: [Solenoid; 2],
    /// Whether its controller has found a pack that has failed and keeps to the gears it has left.
    pub limps: bool,
    /// What each of the automatic's packs is burning now, W.
    pub burns: [f64; 5],
    /// How fast the belt slides on its pulley, m/s, and how deep it has scored it, m.
    pub belt: [f64; 2],
}

impl CarRig {
    /// Spoils its gearbox's valves the next way, or mends them; and says how they are.
    pub fn spoil_valve(&mut self) -> &'static str {
        match self.fitted {
            Fitted::Automatic { gearbox, .. } => {
                let Some(b) = self.stand.line.get_mut(gearbox) else { return "" };
                let (forward, brake, word) = match (b.valve(FORWARD), b.valve(BRAKE)) {
                    (Solenoid::Sound, Solenoid::Sound) => (
                        Solenoid::Shut,
                        Solenoid::Sound,
                        "the solenoid of its first four gears' clutch has jammed shut",
                    ),
                    (Solenoid::Shut, _) => {
                        (Solenoid::Leaks(LEAK), Solenoid::Sound, "that clutch's cylinder leaks past its seals")
                    }
                    (Solenoid::Leaks(_), _) => {
                        (Solenoid::Sound, Solenoid::Open, "the solenoid of second and sixth's brake has jammed open")
                    }
                    _ => (Solenoid::Sound, Solenoid::Sound, "new solenoids and seals"),
                };
                b.set_valve(FORWARD, forward);
                b.set_valve(BRAKE, brake);
                word
            }
            Fitted::Belt { belt, .. } => {
                let Some(b) = self.stand.line.get_mut(belt) else { return "" };
                if b.valve() == Solenoid::Sound {
                    b.set_valve(Solenoid::Leaks(SEEPS));
                    "the cylinders that squeeze its pulleys leak: the belt slips and scores them"
                } else {
                    b.set_valve(Solenoid::Sound);
                    b.renew();
                    "new seals, new pulleys and a new belt"
                }
            }
            Fitted::Twin(_) => "a twin clutch has none of these valves: Tab for the automatic or the belt",
        }
    }

    pub(super) fn valves(&self) -> ValveReading {
        match self.fitted {
            Fitted::Automatic { gearbox, .. } => {
                self.stand.line.get(gearbox).map_or_else(ValveReading::default, |b| ValveReading {
                    fed: [b.valve(FORWARD), b.valve(BRAKE)],
                    limps: b.limps(),
                    burns: core::array::from_fn(|k| b.packs().get(k).map_or(0.0, kn_drivetrain::Part::heat)),
                    belt: [0.0; 2],
                })
            }
            Fitted::Belt { belt, .. } => {
                let rate = |s| self.stand.motion(s).1;
                self.stand.line.get(belt).map_or_else(ValveReading::default, |b| {
                    let slides = (rate(self.input) - b.ratio() * rate(self.output)) * b.pitch().value();
                    ValveReading { fed: [b.valve(); 2], belt: [slides, b.scored().value()], ..ValveReading::default() }
                })
            }
            Fitted::Twin(_) => ValveReading::default(),
        }
    }
}

#[cfg(test)]
mod tests;
