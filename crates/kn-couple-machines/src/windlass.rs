//! An anchor windlass (`docs/catalogue/lifting.md`, `winch_drum`; `docs/catalogue/marine.md`): a 12 V motor, a worm, and a gypsy whose pockets the chain's links lie in.
//!
//! - **The motor** is one of permanent magnets on a long cable: 40 A at its rated pull, hundreds when it stands.
//! - **The worm** ([`Worm`]) holds what hangs on it with the current off, which is the whole of its brake, and takes nearly half the work for it.
//! - **The gypsy** sits on its shaft by a cone. A pull that is more than that is screwed up for slips it, and the chain runs out.
//! - **The stopper** is a pawl on the chain itself: it lets chain in and none out, so that the anchor lies on the bow and not on the windlass.
//! - **Its breaker** warms with the square of the current and trips within seconds of a stall.

use kn_drivetrain::worm::Worm;
use kn_units::{Amps, MetersPerSecond, NewtonMeters, Newtons, Ohms, Radians, RadiansPerSecond, Seconds, Volts};

/// What it is made as.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WindlassSpec {
    /// Its worm.
    pub worm: Worm,
    /// Its gypsy's radius to the chain, m.
    pub gypsy: f64,
    /// Its motor's volts for each radian a second, V·s, which is its torque for each ampere, and its and its cable's resistance.
    pub constant: f64,
    /// See `constant`.
    pub winding: Ohms,
    /// What turns, at the motor, kg·m².
    pub inertia: f64,
    /// What its cone holds, screwed up by hand.
    pub cone: Newtons,
    /// What its breaker carries for good, and how long it takes to warm, s.
    pub breaker: (Amps, f64),
}

impl WindlassSpec {
    /// A 1 kW one for 8 mm chain on a boat of ten metres: 60 to 1, 16 m of chain a minute.
    #[must_use]
    pub const fn kilowatt() -> Self {
        Self {
            worm: Worm { ratio: 60.0, lead: Radians::new(0.075), flank: Radians::new(0.35), radius: 0.011 },
            gypsy: 0.06,
            constant: 0.038,
            winding: Ohms::new(0.030),
            inertia: 6e-4,
            cone: Newtons::new(7_000.0),
            breaker: (Amps::new(90.0), 60.0),
        }
    }
}

/// What its switch is held to.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Heave {
    /// Nothing.
    #[default]
    Stop,
    /// Chain in.
    Up,
    /// Chain out.
    Down,
}

/// What it does.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wound {
    /// How fast chain comes in.
    pub comes: MetersPerSecond,
    /// The current it draws.
    pub draws: Amps,
    /// Its motor's speed.
    pub motor: RadiansPerSecond,
    /// Whether its cone slips, and whether the chain lies on its stopper.
    pub slips: bool,
    /// See `slips`.
    pub stopped: bool,
}

/// One on its deck.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Windlass {
    /// What it is made as.
    pub spec: WindlassSpec,
    /// Whether its stopper is down.
    pub stopper: bool,
    /// Its motor's speed, rad/s, how far that has turned, rad, how warm its breaker is, 1 where it trips, and whether it has.
    turns: f64,
    turned: f64,
    warm: f64,
    tripped: bool,
}

impl Windlass {
    /// It at rest.
    #[must_use]
    pub const fn new(spec: WindlassSpec) -> Self {
        Self { spec, stopper: true, turns: 0.0, turned: 0.0, warm: 0.0, tripped: false }
    }

    /// How far its motor has turned.
    #[must_use]
    pub const fn turned(&self) -> Radians {
        Radians::new(self.turned)
    }

    /// Whether its breaker has tripped.
    #[must_use]
    pub const fn tripped(&self) -> bool {
        self.tripped
    }

    /// Pushes its breaker in; it stays in once it has cooled to half.
    pub fn reset(&mut self) {
        self.tripped &= self.warm > 0.5;
    }

    /// A step on `volts` with `pull` on its chain.
    pub fn step(&mut self, heave: Heave, volts: Volts, pull: Newtons, dt: Seconds) -> Wound {
        let (s, h, pull) = (self.spec, dt.value(), pull.value().max(0.0));
        let on = match heave {
            _ if self.tripped => 0.0,
            Heave::Stop => 0.0,
            Heave::Up => 1.0,
            Heave::Down => -1.0,
        };
        // The stopper takes what the chain pulls, but for what its motor takes over from it.
        let slips = pull > s.cone.value() && !self.stopper;
        let carries = pull.min(s.cone.value());
        let load = NewtonMeters::new(carries * s.gypsy);
        let friction = Worm::friction(s.worm.slides(self.turns));
        let [down, up] = s.worm.stands(load, friction).map(NewtonMeters::value);
        let ohms = s.winding.value();
        // Switched off it coasts with its leads open.
        let stall = on * volts.value() * s.constant / ohms;
        let drags = if on == 0.0 { 0.0 } else { s.constant * s.constant / ohms };
        let needs = if self.turns > 0.0 || self.turns == 0.0 && stall > up {
            up
        } else if self.turns < 0.0 || stall < down {
            down
        } else {
            stall
        };
        let next = (self.turns + h * (stall - needs) / s.inertia) / (1.0 + h * drags / s.inertia);
        self.turns = if next * self.turns < 0.0 { 0.0 } else { next };
        if self.stopper && self.turns < 0.0 {
            // Its pawl is in a link.
            self.turns = 0.0;
        }
        self.turned += self.turns * h;
        let draws = if on == 0.0 { 0.0 } else { (volts.value() - on * s.constant * self.turns) / ohms };
        let (carried, slow) = s.breaker;
        let share = draws / carried.value();
        self.warm += (share * share - self.warm) / slow * h;
        self.tripped |= self.warm > 1.0;
        let comes = self.turns / s.worm.ratio * s.gypsy;
        // Past its cone the chain runs out against that.
        let runs = if slips { ((pull - s.cone.value()) / 2_000.0).min(3.0) } else { 0.0 };
        Wound {
            comes: MetersPerSecond::new(comes - runs),
            draws: Amps::new(draws),
            motor: RadiansPerSecond::new(self.turns),
            slips,
            stopped: self.stopper && comes <= 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);
    const BOARD: Volts = Volts::new(12.6);

    fn heaves(w: &mut Windlass, heave: Heave, pull: f64, seconds: u32) -> Wound {
        (0..240 * seconds).map(|_| w.step(heave, BOARD, Newtons::new(pull), DT)).last().unwrap()
    }

    /// At its rated kilonewton some 16 m a minute for some 50 A; let go it stands with the load on its worm and draws nothing.
    #[test]
    fn it_brings_chain_in_and_holds_it_with_no_current() {
        let mut w = Windlass::new(WindlassSpec::kilowatt());
        w.stopper = false;
        let r = heaves(&mut w, Heave::Up, 1_000.0, 5);
        println!("{r:?}");
        assert!((12.0..20.0).contains(&(60.0 * r.comes.value())) && (35.0..75.0).contains(&r.draws.value()));
        let r = heaves(&mut w, Heave::Stop, 1_000.0, 5);
        assert!(r.comes.value() == 0.0 && r.draws.value() == 0.0);
        let r = heaves(&mut w, Heave::Down, 1_000.0, 5);
        assert!(r.comes.value() < -0.2);
    }

    /// On a pull that it cannot bring in it stands, draws hundreds of amperes and trips within seconds; and a pull past its cone runs the chain out, unless the stopper is down.
    #[test]
    fn it_stalls_and_trips_and_its_cone_slips() {
        let mut w = Windlass::new(WindlassSpec::kilowatt());
        let r = heaves(&mut w, Heave::Up, 6_900.0, 1);
        println!("{r:?}");
        assert!(r.comes.value() == 0.0 && r.draws.value() > 300.0 && !w.tripped());
        let _ = heaves(&mut w, Heave::Up, 6_900.0, 9);
        assert!(w.tripped());
        w.reset();
        assert!(w.tripped());
        let _ = heaves(&mut w, Heave::Stop, 100.0, 90);
        w.reset();
        assert!(!w.tripped());
        assert!(heaves(&mut w, Heave::Stop, 9_000.0, 1).comes.value() == 0.0);
        w.stopper = false;
        let r = heaves(&mut w, Heave::Stop, 9_000.0, 1);
        assert!(r.slips && r.comes.value() < -0.5);
    }
}
