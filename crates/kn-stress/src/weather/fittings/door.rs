//! The parked pickup's door and its electric window: the glass gathers the weather's ice as the windscreen does, and someone in the cab tries
//! the switch when asked to.

use kn_couple_weather::cab::Within;
use kn_couple_weather::screen::Meets;
use kn_couple_weather::{Asks, Screen, Window};
use kn_units::{Amps, Kelvin, KilogramsPerSquareMeterSecond, Meters, NewtonMeters, Radians, Seconds};
use kn_weather_synoptic::PrecipKind;

/// How steep a door's glass is, rad from level (75°).
const RAKE: Radians = Radians::new(1.31);
/// The lift's motor on a parked pickup's battery: V, V·s/rad and Ω with its wiring (as the window's own tests have it).
const MOTOR: (f64, f64, f64) = (12.4, 0.02, 0.46);
/// The lift's step, s, and how long whoever is at the switch leans on it before giving up.
const FINE: f64 = 1.0 / 240.0;
const LEANS: f64 = 6.0;

/// What the door reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Door {
    /// How far its window is open, and how far it goes.
    pub open: [Meters; 2],
    /// What its motor draws.
    pub draws: Amps,
    /// Whether ice holds the glass, and whether the motor's own cut-out is open.
    pub held: bool,
    /// See [`Door::held`].
    pub cut: bool,
}

/// The door.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Leaf {
    glass: Screen,
    window: Window,
    asks: Asks,
    leant: f64,
    air: Kelvin,
    amps: f64,
}

impl Leaf {
    pub(super) fn new(air: Kelvin) -> Self {
        let glass = Screen::new(RAKE, air);
        Self { glass, window: Window::pickup(), asks: Asks::Rest, leant: 0.0, air, amps: 0.0 }
    }

    /// Someone puts a finger on the switch: down when the window is shut, and up when it is not.
    pub(super) fn try_it(&mut self) {
        self.asks = if self.window.open().value() > 1e-3 { Asks::Up } else { Asks::Down };
        self.leant = 0.0;
    }

    /// `dt` in the weather it `meets`, the cab as `cab` has it; where it is `live`, its motor is left to [`Leaf::turn`].
    pub(super) fn stand(&mut self, meets: &Meets, cab: &Within, (dt, live): (Seconds, bool)) {
        self.glass.set_cab(cab.air, false);
        // Down in its door it is out of the rain and the snow.
        let [open, travel] = [self.window.open(), self.window.travel].map(Meters::value);
        let falls =
            if open > 0.5 * travel { (PrecipKind::None, KilogramsPerSquareMeterSecond::new(0.0)) } else { meets.falls };
        self.glass.step(&Meets { falls, ..*meets }, dt);
        self.air = meets.around.air;
        if !live {
            self.turn(dt);
        }
    }

    /// Its motor turns for `dt`.
    pub(super) fn turn(&mut self, dt: Seconds) {
        let (volts, k, ohms) = MOTOR;
        // Long after the switch was let go of nothing happens in the door but the cut-out's cooling.
        let mut left = dt.value();
        while left > 1e-9 {
            if self.asks == Asks::Rest && self.window.motor().value() == 0.0 {
                self.window.warms(Amps::ZERO, Seconds::new(left));
                self.amps = 0.0;
                break;
            }
            let step = left.min(FINE);
            left -= step;
            let across = volts * f64::from(self.window.relay(self.asks));
            let gives = (NewtonMeters::new(k * across / ohms), k * k / ohms);
            self.window.turn(gives, (&self.glass, self.air), None, Seconds::new(step));
            let amps = (across - k * self.window.motor().value()) / ohms;
            self.window.warms(Amps::new(amps), Seconds::new(step));
            self.amps = amps.abs();
            self.leant += step;
            if self.leant >= LEANS || self.there() {
                self.asks = Asks::Rest;
            }
        }
    }

    /// Whether the glass is where it was asked to go.
    fn there(&self) -> bool {
        let open = self.window.open().value();
        match self.asks {
            Asks::Rest => true,
            Asks::Up => open <= 0.0,
            Asks::Down => open >= self.window.travel.value(),
        }
    }

    pub(super) const fn reads(&self) -> Door {
        Door {
            open: [self.window.open(), self.window.travel],
            draws: Amps::new(self.amps),
            held: self.window.held(),
            cut: self.window.cut(),
        }
    }
}
