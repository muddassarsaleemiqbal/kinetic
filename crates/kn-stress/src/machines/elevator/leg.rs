//! The elevator's casing (`docs/decisions.md` §1019): the dust that hangs in it, the head pulley's lagging that a standing belt rubs hot, and what the one does to the other.

use kn_fire::dust::{Bin, Burning, GRAIN};
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Pascals, Seconds, SquareMeters};

/// The casing's room, m³, two trunks of 0.35 by 0.25 m, 22 m tall, with its head and boot; its panels, m², and what opens them; and what sheet steel of 2 mm holds, Pa (**estimates**).
const ROOM: f64 = 4.5;
const PANELS: (f64, f64) = (0.40, 1.0e4);
const HOLDS: f64 = 3.0e4;
/// The dust that hangs in it for each tonne an hour that goes up, kg/m³ (an **estimate**: 150 g at 50 t/h; legs at work are found well over the least that burns, Eckhoff, section 1.5), how long it takes to come and to settle, s, and the
/// share that a fan leaves.
const HANGS: f64 = 3.0e-3;
const COMES: f64 = 15.0;
const SETTLES: f64 = 300.0;
const DRAWN: f64 = 0.15;
/// The lagging that rubs: its skin's heat, J/K, the 2.4 mm of rubber that a minute warms round the pulley, what it loses, W/K, its share of the rubbing, the belt having the rest, and the air round it, °C.
const LAGGING: (f64, f64, f64) = (1_900.0, 6.0, 0.5);
const AIR: f64 = 15.0;

/// The casing.
#[derive(Clone, Copy, Debug)]
pub struct Leg {
    /// Whether its panels are fitted, and whether a fan draws its dust off.
    pub panels: bool,
    /// See `panels`.
    pub drawn: bool,
    hangs: f64,
    celsius: f64,
    burning: Option<Burning>,
}

impl Leg {
    pub(super) const fn new() -> Self {
        Self { panels: true, drawn: false, hangs: 0.0, celsius: AIR, burning: None }
    }

    /// The dust in its air, g/m³, and the lagging's temperature, °C.
    #[must_use]
    pub const fn dust(&self) -> (f64, f64) {
        (1e3 * self.hangs, self.celsius)
    }

    /// The most pressure its dust has given, Pa, and whether its casing has burst; none while it has not gone off.
    #[must_use]
    pub fn blast(&self) -> Option<(f64, bool)> {
        self.burning.map(|b| (b.pressure(&GRAIN)[1].value(), b.opened().1))
    }

    pub(super) const fn gone_off(&self) -> bool {
        self.burning.is_some()
    }

    /// A step of `dt` with `over` tonnes an hour going up and the pulley rubbing with `rubs`, W.
    pub(super) fn step(&mut self, over: f64, rubs: f64, dt: f64) {
        let (holds, loses, share) = LAGGING;
        self.celsius += (share * rubs - loses * (self.celsius - AIR)) * dt / holds;
        if let Some(b) = &mut self.burning {
            self.hangs = 0.0;
            if !b.over_with(&GRAIN) {
                let area = if self.panels { PANELS.0 } else { 0.0 };
                let bin = Bin {
                    volume: CubicMeters::new(ROOM),
                    panels: SquareMeters::new(area),
                    opens: Pascals::new(PANELS.1),
                    holds: Pascals::new(HOLDS),
                };
                b.step(&GRAIN, &bin, Seconds::new(dt));
            }
            return;
        }
        let to = HANGS * over * if self.drawn { DRAWN } else { 1.0 };
        let takes = if to > self.hangs || self.drawn { COMES } else { SETTLES };
        self.hangs += (to - self.hangs) * dt / takes;
        if self.celsius >= GRAIN.smoulders {
            self.burning = GRAIN.lit(KilogramsPerCubicMeter::new(self.hangs));
        }
    }
}
