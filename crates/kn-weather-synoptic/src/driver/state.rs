//! The synoptic driver (`weather-synoptic.md` §1, §5.1): the live systems, stepped in exact 600 s sub-steps whether
//! the game runs in real time or skips, so a 24 h skip leaves the very same state as 24 h of play. Between sub-steps
//! each system moves and deepens in closed form, so any moment can be read without stepping.

use kn_math::det;
use kn_units::{Meters, Pascals, PascalsPerMeter, Seconds};

use super::births::{Birthplace, born};
use super::system::PressureSystem;
use crate::climate::Calendar;
use crate::wind::Gradient;

/// The sub-step, s.
pub const STEP: f64 = 600.0;

/// The most systems alive at once.
pub const MAX_SYSTEMS: usize = 12;

/// Sea-level pressure with no system, Pa.
const BASE_PRESSURE: f64 = 101_325.0;

/// The floor stacked lows ease onto, Pa, and the width of the easing.
const FLOOR: f64 = 92_000.0;
const FLOOR_EASE: f64 = 500.0;

/// The sub-steps run before the game's time 0, so the first day already has its weather: ten days, longer than any
/// low lives, which take six at most. A slow high can take 22, and the few that would be older than ten are left out.
const SPIN_UP: u64 = 1_440;

/// The prevailing westerly's pressure gradient, Pa/m toward the north: −ρ f u for 5 m/s at 50° N.
const WESTERLY: f64 = -6.7e-4;

/// What the driver is built from.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Settings {
    /// The world's seed.
    pub seed: u64,
    /// The career's short year.
    pub calendar: Calendar,
    /// Whether lows are capped at a fresh gale for new players.
    pub mild: bool,
    /// The playable map's width (it is square, from its south-west corner).
    pub world: Meters,
}

impl Default for Settings {
    fn default() -> Self {
        Self { seed: 0, calendar: Calendar::default(), mild: false, world: Meters::new(128_000.0) }
    }
}

/// The moving lows and highs round the map.
#[derive(Clone, Debug, PartialEq)]
pub struct SynopticDriver {
    settings: Settings,
    /// Sub-steps done since the spin-up began.
    steps: u64,
    systems: Vec<PressureSystem>,
}

impl SynopticDriver {
    /// A driver at the game's time 0, after ten days of spin-up (its last sub-step starts at time 0).
    #[must_use]
    pub fn new(settings: Settings) -> Self {
        let mut driver = Self { settings, steps: 0, systems: Vec::new() };
        driver.step();
        while driver.steps < SPIN_UP {
            driver.step();
        }
        driver
    }

    /// A driver at the game's time 0 holding just `systems`, for a set scene: births resume once it steps.
    #[must_use]
    pub fn with_systems(settings: Settings, systems: Vec<PressureSystem>) -> Self {
        let mut systems = systems;
        systems.truncate(MAX_SYSTEMS);
        Self { settings, steps: SPIN_UP, systems }
    }

    /// A driver from its saved parts: what it was built from, the sub-steps it had taken since its spin-up began, and
    /// its live systems.
    #[must_use]
    pub fn from_parts(settings: Settings, steps: u64, systems: Vec<PressureSystem>) -> Self {
        let mut systems = systems;
        systems.truncate(MAX_SYSTEMS);
        Self { settings, steps, systems }
    }

    /// The sub-steps taken since the spin-up began, for saving.
    #[must_use]
    pub fn steps(&self) -> u64 {
        self.steps
    }

    /// What it was built from.
    #[must_use]
    pub fn settings(&self) -> &Settings {
        &self.settings
    }

    /// The start of the last sub-step taken.
    #[must_use]
    pub fn time(&self) -> Seconds {
        Self::start(self.steps)
    }

    /// The live systems.
    #[must_use]
    pub fn systems(&self) -> &[PressureSystem] {
        &self.systems
    }

    /// The game time at which sub-step `n` (counted from the spin-up) starts.
    fn start(n: u64) -> Seconds {
        let n = f64::from(u32::try_from(n).unwrap_or(u32::MAX));
        Seconds::new((n - f64::from(u32::try_from(SPIN_UP).unwrap_or(0))) * STEP)
    }

    /// Takes every sub-step that starts at or before `time`, one at a time, in real time and in a skip alike.
    pub fn advance_to(&mut self, time: Seconds) {
        while Self::start(self.steps.saturating_add(1)).value() <= time.value() && self.steps < u64::from(u32::MAX) {
            self.step();
        }
    }

    /// One sub-step: drop the systems whose life is over, then the births.
    fn step(&mut self) {
        self.steps = self.steps.saturating_add(1);
        let time = Self::start(self.steps);
        self.systems.retain(|system| !system.is_over(time));
        let place = Birthplace {
            seed: self.settings.seed,
            step: self.steps,
            time,
            season: self.settings.calendar.season(time),
            world: self.settings.world.value(),
            mild: self.settings.mild,
            length: STEP,
        };
        for system in born(&place) {
            if self.systems.len() < MAX_SYSTEMS {
                self.systems.push(system);
            }
        }
    }

    /// Sea-level pressure at (`east`, `north`) at `time` (no earlier than [`Self::time`]) and its gradient: the
    /// systems' sum over 1013.25 hPa and the prevailing westerly's gentle slope, eased onto a 920 hPa floor (the
    /// deepest recorded North Atlantic low was about 914 hPa).
    #[must_use]
    pub fn pressure(&self, time: Seconds, east: Meters, north: Meters) -> (Pascals, Gradient) {
        let middle = 0.5 * self.settings.world.value();
        let mut sum = BASE_PRESSURE + WESTERLY * (north.value() - middle);
        let mut gradient = Gradient { east: PascalsPerMeter::new(0.0), north: PascalsPerMeter::new(WESTERLY) };
        for system in &self.systems {
            let (share, slope) = system.pressure(time, east.value(), north.value());
            sum += share.value();
            gradient.east += slope.east;
            gradient.north += slope.north;
        }
        let x = (sum - FLOOR) / FLOOR_EASE;
        if x > 30.0 {
            return (Pascals::new(sum), gradient);
        }
        let eased = det::exp(x);
        let scale = eased / (1.0 + eased);
        gradient.east *= scale;
        gradient.north *= scale;
        (Pascals::new(FLOOR + FLOOR_EASE * det::ln(1.0 + eased)), gradient)
    }

    /// A hash of every bit of its state, for checking that two runs agree exactly.
    #[must_use]
    pub fn digest(&self) -> u64 {
        let mut hash = Fnv::default();
        hash.add(self.steps);
        for s in &self.systems {
            for value in [s.east.value(), s.north.value(), s.born.value(), s.life.value(), s.peak.value()] {
                hash.add(value.to_bits());
            }
            for value in
                [s.radius.value(), s.speed_east.value(), s.speed_north.value(), s.sways.0.value(), s.sways.1.value()]
            {
                hash.add(value.to_bits());
            }
        }
        hash.0
    }
}

/// FNV-1a over 64-bit words (Fowler, Noll and Vo).
pub struct Fnv(pub u64);

impl Default for Fnv {
    fn default() -> Self {
        Self(0xCBF2_9CE4_8422_2325)
    }
}

impl Fnv {
    /// Adds a word, a byte at a time.
    pub fn add(&mut self, word: u64) {
        for byte in word.to_le_bytes() {
            self.0 = (self.0 ^ u64::from(byte)).wrapping_mul(0x0000_0100_0000_01B3);
        }
    }
}
