//! Windscreen wipers (`weather-precip.md` §4): a motor turning a crank through a worm, the crank swinging the blades, and
//! the blades' rubber dragging on the glass by what is on it. The motor is the vehicle's own (`kn_net::dc::DcMotor` on its
//! harness): it gives the crank its torque and takes its speed back, so blades dragging on dry glass draw more current and
//! run slower, and blades frozen to the glass stall it and blow its fuse.
//!
//! - **Drag.** Rubber on glass slides at a friction of about 0.2 on a full film of water and 0.9 dry, and worst of all as
//!   the glass dries, when the last of the film pulls it down, about 1.5. These are estimates: the way friction goes with the
//!   water is G. Bódai & T. J. Goda's ("Sliding friction of wiper blade", *Tribology International*, 2014), who give no
//!   figure that could be read. The blade is pressed on by about 17 N a metre of its length (Q. Wang's rig, PhD thesis,
//!   Imperial College London, 2019).
//! - **Frozen.** Ice under a parked blade holds it by its shear strength over the rubber's width; it breaks loose where
//!   the crank can pull harder than that, or when the ice has melted.
//! - **What wears it.** SAE J903 asks half a million wet strokes of a blade ([`STROKES`]). On dry glass it drags five times as hard and has no water to carry off the heat, and a stroke
//!   there takes as much of it as [`SCRAPES`] wet ones, on ice or grit more (estimates).
//! - **What it clears.** Each stroke takes the water and the loose snow off the glass; a worn blade leaves more. The view
//!   counts over the whole stroke, as the rain goes on landing behind the blade.

use kn_math::det;
use kn_units::{
    Kelvin, KilogramMetersSquared, KilogramsPerSquareMeter, Meters, NewtonMeters, Pascals, RadiansPerSecond, Seconds,
};

use crate::screen::Screen;

/// The blades' friction on wet, drying and dry glass, and the water that makes each, kg/m².
const WET: f64 = 0.2;
const TACKY: f64 = 1.5;
const DRY: f64 = 0.9;
const FLOATS: f64 = 0.02;
const DAMP: f64 = 0.004;
/// How hard a blade is pressed on, N a metre.
const PRESSED: f64 = 17.0;
/// How wide the rubber's lip lies on the glass, m, and the shear strength of ice on rubber, Pa: an estimate, a tenth of its
/// strength on metal (L. Makkonen, *J. Adhesion Science and Technology* 26, 2012).
const LIP: f64 = 5e-3;
const HOLDS: Pascals = Pascals::new(1e5);
/// How far the linkage gives before the blades must move, rad at the blade: an estimate, six degrees.
const GIVES: f64 = 0.1;
/// The least ice that holds a blade, kg/m²: a tenth of a millimetre.
const FROZEN: f64 = 0.1;
/// The wet strokes a blade lasts, and how many of them one on dry glass, or over ice, takes.
const STROKES: f64 = 5e5;
const SCRAPES: [f64; 2] = [10.0, 50.0];
/// What a new blade leaves of the water, and a worn-out one, kg/m²: estimates.
const NEW: f64 = 0.003;
const WORN: f64 = 0.04;
/// A turn of the crank, rad.
const TURN: f64 = 2.0 * core::f64::consts::PI;

/// A vehicle's wipers.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wiper {
    /// Each blade's length, and its middle's distance from its pivot.
    pub blade: Meters,
    /// The distance from the pivot to the blade's middle.
    pub arm: Meters,
    /// The blades.
    pub blades: f64,
    /// The angle each sweeps, rad.
    pub sweeps: f64,
    /// The worm's ratio, the motor's turns to one of the crank, and the share of its torque that gets through.
    pub ratio: f64,
    /// The worm's efficiency.
    pub efficiency: f64,
    /// The motor's inertia and the blades' as it feels them.
    pub inertia: KilogramMetersSquared,
    /// How worn the rubber is, 0 new to 1 worn out.
    pub worn: f64,
    /// The crank's angle, rad, from the blades' parked end.
    crank: f64,
    /// The motor's speed, rad/s.
    speed: f64,
    /// Whether ice holds the blades.
    held: bool,
}

impl Wiper {
    /// A pickup's: two 0.55 m blades swept 90°, worked by a 60 to 1 worm.
    #[must_use]
    pub fn pickup() -> Self {
        Self {
            blade: Meters::new(0.55),
            arm: Meters::new(0.35),
            blades: 2.0,
            sweeps: 0.5 * core::f64::consts::PI,
            ratio: 60.0,
            efficiency: 0.6,
            inertia: KilogramMetersSquared::new(1.0e-4),
            worn: 0.0,
            crank: 0.0,
            speed: 0.0,
            held: false,
        }
    }

    /// The motor's speed, which its element on the harness is turned at.
    #[must_use]
    pub const fn motor(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.speed)
    }

    /// Strokes there and back a minute at the speed it runs at now.
    #[must_use]
    pub fn a_minute(&self) -> f64 {
        60.0 * self.speed / (TURN * self.ratio)
    }

    /// Whether ice holds the blades to the glass.
    #[must_use]
    pub const fn held(&self) -> bool {
        self.held
    }

    /// Where the crank stands in its turn, 0 to 1.
    #[must_use]
    pub fn phase(&self) -> f64 {
        self.crank / TURN
    }

    /// How far of their sweep the blades stand from their parked end, 0 to 1: a crank-rocker's, `½ (1 − cos φ)`.
    #[must_use]
    pub fn swept(&self) -> f64 {
        0.5 * (1.0 - det::cos(self.crank))
    }

    /// The blades' friction on `screen`.
    #[must_use]
    pub fn friction(screen: &Screen) -> f64 {
        let [water, ..] = screen.bears().map(KilogramsPerSquareMeter::value);
        let between = |a: f64, b: f64, s: f64| a + (b - a) * det::clamp(s, 0.0, 1.0);
        if water < DAMP {
            between(DRY, TACKY, water / DAMP)
        } else {
            between(TACKY, WET, (water - DAMP) / (FLOATS - DAMP))
        }
    }

    /// The blades' swing for a turn of the crank where it stands, rad a rad: a crank-rocker's, `½ A sin φ`.
    fn swings(&self) -> f64 {
        0.5 * self.sweeps * det::sin(self.crank).abs()
    }

    /// The torque on the crank that drags the blades over `screen`, and the most the ice holds them with.
    fn drags(&self, screen: &Screen) -> (f64, f64) {
        let reach = self.blades * self.blade.value() * self.arm.value();
        (Self::friction(screen) * PRESSED * reach, HOLDS.value() * LIP * reach)
    }

    /// The blades pass over `screen` once, unless ice holds them: what a time skip has them do every few seconds, their turning
    /// left out.
    pub fn sweep(&mut self, screen: &mut Screen) {
        if !self.held {
            let [water, ice, frost, _] = screen.bears().map(KilogramsPerSquareMeter::value);
            let [dry, rough] = SCRAPES;
            let takes = if ice + frost > 0.0 {
                rough
            } else if water < DAMP {
                dry
            } else {
                1.0
            };
            self.worn = (self.worn + takes / STROKES).min(1.0);
            screen.wipe(KilogramsPerSquareMeter::new(NEW + (WORN - NEW) * det::clamp(self.worn, 0.0, 1.0)));
        }
    }

    /// `dt` with the motor giving `torque` less `damping` for each rad/s it turns at (what its element's drive gives), over
    /// `screen`. Each time the blades come to an end of their sweep the screen is wiped.
    pub fn turn(&mut self, (torque, damping): (NewtonMeters, f64), screen: &mut Screen, dt: Seconds) {
        let [_, ice, frost, _] = screen.bears().map(KilogramsPerSquareMeter::value);
        let (drag, holds) = self.drags(screen);
        // Parked blades freeze in; a turning crank's do not stop long enough.
        self.held = self.speed <= 0.0 && ice + frost > FROZEN || self.held && ice + frost > FROZEN;
        let geared = 1.0 / (self.ratio * self.efficiency);
        if self.held {
            // The crank takes up the linkage's give first: `½ A (1 − cos φ)` of swing, and there turns the blades by
            // `½ A sin φ` a radian.
            let half = 0.5 * self.sweeps;
            let cosine = 1.0 - (GIVES / half).min(1.0);
            let most = half * det::sqrt(1.0 - cosine * cosine) * holds * geared;
            if torque.value() <= most {
                self.speed = 0.0;
                return;
            }
            self.held = false;
        }
        let load = drag * self.swings() * geared;
        let j = self.inertia.value();
        let dt = dt.value().max(0.0);
        self.speed = ((j * self.speed + dt * (torque.value() - load)) / (j + dt * damping.max(0.0))).max(0.0);
        let before = self.crank;
        let after = before + self.speed * dt / self.ratio;
        let half = 0.5 * TURN;
        if before < half && after >= half || after >= TURN {
            self.sweep(screen);
        }
        self.crank = if after >= TURN { (after - TURN).min(TURN) } else { after };
    }
}

/// A screen washer: a tank of fluid and its pump.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wash {
    /// The fluid left, litres.
    pub litres: f64,
    /// The fluid's freezing point: water's own, or a winter mix's (ethanol at a third by mass, about −20 °C).
    pub freezes: Kelvin,
    /// The tank's temperature.
    pub at: Kelvin,
}

impl Wash {
    /// What a press of `for_` a time sprays on `area` m² of glass at 1 l a minute: nothing from an empty or a frozen tank.
    pub fn press(&mut self, for_: Seconds, area: f64) -> KilogramsPerSquareMeter {
        if self.at.value() < self.freezes.value() || area <= 0.0 {
            return KilogramsPerSquareMeter::new(0.0);
        }
        let sprays = (for_.value().max(0.0) / 60.0).min(self.litres.max(0.0));
        self.litres -= sprays;
        KilogramsPerSquareMeter::new(sprays / area)
    }

    /// `dt` in air at `air`: a tank of a few litres comes to it over about an hour (an estimate).
    pub fn stand(&mut self, air: Kelvin, dt: Seconds) {
        let share = 1.0 - det::exp(-dt.value().max(0.0) / 3_600.0);
        let to = self.at.value() + share * (air.value() - self.at.value());
        self.at = Kelvin::new(to).unwrap_or(self.at);
    }
}

#[cfg(test)]
mod tests;
