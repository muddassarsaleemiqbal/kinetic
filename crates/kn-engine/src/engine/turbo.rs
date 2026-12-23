//! What becomes of a turbocharger's bearings and seals (`machines-engines.md` §2.3 and "runaway"): its shaft floats on the
//! engine's oil, and the same oil is what a failed one lets into the engine.
//!
//! - **Starved.** Under half a bar of oil the film goes: the bearings' drag rises up to [`DRY`] times, and they are worn
//!   out by as much sliding as [`SECONDS`] at the wheel's full speed gives (Archard).
//! - **Shut down hot.** With the engine stopped no oil carries the turbine's heat away from the bearings, and they get hotter than they
//!   ran; above [`COKES`] what is left in them cokes, and wears them.
//! - **In surge** the flow turns round five to fifteen times a second and throws the shaft against its thrust bearing each time, which ten
//!   minutes of it at full speed wear out.
//! - **Dusty air** past a torn filter blunts the compressor's blades: it gives less boost and heats the air more.
//! - **Oversped.** A wheel past [`BURST`] at its rim bursts.
//! - **Worn out,** the shaft lets its wheels touch and stands: the engine breathes through a stopped compressor. Its
//!   seals have opened on the way there, and the oil the gallery drives through them goes half into the exhaust, where it
//!   smokes blue, and half into the intake, where a diesel burns it whether its rack is open or not. It runs away until
//!   its air is shut off, its oil is gone or it comes apart.
//!
//! Each number is an estimate (`docs/decisions.md` §608).

use kn_math::det;

/// The oil pressure below which the shaft's film begins to go, Pa (`machines-engines.md` §2.3).
const FILM: f64 = 0.5e5;
/// How long the oil left in the bearings holds once its pressure is gone, s.
const LASTS: f64 = 4.0;
/// The bearings' drag with no film, over a good one's (`machines-engines.md` §2.3: 50 to 200).
const DRY: f64 = 100.0;
/// How long dry bearings last at a rim speed of [`RIM`], s.
const SECONDS: f64 = 5.0;
/// A compressor wheel's rim speed at full boost, m/s.
const RIM: f64 = 450.0;
/// The rim speed a cast aluminium wheel bursts at, m/s.
const BURST: f64 = 620.0;
/// The bearing housing's temperature above which oil left standing in it cokes, K.
const COKES: f64 = 550.0;
/// The kelvin-seconds past [`COKES`] with no oil through them that wear the bearings out (a hundredth for each stop from
/// full load).
const COKED: f64 = 3.0e6;
/// How far between the oil and the turbine's casting the bearing housing stands: with the oil running through it, and
/// without.
const SOAKED: [f64; 2] = [0.1, 0.6];
/// How long the turbine's casting takes to warm through, and to cool to the air once the engine stands, and how long the
/// bearing housing beside it takes to follow, s.
const WARMS: [f64; 3] = [60.0, 1_200.0, 90.0];
/// The wear at which the seals begin to open.
const SEALS: f64 = 0.7;
/// The seals' opening once the shaft is worn out, for each metre of the wheel's diameter, m²/m: a quarter of the gap round a
/// shaft an eighth of the wheel's that has 0.05 mm of play; the drain takes the rest.
const GAP: f64 = 5.0e-6;
/// How long a compressor in surge takes to wear its thrust bearing out at [`RIM`], s: the blows go by the head it loses, its rim speed's square.
const SURGES: f64 = 600.0;
/// The dust that eats a compressor's blades away at [`RIM`], kg for each square metre of its wheel's face: a 53 mm wheel stands 150 g, about as
/// much as wears its engine's rings out.
const EATS: f64 = 68.0;
/// Engine oil's density, kg/m³.
const OIL: f64 = 870.0;

/// The state of a turbocharger's shaft.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shaft {
    /// How far its bearings are gone, 0 new to 1 standing.
    pub worn: f64,
    /// Its turbine casting's temperature and its bearing housing's, K (0 until it first runs).
    pub metal: [f64; 2],
    /// How far dust has eaten its compressor's blades, 0 new to 1.
    #[serde(default)]
    pub blades: f64,
    /// The pressure its film stands at: the oil's, or what the oil left in the bearings still gives, Pa.
    pub film: f64,
}

/// What works on a turbocharger's shaft over a step.
pub(super) struct Working {
    /// Its speed, rad/s, and its compressor wheel's diameter, m.
    pub wheel: (f64, f64),
    /// The oil's pressure (gauge, Pa) and temperature (K).
    pub oil: (f64, f64),
    /// The turbine's gas and the air round it, K.
    pub gas: (f64, f64),
    /// True while the crank turns.
    pub turning: bool,
    /// True while its compressor surges.
    pub surging: bool,
    /// The dust in the air it draws, kg/s.
    pub dust: f64,
}

impl Shaft {
    /// True while it turns freely enough to turn at all.
    #[must_use]
    pub fn turns(&self) -> bool {
        self.worn < 1.0
    }

    /// How bare its bearings are, 0 on a film to 1.
    fn bare(&self) -> f64 {
        (1.0 - self.film / FILM).clamp(0.0, 1.0)
    }

    /// Its bearings' drag over a well-oiled shaft's.
    pub(super) fn drag(&self) -> f64 {
        1.0 + (DRY - 1.0) * self.bare()
    }

    /// The oil it lets through its seals at `pressure`, for a wheel of `diameter`, kg/s: half to the intake, half to the
    /// exhaust.
    #[must_use]
    pub fn seeps(&self, pressure: f64, diameter: f64) -> f64 {
        let open = ((self.worn - SEALS) / (1.0 - SEALS)).clamp(0.0, 1.0);
        0.61 * GAP * diameter * open * det::sqrt(2.0 * OIL * pressure.max(0.0))
    }

    /// `dt` s of its life.
    pub(super) fn wear(&mut self, w: &Working, dt: f64) {
        let (speed, diameter) = w.wheel;
        let rim = 0.5 * speed * diameter;
        self.film = w.oil.0.max(self.film.min(2.0 * FILM) * LASTS / (LASTS + dt));
        let bare = self.bare();
        let [running, soaking] = SOAKED;
        let [warms, cools, follows] = WARMS;
        if self.metal[0] <= 0.0 {
            self.metal = [w.oil.1; 2];
        }
        let (gas, air) = w.gas;
        let (aim, lag) = if w.turning { (gas, warms) } else { (air, cools) };
        self.metal[0] += (aim - self.metal[0]) * dt / (lag + dt);
        let soaks = w.oil.1 + (running + (soaking - running) * bare) * (self.metal[0] - w.oil.1).max(0.0);
        self.metal[1] += (soaks - self.metal[1]) * dt / (follows + dt);
        let part = rim / RIM;
        self.worn += bare * dt * (part / SECONDS + (self.metal[1] - COKES).max(0.0) / COKED);
        self.worn += if w.surging { dt / SURGES * part * part } else { 0.0 };
        // Hard grit wears metal by its energy.
        let face = 0.25 * core::f64::consts::PI * diameter * diameter;
        self.blades = (self.blades + w.dust.max(0.0) * dt * part * part / (EATS * face)).min(1.0);
        if rim > BURST {
            self.worn = 1.0;
        }
        self.worn = self.worn.min(1.0);
    }
}
