//! What stands inside a gear case, and what becomes of it without oil (`machines-drivetrain.md` §4;
//! `damage-wear-wear-faults.md` §2.4): shafts and wheels that keep their own heat, teeth that scuff and bearings that
//! bind and at last weld.
//!
//! - **Heat.** Oil carries the shafts' heat to the case as fast as they make it. Without any it goes only by the air
//!   within and through the bearings, so they glow in a case that is hardly warm, and a thermometer in the case shows nothing.
//! - **Teeth.** Where two flanks meet they are hotter than their bulk by Blok's flash, `1.11 μ w |√v₁ − √v₂| / (B √(2a))`
//!   (`w` the load a width, `v` each flank's rolling speed, `a` Hertz's half width, `B = √(kρc)`), taken at the ends of the
//!   path, where two pairs share the load, and at the ends of its middle, where one has it all (Blok 1937; J. G. Polder,
//!   "Influence of geometrical parameters on the gear scuffing criterion", AGMA 86FTM and *Gear Technology* 1987).
//!   Past what the film between them stands they weld and tear: they scuff, and stay rough.
//! - **Bearings.** Two tapered bearings hold a shaft with a little end play. The shaft grown hotter than its case grows
//!   longer, uses the play up and presses them together: a load that turns to heat that lengthens it more.
//! - **The end.** NASA's spur gears, 88.9 mm across at 10,000 rpm and 73 kW, lasted 2 to 10 minutes once their oil was
//!   cut, and had passed some 540 °C where they failed (R. F. Handschuh, "Thermal behavior of aerospace spur gears in normal and
//!   loss-of-lubrication conditions", NASA/TM 2012). Here a bearing's rollers weld to its races at 400 °C.
//!
//! How long a film clings, how fast teeth scuff, where the rollers weld and the conductances are **estimates**.

use kn_units::{JoulesPerKelvin, Kelvin, Meters, NewtonMeters, NewtonsPerMeter, WattsPerKelvin};

/// Teeth's friction with their film, bare, and what scuffs add to each, as a share of the first's loss.
const OILED: [f64; 2] = [1.0, 2.0];
const BARE: [f64; 2] = [6.0, 4.0];
/// The friction coefficient that a share of 1 stands for.
const FRICTION: f64 = 0.05;
/// The turns over which a film left alone is flung and rubbed off, to a 1/e of it.
const CLINGS: f64 = 3000.0;
/// The contact temperature at which flanks weld, °C over 273.15: bare, and with a gear oil's film and additives.
const STANDS: [f64; 2] = [423.15, 673.15];
/// The turns over which flanks that weld are scuffed all over.
const SCUFFS: f64 = 2000.0;
/// Where a dry bearing's rollers weld to its races, K.
const WELDS: f64 = 673.15;
/// A tapered bearing's friction under load, oiled and dry.
const ROLLS: [f64; 2] = [0.0018, 0.02];
/// Steel's modulus, Pa, Poisson's ratio, contact coefficient `√(kρc)`, W·√s/(m²·K), and expansion, 1/K.
const STEEL: (f64, f64, f64, f64) = (206e9, 0.3, 13_600.0, 11.7e-6);
/// The pressure angle's cosine and sine: 20°.
const ANGLE: (f64, f64) = (0.939_692_620_785_908_4, 0.342_020_143_325_668_7);

/// How the hottest mesh in a gear case is turned by the case's shaft.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Meets {
    /// Its pinion's torque on one tooth's mesh, for each part of what the shaft's teeth carry.
    pub torque: f64,
    /// Its pinion's turns past its wheel's line of centres for each of the shaft's.
    pub turns: f64,
    /// How often a tooth of it meets one of a wheel's in each turn of the shaft.
    pub times: f64,
}

impl Meets {
    /// A pinion on the case's own shaft.
    pub const PLAIN: Self = Self { torque: 1.0, turns: 1.0, times: 1.0 };

    /// A sun of `teeth` in a planetary set whose ring of `ring` teeth stands and whose carrier is driven through `planets` planets: it turns `geared` times for
    /// each of the shaft's, and past its planets by its carrier's turning less.
    #[must_use]
    pub fn sun((teeth, ring): (f64, f64), planets: f64, geared: f64) -> Self {
        let past = geared * ring / (teeth + ring);
        Self { torque: 1.0 / (geared * planets), turns: past, times: past * planets }
    }
}

impl Default for Meets {
    fn default() -> Self {
        Self::PLAIN
    }
}

/// What stands inside a gear case.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct InnersSpec {
    /// The heat its shafts and wheels take a kelvin.
    pub heat: JoulesPerKelvin,
    /// What they give the case a kelvin, washed in oil and dry.
    pub gives: [WattsPerKelvin; 2],
    /// The pitch radius of the pinion whose teeth are the fastest: the one on the case's shaft, or a planetary set's sun ([`Meets`]).
    pub pinion: Meters,
    /// The width of its teeth.
    pub width: Meters,
    /// How many it has, and its wheel's for each of them.
    pub teeth: (f64, f64),
    /// How they are turned.
    #[serde(default)]
    pub meets: Meets,
    /// The mean diameter of the two tapered bearings on the shaft that dips, and its turns for each of the case's shaft's.
    pub bearings: (Meters, f64),
    /// How far apart they are, and their end play cold.
    pub span: (Meters, Meters),
    /// How stiff they and the case between them are along the shaft.
    pub stiffness: NewtonsPerMeter,
    /// What a welded bearing holds its shaft by.
    pub locks: NewtonMeters,
}

/// What stands inside a gear case, as it is now.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Inners {
    spec: InnersSpec,
    temperature: f64,
    /// How much of the teeth's film is left, 0 to 1.
    film: f64,
    /// How much of the flanks is scuffed, 0 to 1.
    scuffed: f64,
    /// The hottest its flanks were over the last step, K.
    contact: f64,
    /// What presses its bearings together, N.
    pressed: f64,
    seized: bool,
}

impl Inners {
    /// Sound ones at `start`.
    #[must_use]
    pub const fn new(spec: InnersSpec, start: Kelvin) -> Self {
        let t = start.value();
        Self { spec, temperature: t, film: 1.0, scuffed: 0.0, contact: t, pressed: 0.0, seized: false }
    }

    /// What it is made as.
    #[must_use]
    pub const fn spec(&self) -> &InnersSpec {
        &self.spec
    }

    /// The temperature of its shafts and wheels.
    #[must_use]
    pub fn temperature(&self) -> Kelvin {
        Kelvin::new(self.temperature).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// Sets it.
    pub const fn soak(&mut self, at: Kelvin) {
        self.temperature = at.value();
        self.contact = at.value();
    }

    /// The hottest its flanks were over the last step.
    #[must_use]
    pub fn contact(&self) -> Kelvin {
        Kelvin::new(self.contact).unwrap_or(Kelvin::STANDARD_AMBIENT)
    }

    /// How much of its flanks is scuffed, 0 to 1.
    #[must_use]
    pub const fn scuffed(&self) -> f64 {
        self.scuffed
    }

    /// Whether a bearing of it has welded, and holds its shaft.
    #[must_use]
    pub const fn seized(&self) -> bool {
        self.seized
    }

    /// Its teeth's loss, for each part of what oiled and sound ones lose.
    #[must_use]
    pub fn friction(&self) -> f64 {
        let [oiled, bare] = [OILED, BARE].map(|[sound, scuffs]| sound + scuffs * self.scuffed);
        bare + (oiled - bare) * self.film
    }

    /// How much hotter than their bulk its flanks get where they meet, carrying `torque` N·m at `rate` rad/s, K.
    #[must_use]
    pub fn flash(&self, torque: f64, rate: f64) -> f64 {
        let (r, b) = (self.spec.pinion.value(), self.spec.width.value());
        let (teeth, u) = self.spec.teeth;
        let (torque, rate) = (torque.abs() * self.spec.meets.torque, rate.abs() * self.spec.meets.turns);
        if !(r > 0.0 && b > 0.0 && teeth > 0.0 && u > 0.0 && torque > 0.0 && rate > 0.0) {
            return 0.0;
        }
        let (cos, sin) = ANGLE;
        let (tan, module) = (sin / cos, 2.0 * r / teeth);
        // Where the path of contact ends, from the pitch point, in lengths of `r sin α`: at each wheel's tip.
        let tip = |radius: f64| {
            let base = radius * cos / (radius + module);
            (1.0 - base * base).max(0.0).sqrt() / base / tan - 1.0
        };
        let (first, last) = (-u * tip(u * r), tip(r));
        let pitch = 2.0 * core::f64::consts::PI / (teeth * tan);
        let load = torque / (r * cos) / b;
        let (modulus, poisson, conducts, _) = STEEL;
        let at = |(along, share): (f64, f64)| {
            let (one, two) = ((1.0 + along).max(1e-3), (u - along).max(1e-3));
            let w = load * share;
            let bent = r * sin * one * two / (one + two);
            let half = (8.0 * w * bent * (1.0 - poisson * poisson) / (core::f64::consts::PI * modulus)).sqrt();
            let rolls = |x: f64| (rate * r * sin * x).sqrt();
            1.11 * FRICTION * self.friction() * w * (rolls(one) - rolls(two / u)).abs()
                / (conducts * (2.0 * half).sqrt())
        };
        [(first, 1.0 / 3.0), (last - pitch, 1.0), (first + pitch, 1.0), (last, 1.0 / 3.0)]
            .map(at)
            .into_iter()
            .fold(0.0, f64::max)
    }

    /// What its bearings hold their case's shaft back by, pressed together or welded, N·m.
    #[must_use]
    pub fn grips(&self) -> f64 {
        let (mean, turns) = self.spec.bearings;
        let [oiled, dry] = ROLLS;
        let welded = if self.seized { self.spec.locks.value() } else { 0.0 };
        turns.abs() * ((dry + (oiled - dry) * self.film) * self.pressed * mean.value() + welded)
    }

    /// A step of `dt` s: its teeth carried `torque` N·m at `rate` rad/s and it made `power` W, in a case at `case` K whose oil
    /// reaches it or not (`dry`). Gives what it gave the case, W.
    pub(super) fn step(&mut self, (torque, rate, power): (f64, f64, f64), (case, dry): (f64, bool), dt: f64) -> f64 {
        let turns = rate.abs() * dt / (2.0 * core::f64::consts::PI);
        self.film = if dry { self.film * libm::exp(-turns / CLINGS) } else { 1.0 };
        self.contact = self.temperature + self.flash(torque, rate);
        let [bare, oiled] = STANDS;
        if self.contact > bare + (oiled - bare) * self.film {
            self.scuffed = (self.scuffed + self.spec.meets.times * turns / SCUFFS).min(1.0);
        }
        // Toward what the case would hold it at under this power.
        let [washed, still] = self.spec.gives.map(WattsPerKelvin::value);
        let (gives, heat) = (if dry { still } else { washed }.max(1e-9), self.spec.heat.value());
        let was = self.temperature;
        let settles = case + power / gives;
        let now = settles + (was - settles) * libm::exp(-gives * dt / heat.max(1e-9));
        self.temperature = now;
        let (span, play) = self.spec.span;
        let grown = STEEL.3 * span.value() * (now - case) - play.value();
        self.pressed = (self.spec.stiffness.value() * grown).max(0.0);
        self.seized |= dry && now > WELDS;
        power - heat * (now - was) / dt
    }
}
