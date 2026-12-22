//! Water getting into an electrical box, and the current it leaks (`weather-precip.md` §4, `air-water-hydro.md` §7).
//!
//! - **What a box keeps out** is its second IP numeral's test (IEC 60529: [`Proof`]). Water past that comes in by the box's
//!   gaps, and all that falls on it once its lid is off.
//! - **Standing in water** it fills through its gaps by the orifice law, `Q = C_d A √(2 g h)`, until inside and outside are
//!   level, and drains by them as it comes out. The gaps are taken at its foot, and the air free to leave.
//! - **A film** wets what rain runs over: Nusselt's, `δ = (3 ν q L / g)^(1/3)`, for a rate `q` over a height `L`. When the rain
//!   stops it drains as Jeffreys worked out, `δ = √(ν L / (g t))` at its foot (*Proc. Camb. Phil. Soc.* 26, 1930), and dries.
//! - **Salt** on the insulation dissolves in the film, whose conductivity follows from how much there is to how much water: IEC
//!   60507's `S = (5.7 σ)^1.03`, `S` in kg/m³. What runs off takes its share along, so a drizzle over a winter's road salt leaks
//!   more than a downpour does, which washes it clean.
//! - **What leaks:** a film of conductivity `σ` passes `σ δ` for every path as wide as it is long from a live part to earth. A
//!   live part under water passes what a body of its area does to a chassis far bigger and further off, `σ √(4π A)`: exact for
//!   a sphere, 4 % over for a cube and 11 % over for a flat plate wet both sides. A battery's 1 to 2 V of electrolysis before
//!   any current flows is left out.

use kn_units::{
    CubicMeters, KilogramsPerSquareMeter, Meters, MetersPerSecond, Radians, Seconds, Siemens, SquareMeters,
};

/// Gravity, m/s², and water's kinematic viscosity at 20 °C, m²/s.
const GRAVITY: f64 = 9.806_65;
const VISCOSITY: f64 = 1.0e-6;
/// A sharp-edged gap's discharge coefficient.
const DISCHARGE: f64 = 0.6;
/// The thickest film a surface out of the water holds, m: what is over that runs off at once.
const THICKEST: f64 = 1.0e-3;

/// The conductivity of clean rain, S/m: melted snow and rain read 0.0002 to 0.005.
pub const RAIN: f64 = 0.005;
/// The conductivity of a river, a flood, or rain that has run over dirt, S/m.
pub const RIVER: f64 = 0.05;
/// The conductivity of the sea, S/m.
pub const SEA: f64 = 5.0;
/// Saturated brine's, S/m: more salt than that lies undissolved.
const BRINE: f64 = 22.0;

/// The water a box is proof against, by the second numeral of its IP code (IEC 60529, §14.2).
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Proof {
    /// 0: none.
    #[default]
    None,
    /// 1: water dripping straight down.
    Drips,
    /// 2: water falling up to 15° from upright.
    Tilted,
    /// 3: water falling up to 60° from upright.
    Spray,
    /// 4 to 6: water from any side, short of standing in it.
    Splash,
    /// 7 and 8: standing in water this deep over its foot, 1 m for a 7.
    Under(Meters),
}

impl Proof {
    /// The proof of an IP code's second numeral; an 8 is given its usual 3 m.
    #[must_use]
    pub const fn numeral(second: u8) -> Self {
        match second {
            0 => Self::None,
            1 => Self::Drips,
            2 => Self::Tilted,
            3 => Self::Spray,
            4..=6 => Self::Splash,
            7 => Self::Under(Meters::new(1.0)),
            _ => Self::Under(Meters::new(3.0)),
        }
    }

    /// Whether it keeps out rain falling `slant` from upright.
    #[must_use]
    pub fn turns_rain(self, slant: Radians) -> bool {
        let most = match self {
            Self::None => return false,
            // A drip box is tested on a table that turns level: a slant of a degree still counts as upright.
            Self::Drips => 1.0,
            Self::Tilted => 15.0,
            Self::Spray => 60.0,
            Self::Splash | Self::Under(_) => return true,
        };
        slant.value().abs() <= f64::to_radians(most)
    }

    /// Whether it keeps out water standing `depth` over its foot.
    #[must_use]
    pub fn stands_in(self, depth: Meters) -> bool {
        matches!(self, Self::Under(most) if depth.value() <= most.value())
    }
}

/// The live parts in a box.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Live {
    /// How high they stand over its foot.
    pub height: Meters,
    /// Their bare metal's area.
    pub area: SquareMeters,
    /// The paths over insulation from them to earth, their widths over their lengths, summed.
    pub paths: f64,
}

/// The wet a box stands in.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Wet {
    /// The rain on level ground.
    pub rain: MetersPerSecond,
    /// How far from upright it falls, towards the box's open side.
    pub slant: Radians,
    /// How deep water stands over the box's foot; none, or under it, at 0 and below.
    pub depth: Meters,
    /// How fast a wet surface dries.
    pub drying: MetersPerSecond,
}

/// An electrical box: a distribution board, a fuse box, a connector's housing, a battery's tray.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Enclosure {
    /// What it keeps out while it is whole and shut.
    pub proof: Proof,
    /// Its floor's area, and its height.
    pub size: (SquareMeters, Meters),
    /// Its gaps, by which water gets in past its proof and out again: drain holes, cable entries, a seal pushed in.
    pub gaps: SquareMeters,
    /// How far its lid faces from straight up: 90° for a door in a wall box.
    pub lid: Radians,
    /// Whether its lid is off.
    pub open: bool,
    /// Its live parts.
    pub live: Live,
    /// The salt, and what conducts like it, on their insulation: 5e-4 is a winter by a salted road (IEC 60815-1's light to
    /// medium).
    pub salt: KilogramsPerSquareMeter,
    level: f64,
    film: f64,
}

impl Enclosure {
    /// A dry box, shut, of a `size` (floor area, height), with `gaps`, whose lid faces `lid` from straight up.
    #[must_use]
    pub const fn new(proof: Proof, size: (SquareMeters, Meters), gaps: SquareMeters, lid: Radians, live: Live) -> Self {
        Self {
            proof,
            size,
            gaps,
            lid,
            open: false,
            live,
            salt: KilogramsPerSquareMeter::new(0.0),
            level: 0.0,
            film: 0.0,
        }
    }

    /// How deep the water stands inside.
    #[must_use]
    pub const fn level(&self) -> Meters {
        Meters::new(self.level)
    }

    /// The water inside.
    #[must_use]
    pub fn held(&self) -> CubicMeters {
        CubicMeters::new(self.level * self.size.0.value())
    }

    /// The film on its live parts' insulation.
    #[must_use]
    pub const fn film(&self) -> Meters {
        Meters::new(self.film)
    }

    /// Whether its live parts are under water.
    #[must_use]
    pub fn drowned(&self) -> bool {
        self.level > self.live.height.value()
    }

    /// Dries it out and wipes it clean: a hand with a cloth, or a new one.
    pub fn dry(&mut self) {
        (self.level, self.film, self.salt) = (0.0, 0.0, KilogramsPerSquareMeter::new(0.0));
    }

    /// What passes from its live parts to earth in water of `conductivity`, S/m.
    #[must_use]
    pub fn leak(&self, conductivity: f64) -> Siemens {
        let path = if self.drowned() {
            libm::sqrt(4.0 * core::f64::consts::PI * self.live.area.value())
        } else {
            let salty = libm::pow(self.salt.value().max(0.0) / self.film.max(1e-9), 1.0 / 1.03) / 5.7;
            return Siemens::new((conductivity + salty).min(BRINE.max(conductivity)) * self.film * self.live.paths);
        };
        Siemens::new(conductivity * path)
    }

    /// `dt` passes over it in the `wet`.
    pub fn step(&mut self, wet: &Wet, dt: Seconds) {
        let dt = dt.value().max(0.0);
        let (floor, height) = (self.size.0.value().max(1e-6), self.size.1.value().max(1e-3));
        let into = self.rained(wet);
        self.level = (self.level + into * dt).min(height);
        self.settle(wet.depth.value(), (floor, height), dt);
        let fed = libm::cbrt(3.0 * VISCOSITY * into * height / GRAVITY).min(THICKEST);
        let left = if self.drowned() {
            THICKEST
        } else if self.film > 0.0 {
            let drained = 1.0 / libm::sqrt(1.0 / (self.film * self.film) + GRAVITY * dt / (VISCOSITY * height));
            (drained - wet.drying.value().max(0.0) * dt).max(0.0)
        } else {
            0.0
        };
        self.film = left.max(fed);
        let kept = if self.drowned() { 0.0 } else { libm::exp(-into * dt / self.film.max(1e-9)) };
        self.salt = KilogramsPerSquareMeter::new(self.salt.value() * kept);
    }

    /// The rain that gets in, m/s over its floor.
    fn rained(&self, wet: &Wet) -> f64 {
        let (rain, slant) = (wet.rain.value().max(0.0), wet.slant.value());
        // Rain falling at a slant strikes a face turned from upright by its cosine and its sine's share.
        let faced = |face: f64| {
            let share = libm::cos(face) + libm::tan(slant) * libm::sin(face);
            if share > 1e-9 { share } else { 0.0 }
        };
        if self.open {
            rain * faced(self.lid.value())
        } else if self.proof.turns_rain(wet.slant) {
            0.0
        } else {
            rain * faced(self.lid.value()) * (self.gaps.value() / self.size.0.value().max(1e-6)).min(1.0)
        }
    }

    /// Water runs through its gaps towards `depth`, what stands outside.
    fn settle(&mut self, depth: f64, (floor, height): (f64, f64), dt: f64) {
        let outside = depth.clamp(0.0, height);
        // Over the lip of an open box it pours in as fast as it likes.
        let lip = height * libm::cos(self.lid.value()).max(0.0);
        if self.open && depth > lip {
            self.level = self.level.max(outside);
            return;
        }
        if outside > self.level && !self.open && self.proof.stands_in(Meters::new(depth)) {
            return;
        }
        let gap = DISCHARGE * self.gaps.value().max(0.0) * libm::sqrt(2.0 * GRAVITY) / (2.0 * floor);
        let head = outside - self.level;
        let left = (libm::sqrt(head.abs()) - gap * dt).max(0.0);
        self.level = outside - (left * left).copysign(head);
    }
}

#[cfg(test)]
mod tests;
