//! A part's exposed surface: its metal under its finish, losing wall by ISO 9224 at the atmosphere's class.
//!
//! Intact paint lets 2 % of the bare rate through as underfilm creep until something chips it. Hot-dip galvanising
//! corrodes sacrificially at zinc's own rate in the air (ISO 9223's band for zinc, its exponent ISO 9224's for zinc)
//! until its zinc is gone, and only then does the steel beneath lose wall (`damage-wear-wear-faults.md` §3.2). A part
//! in contact with a dissimilar metal and wet with salt water loses four times its own rate, its share of a galvanic
//! couple (ASTM G82-98's galvanic series).

use kn_units::{Meters, Seconds};

use crate::class::{Alloy, Class};
use crate::layer::{Layer, STEEL_EXPONENT, YEAR, ZINC_EXPONENT};

/// What underfilm creep lets through intact paint, as a share of the bare rate.
const UNDER_PAINT: f64 = 0.02;

/// How much faster the anodic side of a wet galvanic couple corrodes.
const GALVANIC: f64 = 4.0;

/// The base metal.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum Metal {
    /// Plain carbon steel.
    CarbonSteel,
    /// An aluminium alloy.
    Aluminium(Alloy),
}

/// The protective finish over the base metal.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Finish {
    /// None.
    Bare,
    /// Paint, powder coat or e-coat.
    Painted,
    /// A hot-dip zinc coat of this thickness.
    Galvanised(Meters),
}

/// One stretch of time in one atmosphere.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Segment {
    /// How long it lasts.
    pub duration: Seconds,
    /// The atmosphere's corrosivity.
    pub class: Class,
}

/// A corroding surface.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Surface {
    /// The base metal.
    pub metal: Metal,
    /// The finish.
    pub finish: Finish,
    /// Whether it touches a dissimilar metal with no isolator, as the anode of the pair.
    pub galvanic: bool,
    /// Whether its paint is chipped or scratched through.
    chipped: bool,
    /// The zinc coat, when galvanised.
    zinc: Layer,
    /// The base metal.
    base: Layer,
}

impl Surface {
    /// A new surface with no loss.
    #[must_use]
    pub const fn new(metal: Metal, finish: Finish) -> Self {
        Self {
            metal,
            finish,
            galvanic: false,
            chipped: false,
            zinc: Layer::new(ZINC_EXPONENT),
            base: Layer::new(STEEL_EXPONENT),
        }
    }

    /// Chips the paint through to the metal, as a stone, a dent or a scratch does.
    pub fn chip(&mut self) {
        self.chipped = true;
    }

    /// The base metal's wall lost so far.
    #[must_use]
    pub const fn loss(&self) -> Meters {
        self.base.loss()
    }

    /// The zinc still standing, zero when not galvanised.
    #[must_use]
    pub fn zinc_left(&self) -> Meters {
        match self.finish {
            Finish::Galvanised(coat) => Meters::new((coat.value() - self.zinc.loss().value()).max(0.0)),
            Finish::Bare | Finish::Painted => Meters::new(0.0),
        }
    }

    /// The base metal's first-year loss in this air with nothing over it, in metres.
    fn bare_rate(&self, class: Class) -> f64 {
        let metal = match self.metal {
            Metal::CarbonSteel => 1.0,
            Metal::Aluminium(alloy) => class.aluminium_share(alloy),
        };
        let couple = if self.galvanic && class.salt_wet() { GALVANIC } else { 1.0 };
        class.steel_rate().value() * metal * couple
    }

    /// Advances `years` in one atmosphere.
    fn grow(&mut self, mut years: f64, class: Class) {
        let bare = self.bare_rate(class);
        match self.finish {
            Finish::Painted if !self.chipped => self.base.grow(years, bare * UNDER_PAINT),
            Finish::Galvanised(coat) => {
                let zinc = class.zinc_rate().value();
                let spent = self.zinc.years_to(coat.value(), zinc).min(years);
                self.zinc.grow(spent, zinc);
                years -= spent;
                if years > 0.0 {
                    self.base.grow(years, bare);
                }
            }
            Finish::Bare | Finish::Painted => self.base.grow(years, bare),
        }
    }

    /// One live tick of `step` in this air.
    pub fn tick(&mut self, step: Seconds, class: Class) {
        self.grow(step.value() / YEAR, class);
    }

    /// Skips `elapsed` through these segments in order, each in its own air; time past their end is dry and idle.
    /// Exact for any length: each segment grows by equivalent age, as the live ticks do.
    pub fn advance_calendar(&mut self, elapsed: Seconds, segments: &[Segment]) {
        let mut left = elapsed.value();
        for segment in segments {
            let span = segment.duration.value().min(left);
            if span <= 0.0 {
                break;
            }
            self.grow(span / YEAR, segment.class);
            left -= span;
        }
    }
}

#[cfg(test)]
mod tests;
