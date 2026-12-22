//! The wood poles an overhead line hangs from (`weather-precip.md` §2.4), and how they come down under ice and wind.
//!
//! - **Across the line** the wind pushes the iced wires of half a span each side, and the pole itself, over: a moment at the
//!   ground line against the wood's bending strength, `f π d³ / 32` (USDA RUS Bulletin 1724E-150 §5, whose southern yellow pine
//!   and Douglas fir bear 8,000 psi).
//!   Its wires still hold a pole that breaks this way, hanging lower over the gap, and its neighbours take the wind on it: up to as
//!   much wire as hangs clear of the ground from their height.
//! - **Along the line** the wires on its two sides pull against each other and it bears next to nothing, even with a neighbour
//!   gone, for wires are stiff and a pole that leans a few centimetres evens them out. Only where a span has parted do the wires
//!   on its other side pull it alone. The pole bends towards them, which slackens them, to where its own stiffness, that of a
//!   tapered cantilever `3π E d³ d_t / (64 h³)`, holds what is left of the pull; the sudden change throws it half as far again
//!   (an estimate). A bare line goes slack at once and its poles stand. One heavy with ice pulls on, the pole falls and lets the
//!   next span go slack, and pole after pole goes down until a stayed one: the cascade that takes whole lines down in ice storms.
//! - **Rot** at the ground line leaves less wood: each pole's own depth, most of them sound and a few bad (an estimate).

use kn_math::det;
use kn_units::{Kelvin, Meters, MetersPerSecond, Pascals};
use kn_weather_synoptic::Sample;

use crate::overhead::Overhead;

/// The wires on a line's poles.
const WIRES: f64 = 3.0;
/// Air's density just above freezing, kg/m³, and a round pole's drag coefficient.
const AIR: f64 = 1.29;
const DRAG: f64 = 1.0;
/// How far over where it comes to rest a pole is thrown.
const THROWN: f64 = 1.5;
/// The deepest rot, as a share of the pole's width, and the golden ratio's fraction, which spreads the depths evenly.
const ROTTEN: f64 = 0.2;
const GOLDEN: f64 = 0.618_033_988_749_895;

/// `x³`.
fn cubed(x: f64) -> f64 {
    x * x * x
}

/// A wood pole.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pole {
    /// How high over the ground it holds the wires.
    pub height: Meters,
    /// How wide it is at the ground and at the wires.
    pub widths: [Meters; 2],
    /// The wood's bending strength and its modulus of elasticity.
    pub strength: Pascals,
    /// The modulus.
    pub modulus: Pascals,
    /// How deep it has rotted all round at the ground line.
    pub rot: Meters,
    /// Whether stays hold it along the line, as at a line's ends and every so many poles between.
    pub stayed: bool,
    /// How it broke, if it has.
    pub down: Option<Fall>,
}

/// The way a pole went.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Fall {
    /// Blown over across the line: its wires hang on over it.
    Across,
    /// Pulled over along the line: the wires on both its sides lie on the ground.
    Along,
}

impl Pole {
    /// The `number`th of a line's 11 kV poles, its rot its own: 10 m long and 1.5 m in the ground, 230 mm wide there and 160 mm
    /// at the wires, of southern yellow pine, 55.2 MPa and 12.4 GPa (8,000 and 1.8 million psi).
    #[must_use]
    pub fn eleven_kilovolt(number: u32, stayed: bool) -> Self {
        let share = f64::from(number) * GOLDEN;
        let share = share - share.floor();
        let widths = [Meters::new(0.23), Meters::new(0.16)];
        Self {
            height: Meters::new(8.5),
            widths,
            strength: Pascals::new(55.2e6),
            modulus: Pascals::new(12.4e9),
            rot: Meters::new(ROTTEN * 0.23 * share * share * share * share * share * share),
            stayed,
            down: None,
        }
    }

    /// The moment at its ground line that breaks it, N·m.
    #[must_use]
    pub fn holds(&self) -> f64 {
        let sound = (self.widths[0].value() - 2.0 * self.rot.value()).max(0.0);
        self.strength.value() * core::f64::consts::PI * cubed(sound) / 32.0
    }

    /// The force at the wires that bends it a metre over there, N/m.
    fn stiffness(&self) -> f64 {
        let [ground, top] = self.widths.map(Meters::value);
        3.0 * core::f64::consts::PI * self.modulus.value() * cubed(ground) * top / (64.0 * cubed(self.height.value()))
    }

    /// The moment the wind bends it by, with `faces` m² of each of its wires in it.
    fn across(&self, faces: f64, wind: MetersPerSecond) -> f64 {
        let push = 0.5 * AIR * wind.value() * wind.value();
        let (h, [ground, top]) = (self.height.value(), self.widths.map(Meters::value));
        push * (WIRES * faces * h + DRAG * h * h * (ground + 2.0 * top) / 6.0)
    }

    /// The moment the wires of `span` alone bend it by along the line at `temperature` in `wind`, thrown by the change.
    fn along(&self, span: &Overhead, temperature: Kelvin, wind: MetersPerSecond) -> f64 {
        let pull = |lean: f64| WIRES * span.pull(temperature, wind, Meters::new(lean)).value();
        let stiff = self.stiffness();
        // The pull falls as it leans and its own hold grows: halve in on where they meet.
        let (mut low, mut high) = (0.0, pull(0.0) / stiff.max(1e-9));
        for _ in 0..40 {
            let lean = 0.5 * (low + high);
            if pull(lean) > stiff * lean {
                low = lean;
            } else {
                high = lean;
            }
        }
        THROWN * stiff * low * self.height.value()
    }
}

/// A row of poles, one more than the spans it holds.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Row {
    /// The poles.
    pub poles: Vec<Pole>,
}

impl Row {
    /// The poles of a line of `spans`, the `first`th of them numbered so, its ends stayed and every `every`th pole between.
    #[must_use]
    pub fn new(first: u32, spans: u32, every: u32) -> Self {
        let pole = |n: u32| {
            let stayed = n == 0 || n == spans || every > 0 && n.is_multiple_of(every);
            Pole::eleven_kilovolt(first.wrapping_add(n), stayed)
        };
        Self { poles: (0..=spans).map(pole).collect() }
    }

    /// The poles stand through the weather `sample` with `spans` on them, which have been iced and may have parted. A pole pulled
    /// over along the line takes the spans on both its sides down. How many broke.
    pub fn stand(&mut self, spans: &mut [Overhead], sample: &Sample) -> usize {
        let mut broke = 0;
        // Each pole that falls loads the next: go round until none does.
        while let Some((n, how)) = (0..self.poles.len()).find_map(|n| Some((n, self.falls(n, spans, sample)?))) {
            broke += 1;
            if let Some(pole) = self.poles.get_mut(n) {
                pole.down = Some(how);
            }
            if how == Fall::Along {
                for side in [n.checked_sub(1), Some(n)].into_iter().flatten() {
                    if let Some(span) = spans.get_mut(side) {
                        span.down = true;
                    }
                }
            }
        }
        broke
    }

    /// Whether pole `n`, if it stands, breaks now, and how.
    fn falls(&self, n: usize, spans: &[Overhead], sample: &Sample) -> Option<Fall> {
        let pole = self.poles.get(n).filter(|p| p.down.is_none())?;
        let (wind, air) = (sample.wind.speed(), sample.temperature);
        let sides = [self.hangs(n, spans, false), self.hangs(n, spans, true)];
        let faces = |(length, span): (f64, &Overhead)| {
            // No more of a long gap's wire hangs from it than clears the ground: `h = w x² / (2 H)`.
            let clear =
                det::sqrt(2.0 * span.tension(air, wind).value() * pole.height.value() / span.load(wind).max(1e-9));
            (0.5 * length).min(clear) * span.width().value()
        };
        let across = pole.across(sides.iter().flatten().copied().map(faces).sum(), wind);
        let along = match sides {
            [Some((_, span)), None] | [None, Some((_, span))] if !pole.stayed => pole.along(span, air, wind),
            _ => 0.0,
        };
        let how = if along > across { Fall::Along } else { Fall::Across };
        (det::hypot(across, along) > pole.holds()).then_some(how)
    }

    /// The wires on pole `n`'s side ahead or behind: how far they go to the next pole that stands, and the span they are of; none
    /// where they have parted or the line ends.
    fn hangs<'a>(&self, n: usize, spans: &'a [Overhead], ahead: bool) -> Option<(f64, &'a Overhead)> {
        let (mut at, mut length, mut first) = (n, 0.0, None);
        loop {
            let span = spans.get(if ahead { at } else { at.checked_sub(1)? }).filter(|s| !s.down)?;
            length += span.length.value();
            let first = *first.get_or_insert(span);
            at = if ahead { at.checked_add(1)? } else { at.checked_sub(1)? };
            if self.poles.get(at)?.down.is_none() {
                return Some((length, first));
            }
        }
    }

    /// Sets up new poles where some have fallen.
    pub fn mend(&mut self) {
        for pole in self.poles.iter_mut().filter(|p| p.down.is_some()) {
            (pole.down, pole.rot) = (None, Meters::ZERO);
        }
    }

    /// How many lie on the ground.
    #[must_use]
    pub fn fallen(&self) -> usize {
        self.poles.iter().filter(|p| p.down.is_some()).count()
    }
}

#[cfg(test)]
mod tests;
