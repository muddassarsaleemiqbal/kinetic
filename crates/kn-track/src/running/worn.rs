//! A chain's wear in its pins and bushes, and what worn and dry running gear costs to turn (`tracks.md` §3.1, §3.3).
//!
//! Each joint folds by `p / r` as it seats on a wheel of radius `r` and straightens by as much as it leaves, its bush
//! turning on its pin under the chain's tension `T`. Archard's law wears both by `k (T / d l) s` where they have slid `s`
//! on each other, `d` the pin and `l` the bush, and the link grows longer by what the two have lost. A chain is worn
//! out some 3 % longer than new (the makers' undercarriage limits, `tracks.md` §3.1).
//!
//! The same law cuts the sprocket's teeth and a stuck roller's tread. A bush turns against a tooth's flank by a pitch's turn of the wheel as it seats under the
//! chain's pull, and on a chain worn longer it scrubs up the flank besides, since each link comes in where the last one's stretch leaves it: the flank hollows
//! ([`Flank::cuts`]) until the tooth leans over it, a hook. The bush has then to be drawn out past the hook's lip against the tension of the run it leaves to,
//! and drops off it with a knock: the work is lost ([`hooked`]). A roller that no longer turns is dragged by its load on one place, which wears away as a flat
//! whose chord `2 a` cuts the segment `2 a³ / 3 r` off its round ([`Flat`]).

use kn_units::{Meters, Newtons};

use super::resistance::{pin_articulation, roller_bearing};

/// How much longer than new a chain is when it is worn out.
pub const WORN_OUT: f64 = 0.03;

/// The friction in a bearing whose seal has gone and whose oil has run out: steel on steel (`tracks.md` §3.3).
const SEIZED: f64 = 0.35;

/// How a chain's joints are kept from grit.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Seal {
    /// Sealed with oil inside.
    Oiled,
    /// Sealed with grease: an excavator's chain.
    #[default]
    Greased,
    /// Dry, its seals gone, grit in every joint.
    Dry,
}

impl Seal {
    /// The joint's friction (`tracks.md` §3.3).
    #[must_use]
    pub const fn friction(self) -> f64 {
        match self {
            Self::Oiled => 0.04,
            Self::Greased => 0.09,
            Self::Dry => 0.18,
        }
    }

    /// Its Archard coefficient over the steel's hardness `k`, m²/N: the greased one's such that an excavator's chain is
    /// worn out in some 4,000 hours, a seventh of them travelling at 3 km/h under 50 kN, and the others a tenth and three
    /// times of it. Choices of this design.
    #[must_use]
    pub const fn wear(self) -> f64 {
        match self {
            Self::Oiled => 4e-15,
            Self::Greased => 4e-14,
            Self::Dry => 1.2e-13,
        }
    }
}

/// A chain's joints and the wheels that fold them.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Joint {
    /// The link's pitch when new.
    pub pitch: Meters,
    /// The pin's diameter.
    pub pin: Meters,
    /// The bush's length on it.
    pub bush: Meters,
}

impl Joint {
    /// How much a chain `chain` long grows for its length as `travel` of it runs at `tension` over wheels of radii `wheels`.
    #[must_use]
    pub fn stretch(
        &self,
        (chain, wheels): (Meters, [Meters; 2]),
        (tension, travel): (Newtons, Meters),
        seal: Seal,
    ) -> f64 {
        let (p, d, l) = (self.pitch.value(), self.pin.value(), self.bush.value());
        if !(p > 0.0 && d > 0.0 && l > 0.0 && chain.value() > 0.0) {
            return 0.0;
        }
        let folded: f64 = wheels.iter().filter(|r| r.value() > 0.0).map(|r| 2.0 * p / r.value()).sum();
        let slid = 0.5 * d * folded * travel.value().abs() / chain.value();
        2.0 * seal.wear() * tension.value().abs() / (d * l) * slid / p
    }

    /// The drag its joints' friction adds over a greased chain's, which Bekker's empirical law already holds, at the mean
    /// tension `tension` over wheels of radii `wheels`.
    #[must_use]
    pub fn drag(&self, wheels: [Meters; 2], tension: Newtons, seal: Seal) -> Newtons {
        let over = (seal.friction() - Seal::Greased.friction()).max(0.0);
        let teeth = |r: Meters| {
            let round = core::f64::consts::TAU * r.value() / self.pitch.value();
            (3_u32..=64).find(|&n| f64::from(n) >= round).unwrap_or(64)
        };
        wheels
            .iter()
            .fold(Newtons::new(0.0), |sum, &r| sum + pin_articulation(tension, self.pin, self.pitch, teeth(r), over))
    }
}

/// The drag of a bottom roller of diameter `roller` on a shaft `shaft` whose bearing has run dry, under `load`.
#[must_use]
pub fn seized_roller(load: Newtons, shaft: Meters, roller: Meters) -> Newtons {
    roller_bearing(load, shaft, roller, SEIZED)
}

/// A sprocket tooth's flank as its chain's bushes wear it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Flank {
    /// The chain's pitch when new, and its bushes' diameter.
    pub pitch: Meters,
    /// See above.
    pub bush: Meters,
    /// The pitches round the wheel.
    pub round: f64,
    /// The flank's width.
    pub width: Meters,
}

/// The part of a bush's girth that bears on a flank: a twelfth, 30° (a choice of this design).
const BEARS: f64 = 1.0 / 12.0;

impl Flank {
    /// How much deeper `travel` of chain at `tension`, worn `stretch` longer than new, hollows each tooth it meets, m.
    #[must_use]
    pub fn cuts(&self, (tension, travel): (Newtons, Meters), stretch: f64, seal: Seal) -> Meters {
        let (p, d, w) = (self.pitch.value(), self.bush.value(), self.width.value());
        if !(p > 0.0 && d > 0.0 && w > 0.0 && self.round >= 3.0) {
            return Meters::ZERO;
        }
        let turn = core::f64::consts::TAU / self.round;
        // A bush turns by a pitch's turn, and slips on the flank by what the half round it that is wrapped has stretched.
        let slid = 0.5 * d * turn + 0.5 * self.round * p * stretch.max(0.0);
        let meets = travel.value().abs() / (self.round * p);
        let on = w * core::f64::consts::PI * d * BEARS;
        Meters::new(seal.wear() * tension.value().abs() * slid * meets / on)
    }
}

/// The drag of drawing each bush of a chain of `pitch` out past a tooth hooked `deep`, against the `tension` of the run it leaves to.
#[must_use]
pub fn hooked(tension: Newtons, deep: Meters, pitch: Meters) -> Newtons {
    if pitch.value() > 0.0 { tension * (deep.value().max(0.0) / pitch.value()) } else { Newtons::new(0.0) }
}

/// A flat worn on a roller that has stopped turning.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Flat {
    /// What has worn away, m³.
    lost: f64,
}

impl Flat {
    /// The roller is dragged `travel` under `load`, dry steel in grit.
    pub fn drag(&mut self, load: Newtons, travel: Meters) {
        self.lost += Seal::Dry.wear() * load.value().abs() * travel.value().abs();
    }

    /// How long the flat is on a roller of `radius` whose treads are `width` wide in all, and how deep.
    #[must_use]
    pub fn size(&self, radius: Meters, width: Meters) -> [Meters; 2] {
        let (r, w) = (radius.value(), width.value());
        if !(r > 0.0 && w > 0.0) {
            return [Meters::ZERO; 2];
        }
        let half = libm::cbrt(1.5 * r * self.lost / w).min(r);
        [Meters::new(2.0 * half), Meters::new(0.5 * half * half / r)]
    }
}
