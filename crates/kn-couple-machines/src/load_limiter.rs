//! A mobile crane's load chart and its rated capacity limiter (`docs/catalogue/lifting.md` §1: "the load chart comes from the simulated structure, not from a table").
//!
//! - **What tips it.** On its outriggers a crane turns over an edge of the rectangle its pads make. About each edge the weights inside it hold it down, and the load hung
//!   outside it turns it over; the load that just does so is the first moment over the second arm. A chart gives 85 % of the least of these (ASME B30.5, *Mobile and
//!   Locomotive Cranes*, with SAE J765's test; on its tyres 75 %).
//! - **What breaks it.** The boom's root carries the load's moment and the boom's own; and the hook has its own rating.
//! - **What the limiter feels** is no load cell: it takes the moment that the luffing rams hold, less the boom's own at its angle and length, over the head's reach less what the hoist rope holds. So it feels what swings and
//!   jerks too, smoothed over [`FEELS`]. At 90 % it warns; past 100 % it stops whatever makes things worse (hoisting, luffing down, telescoping out) and leaves the way back
//!   free (EN 13000 and ISO 10245 ask both). A key puts it out of action, which is how such cranes are turned over.
//! - **The wind** a chart allows is for a load of 1.2 m² a tonne. A load with more sail has less: `v = v₀ √(1.2 m / (c A))`, `m` in tonnes (the makers' rule to EN 13000).

use kn_math::{DVec3, det};
use kn_units::{Kilograms, Meters, MetersPerSecond, NewtonMeters, Newtons, Seconds};

const G: f64 = 9.806_65;
/// How long its reading follows what the rams hold, s (estimate).
const FEELS: f64 = 0.4;
/// Where it warns, as a share of the rated load.
const WARNS: f64 = 0.9;
/// The sail a tonne that a chart takes for granted, m².
const SAIL: f64 = 1.2;

/// What a crane stands on and what it is rated by.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rating {
    /// Its pads' reach from the slewing centre ahead, behind, and to either side.
    pub pads: [Meters; 3],
    /// The share of the load that tips it that it may lift: 0.85 on outriggers, 0.75 on tyres.
    pub share: f64,
    /// The moment its boom's root may carry.
    pub root: NewtonMeters,
    /// What its hook may carry.
    pub hook: Kilograms,
    /// The gust its chart allows.
    pub wind: MetersPerSecond,
}

/// Where a crane's weights are, seen from above, the carrier ahead along x, its side z, heights left at nothing.
#[derive(Clone, Copy, Debug)]
pub struct Stance<'a> {
    /// Its parts without the load: each its mass and its centre from the slewing centre.
    pub parts: &'a [(Kilograms, DVec3)],
    /// The boom's head.
    pub head: DVec3,
    /// The boom's foot pin.
    pub foot: DVec3,
    /// The boom's own moment about its foot.
    pub boom: NewtonMeters,
    /// How far the hoist rope passes over the foot pin on its way back to the winch, over its falls: its pull holds the boom up by that much.
    pub line: Meters,
}

/// What rules a crane's rated load.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ruled {
    /// The hook.
    Hook,
    /// The boom.
    Boom,
    /// Its standing.
    Tipping,
}

impl Rating {
    /// The load that would tip it over, standing as `s`; none where the load hangs inside its pads.
    #[must_use]
    pub fn tips(&self, s: &Stance) -> Option<Kilograms> {
        let [ahead, behind, side] = self.pads.map(Meters::value);
        let edges = [(DVec3::X, ahead), (-DVec3::X, behind), (DVec3::Z, side), (-DVec3::Z, side)];
        edges
            .into_iter()
            .filter_map(|(out, reach)| {
                let arm = s.head.dot(out) - reach;
                let holds: f64 = s.parts.iter().map(|(m, at)| m.value() * (reach - at.dot(out))).sum();
                (arm > 1e-6).then(|| holds.max(0.0) / arm)
            })
            .reduce(f64::min)
            .map(Kilograms::new)
    }

    /// The load it may lift, standing as `s`, and what rules it.
    #[must_use]
    pub fn rated(&self, s: &Stance) -> (Kilograms, Ruled) {
        let arm = (s.head - s.foot).length().max(1e-6);
        let boom = ((self.root.value() - s.boom.value()) / (G * arm)).max(0.0);
        let mut least = (self.hook.value(), Ruled::Hook);
        if boom < least.0 {
            least = (boom, Ruled::Boom);
        }
        if let Some(t) = self.tips(s).map(|t| self.share * t.value()).filter(|t| *t < least.0) {
            least = (t, Ruled::Tipping);
        }
        (Kilograms::new(least.0), least.1)
    }

    /// The wind in which it may lift `load` with `sail`, its area times its drag coefficient, m².
    #[must_use]
    pub fn allows(&self, load: Kilograms, sail: f64) -> MetersPerSecond {
        let share = SAIL * load.value() * 1e-3 / sail.max(1e-9);
        MetersPerSecond::new(self.wind.value() * det::sqrt(det::clamp(share, 0.0, 1.0)))
    }
}

/// What the levers ask, each -1 to 1: hoist up, boom up, boom out.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Asks {
    /// The hoist, up.
    pub hoist: f64,
    /// The boom, up.
    pub luff: f64,
    /// The boom, out.
    pub telescope: f64,
}

/// The limiter.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Limiter {
    /// Whether its key is turned: it still shows, and stops nothing.
    pub overridden: bool,
    felt: f64,
    used: f64,
}

impl Limiter {
    /// Feels `rams`, the moment that holds the boom up about its foot, for `dt`, the crane standing as `s`.
    pub fn feel(&mut self, rating: &Rating, s: &Stance, rams: NewtonMeters, dt: Seconds) {
        let arm = ((s.head - s.foot).length() - s.line.value()).max(1e-6);
        let now = ((rams.value() - s.boom.value()) / (G * arm)).max(0.0);
        self.felt += (now - self.felt) * (1.0 - det::exp(-dt.value() / FEELS));
        self.used = self.felt / rating.rated(s).0.value().max(1.0);
    }

    /// What it lets through of what the levers ask.
    #[must_use]
    pub fn lets(&self, asks: Asks) -> Asks {
        if self.used < 1.0 || self.overridden {
            return asks;
        }
        Asks { hoist: asks.hoist.min(0.0), luff: asks.luff.max(0.0), telescope: asks.telescope.min(0.0) }
    }

    /// The load it feels.
    #[must_use]
    pub const fn felt(&self) -> Kilograms {
        Kilograms::new(self.felt)
    }

    /// The share of the rated load it feels.
    #[must_use]
    pub const fn used(&self) -> f64 {
        self.used
    }

    /// Whether it warns.
    #[must_use]
    pub fn warns(&self) -> bool {
        self.used >= WARNS
    }

    /// Whether it stops the crane.
    #[must_use]
    pub fn stops(&self) -> bool {
        self.used >= 1.0 && !self.overridden
    }

    /// The weight it feels.
    #[must_use]
    pub fn weight(&self) -> Newtons {
        Newtons::new(self.felt * G)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rating() -> Rating {
        Rating {
            pads: [4.0, 3.5, 3.0].map(Meters::new),
            share: 0.85,
            root: NewtonMeters::new(2.0e6),
            hook: Kilograms::new(25_000.0),
            wind: MetersPerSecond::new(9.8),
        }
    }

    /// 40 t on the slewing centre and 6 t of boom reaching half way. By hand, over the side at 13 m: about the side's edge `40 × 3 − 6 × (6.5 − 3)` = 99 t·m holds it, and the load has
    /// 10 m of arm: 9.9 t tips it and it may lift 8.415. Ahead the edge is at 4 m: `160 − 15` = 145 t·m over 9 m is 16.11 t, and 13.69 rated. At 2.5 m it hangs inside the
    /// pads and the hook rules. With the boom's 0.38 MN·m on it the root's 2 MN·m leave 12.7 t at 13 m.
    #[test]
    fn its_chart_is_its_weights_and_its_steel() {
        let r = rating();
        let at = |head: DVec3| {
            let parts = [(Kilograms::new(40_000.0), DVec3::ZERO), (Kilograms::new(6_000.0), 0.5 * head)];
            let s = Stance {
                parts: &parts,
                head,
                foot: DVec3::ZERO,
                boom: NewtonMeters::new(6_000.0 * G * 0.5 * head.length()),
                line: Meters::new(0.0),
            };
            (r.tips(&s).map(Kilograms::value), r.rated(&s))
        };
        let (tips, (rated, by)) = at(DVec3::new(0.0, 0.0, 13.0));
        assert!(
            (tips.unwrap() - 9_900.0).abs() < 1e-6 && (rated.value() - 8_415.0).abs() < 1e-6 && by == Ruled::Tipping
        );
        let (tips, (rated, by)) = at(DVec3::new(13.0, 0.0, 0.0));
        let root = (2.0e6 - 6_000.0 * G * 6.5) / (G * 13.0);
        assert!(
            (tips.unwrap() - 145_000.0 / 9.0).abs() < 1e-6 && (rated.value() - root).abs() < 1e-6 && by == Ruled::Boom,
            "{rated:?}"
        );
        let (tips, (rated, by)) = at(DVec3::new(0.0, 0.0, 2.5));
        assert!(tips.is_none() && by == Ruled::Hook && (rated.value() - 25_000.0).abs() < 1e-9);
        // 8 t with 56 m² of sail: 9.8 √(9.6 / 56) = 4.06 m/s; a compact 8 t keeps the chart's wind.
        assert!((r.allows(Kilograms::new(8_000.0), 56.0).value() - 4.0576).abs() < 1e-3);
        assert!((r.allows(Kilograms::new(8_000.0), 4.0).value() - 9.8).abs() < 1e-12);
    }

    /// Past its rated load it lets nothing worse through and everything better, unless its key is turned.
    #[test]
    fn it_stops_what_makes_it_worse() {
        let r = rating();
        let parts = [(Kilograms::new(40_000.0), DVec3::ZERO)];
        let s = Stance {
            parts: &parts,
            head: DVec3::Z * 13.0,
            foot: DVec3::ZERO,
            boom: NewtonMeters::new(0.0),
            line: Meters::new(0.0),
        };
        let mut l = Limiter::default();
        for _ in 0..2_400 {
            l.feel(&r, &s, NewtonMeters::new(11_000.0 * G * 13.0), Seconds::new(1.0 / 240.0));
        }
        let worse = Asks { hoist: 1.0, luff: -1.0, telescope: 1.0 };
        let better = Asks { hoist: -1.0, luff: 1.0, telescope: -1.0 };
        assert!(
            (l.used() - 11.0 / 10.2).abs() < 1e-6
                && l.stops()
                && l.lets(worse) == Asks::default()
                && l.lets(better) == better
        );
        l.overridden = true;
        assert!(l.lets(worse) == worse && l.warns());
    }
}
