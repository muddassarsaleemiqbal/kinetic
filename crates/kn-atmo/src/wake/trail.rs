//! An aircraft's trailing wake (§5.2): the vortex pair it sheds as straight [`VortexSegment`]s every quarter second, each drifting with the wind, sinking
//! and dying.
//!
//! - **Down, then out.** The two sink on each other's swirl. Over ground at `z` under them it and their images in it turn the sink into a spread, each
//!   vortex `y` from the middle at `ẏ = Γ y² / (4π z (y² + z²))`, `ż = −Γ z² / (4π y (y² + z²))` (H. Lamb, *Hydrodynamics*, 6th ed. 1932,
//!   §155): they run along `1/y² + 1/z² = const` and never come under half their first spacing. Their bounce off the vortices they
//!   tear from the ground is left out.
//! - **How long they last.** In the time `T = t V₀ / b₀` a pair takes to sink its own spacing, air that dissipates `ε` m²/s³, `ε* = (ε b₀)^⅓ / V₀`, wears
//!   them by `e^(−0.08 ε* T)`, and rocks them until they link into rings about `T_L` and go: `½ (1 − tanh(½ (T − T_L − 1.3)))` (G. F. Switzer and F. H. Proctor,
//!   "Wake vortex prediction models for decay and transport within stratified environments", AIAA 2002-0945, its transport model without stratification; `T_L`
//!   T. Sarpkaya's, "New model for vortex decay in the atmosphere", *Journal of Aircraft* 37(1), 2000).

use kn_math::{DVec3, det};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Newtons, Seconds};

use super::vortex::{VortexSegment, core_radius, effective_span, initial_circulation};

/// How often a pair of segments is shed, s.
pub const SHED: f64 = 0.25;
/// How long one is kept at most, s, and the share of its first circulation it is dropped under.
const LIFE: f64 = 60.0;
const SPENT: f64 = 0.05;
/// The lowest a vortex's middle lies over the ground in its own law, m.
const LOWEST: f64 = 0.1;

/// What a wake is shed from.
#[derive(Clone, Copy, Debug)]
pub struct Shedding {
    /// The lift the wing carries.
    pub lift: Newtons,
    /// The wing's span.
    pub span: Meters,
    /// The air's density.
    pub density: KilogramsPerCubicMeter,
    /// The airspeed.
    pub speed: MetersPerSecond,
    /// What the turbulence there dissipates, m²/s³ ([`Scales::dissipation`](crate::turbulence::scales::Scales::dissipation)).
    pub rough: f64,
}

/// The land and the wind a wake lies in.
pub struct Over<'a> {
    /// The ground's height under a place, m.
    pub ground: &'a dyn Fn(DVec3) -> f64,
    /// The wind at a place, m/s.
    pub wind: &'a dyn Fn(DVec3) -> DVec3,
}

/// A quarter second of the pair: the port and the starboard vortex where it ended and where it began.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Pair {
    ends: [[DVec3; 2]; 2],
    drift: [[DVec3; 2]; 2],
    /// Its circulation when shed, m²/s, its core and its spacing.
    circulation: f64,
    core: Meters,
    spacing: f64,
    born: f64,
    rough: f64,
}

/// One aircraft's wake.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Trail {
    pairs: Vec<Pair>,
    /// Where the vortices left the wing at the last shedding, port and starboard.
    tips: Option<[DVec3; 2]>,
    /// When that was, s.
    at: f64,
}

/// `T_L`, when a pair links, in the time it takes to sink its own spacing, in turbulence `rough`, `ε*`.
#[must_use]
pub fn links(rough: f64) -> f64 {
    if rough > 0.2535 {
        return 0.8039 * det::pow(rough, -0.75);
    }
    if rough < 0.0121 {
        return (9.18 - 180.0 * rough).min(9.0);
    }
    // T^¼ e^(−0.7 T) = ε* falls from 2.25 to 7.
    let (mut low, mut high) = (2.0, 7.2);
    for _ in 0..40 {
        let middle = 0.5 * (low + high);
        if det::pow(middle, 0.25) * det::exp(-0.7 * middle) > rough {
            low = middle;
        } else {
            high = middle;
        }
    }
    0.5 * (low + high)
}

impl Pair {
    /// The share of its circulation left `age` s after it was shed.
    fn left(&self, age: f64) -> f64 {
        let sinks = self.circulation / (2.0 * core::f64::consts::PI * self.spacing);
        if sinks <= 0.0 {
            return 0.0;
        }
        let rough = det::pow(self.rough.max(0.0) * self.spacing, 1.0 / 3.0) / sinks;
        let t = age.max(0.0) * sinks / self.spacing;
        // ½ (1 − tanh x) = 1 / (1 + e^(2x)), over what it is at the start, all of it there.
        let goes = links(rough) + 1.3;
        det::exp(-0.08 * rough * t) * (1.0 + det::exp(-goes)) / (1.0 + det::exp(t - goes))
    }

    /// Reads the drift of its four ends at `now`.
    fn blow(&mut self, now: f64, over: &Over<'_>) {
        let pulls = self.circulation * self.left(now - self.born) / (4.0 * core::f64::consts::PI);
        let [port, starboard] = self.ends;
        for (n, (p, s)) in port.into_iter().zip(starboard).enumerate() {
            let across = DVec3::new(s.x - p.x, 0.0, s.z - p.z);
            let y = 0.5 * across.length();
            let out = across.normalize_or_zero();
            for (side, (drift, at)) in self.drift.iter_mut().zip([p, s]).enumerate() {
                let z = (at.y - (over.ground)(at)).max(LOWEST);
                let r2 = y * y + z * z;
                let (spreads, sinks) =
                    if y > 0.0 { (pulls * y * y / (z * r2), pulls * z * z / (y * r2)) } else { (0.0, 0.0) };
                let outward = if side == 0 { -out } else { out };
                if let Some(drift) = drift.get_mut(n) {
                    *drift = (over.wind)(at) + outward * spreads - DVec3::Y * sinks;
                }
            }
        }
    }
}

impl Trail {
    /// How many pairs of segments it holds.
    #[must_use]
    pub fn len(&self) -> usize {
        self.pairs.len()
    }

    /// Whether it holds none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.pairs.is_empty()
    }

    /// Carries what lies there on to `now` and drops what is spent.
    fn drift(&mut self, now: f64, over: &Over<'_>) {
        let dt = now - self.at;
        self.at = now;
        for pair in &mut self.pairs {
            for (ends, drift) in pair.ends.iter_mut().flatten().zip(pair.drift.into_iter().flatten()) {
                *ends += drift * dt;
            }
            pair.blow(now, over);
        }
        self.pairs.retain(|p| now - p.born <= LIFE && p.left(now - p.born) > SPENT);
    }

    /// Lets the wake lie for a quarter second or less up to `now`, and sheds the pair from the last tips to `tips` (port, starboard).
    pub fn shed(&mut self, now: Seconds, tips: [DVec3; 2], from: &Shedding, over: &Over<'_>) {
        let now = now.value();
        self.drift(now, over);
        if let Some(last) = self.tips {
            let [was, is] = [last, tips];
            let mut pair = Pair {
                ends: [[was[0], is[0]], [was[1], is[1]]],
                drift: [[DVec3::ZERO; 2]; 2],
                circulation: initial_circulation(from.lift, from.density, from.speed, from.span),
                core: core_radius(from.span),
                spacing: effective_span(from.span).value(),
                born: now,
                rough: from.rough,
            };
            pair.blow(now, over);
            self.pairs.push(pair);
        }
        self.tips = Some(tips);
    }

    /// Lays the wake that an aircraft flying straight at `ground_velocity` would have left in the `history` s before `now`, ending at its tips `tips`.
    pub fn seed(
        &mut self,
        (now, history): (Seconds, Seconds),
        (tips, ground_velocity): ([DVec3; 2], DVec3),
        from: &Shedding,
        over: &Over<'_>,
    ) {
        let mut age = history.value() - history.value().rem_euclid(SHED);
        self.at = now.value() - age;
        while age > 0.0 {
            let back = ground_velocity * age;
            self.shed(Seconds::new(now.value() - age), tips.map(|t| t - back), from, over);
            age -= SHED;
        }
        self.shed(now, tips, from, over);
    }

    /// The segments that lie within `radius` of `centre` at `now`, as strong as they are then.
    pub fn near(&self, centre: DVec3, radius: Meters, now: Seconds, into: &mut Vec<VortexSegment>) {
        let since = now.value() - self.at;
        for pair in &self.pairs {
            let at = |side: usize| {
                let (ends, drift) = (pair.ends.get(side)?, pair.drift.get(side)?);
                Some([ends[0] + drift[0] * since, ends[1] + drift[1] * since])
            };
            let (Some(port), Some(starboard)) = (at(0), at(1)) else { continue };
            // Lift up: the port vortex turns forward along the flight (from old to new), the starboard one aft.
            for [from, to] in [port, [starboard[1], starboard[0]]] {
                let reach = radius.value() + (to - from).length();
                if (from - centre).length_squared() <= reach * reach {
                    into.push(VortexSegment {
                        from,
                        to,
                        circulation: pair.circulation * pair.left(now.value() - pair.born),
                        core: pair.core,
                        born: now,
                        decay: Seconds::new(f64::INFINITY),
                    });
                }
            }
        }
    }
}

/// The tip vortices' places for a wing of `span` centred at `centre` with its starboard along `starboard` (unit).
#[must_use]
pub fn tips(centre: DVec3, starboard: DVec3, span: Meters) -> [DVec3; 2] {
    let half = starboard * (effective_span(span).value() / 2.0);
    [centre - half, centre + half]
}

#[cfg(test)]
mod tests;
