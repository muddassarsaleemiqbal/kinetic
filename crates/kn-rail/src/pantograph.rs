//! A pantograph (`docs/catalogue/rail.md`, `pantograph`; decisions §870): a spring-loaded head that air holds up against the wire of an [`Overhead`], and what
//! happens to its carbon strips when it bounces off.
//!
//! - **Two masses,** the head on its springs and the arms on theirs, under the static push that its air bellows give. EN 50318's reference one is `7.2 kg` on
//!   `4,200 N/m` over `15 kg` on `50 N/m`, pushed with 120 N.
//! - **The wire comes and goes,** soft in mid-span and stiff at a mast, so the push on it swings as the train goes, wider the faster. Where it falls to nothing the
//!   current goes over an arc.
//! - **Its strips wear** by rubbing, by the current through their contact and, a hundred times as fast, by arcs. Worn through, they let go the air that a groove in
//!   them holds, and the pantograph drops by itself.
//! - **It lives on air.** Without it, its own weight brings it down.

use kn_units::{Amps, Kilograms, Meters, MetersPerSecond, Newtons, Pascals, Seconds};

use crate::overhead::Overhead;

/// How stiff the strip and the wire are where they touch, N/m (EN 50318).
const TOUCH: f64 = 50e3;
/// An arc's volts, and the rate that strips wear at: m³ a joule of rubbing, m³ a joule of the contact's heat, m³ a joule of arc (estimates fitted to plain carbon's some
/// 100,000 km, with an arc's as Bucca and Collina found it dominate, *Wear* 2009).
const ARC: f64 = 40.0;
const WEARS: [f64; 3] = [2.6e-13, 1.8e-12, 2.6e-11];
/// Carbon's friction on copper, and the contact's ohms at a hundred newtons.
const RUBS: f64 = 0.15;
const OHMS: f64 = 1.5e-3;
/// The strips' width that carries the wire's wander, m, their length along the wire, m.
const STRIPS: (f64, f64) = (0.60, 0.07);

/// How one is made.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PantographSpec {
    /// The head's mass, its springs' stiffness, N/m, and damping, N·s/m.
    pub head: (Kilograms, f64, f64),
    /// The arms' mass at the head, their stiffness and damping.
    pub arms: (Kilograms, f64, f64),
    /// What pushes it up at rest, with its air at `air`.
    pub push: Newtons,
    /// Its bellows' pressure over the atmosphere.
    pub air: Pascals,
    /// What its own weight pulls it down with, with no air.
    pub weight: Newtons,
    /// What the wind of its way adds to its push, N for each (m/s)².
    pub lifts: f64,
    /// How high its strips stand new over what holds them.
    pub strip: Meters,
}

impl PantographSpec {
    /// EN 50318's reference one, with the air and the strips of its class (estimates).
    pub const REFERENCE: Self = Self {
        head: (Kilograms::new(7.2), 4_200.0, 10.0),
        arms: (Kilograms::new(15.0), 50.0, 90.0),
        push: Newtons::new(120.0),
        air: Pascals::new(3.8e5),
        weight: Newtons::new(150.0),
        lifts: 0.0,
        strip: Meters::new(0.022),
    };

    /// An express's on a 25 kV line: 70 N at rest and what its way adds to come to EN 50367's `0.00047 v² + 90` or so at speed.
    pub const EXPRESS: Self = Self { push: Newtons::new(75.0), lifts: 0.0061, ..Self::REFERENCE };
}

/// One at work.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pantograph {
    /// How it is made.
    pub spec: PantographSpec,
    /// The air in its bellows, over the atmosphere.
    pub air: Pascals,
    /// The head's and the arms' height over the wire hanging still, m, and speeds, m/s.
    head: (f64, f64),
    arms: (f64, f64),
    force: f64,
    /// How long it has been off the wire altogether, s, how often, and the arc's power now, W.
    gone: f64,
    times: u32,
    arc: f64,
    worn: f64,
}

impl Pantograph {
    /// One against the wire, just touching.
    #[must_use]
    pub const fn new(spec: PantographSpec) -> Self {
        Self {
            spec,
            air: spec.air,
            head: (0.0, 0.0),
            arms: (0.0, 0.0),
            force: 0.0,
            gone: 0.0,
            times: 0,
            arc: 0.0,
            worn: 0.0,
        }
    }

    /// Its push on the wire.
    #[must_use]
    pub const fn force(&self) -> Newtons {
        Newtons::new(self.force)
    }

    /// How high its head stands over the wire hanging still.
    #[must_use]
    pub const fn height(&self) -> Meters {
        Meters::new(self.head.0)
    }

    /// How long it has been off the wire altogether, how often, and its arc's power now, W.
    #[must_use]
    pub const fn lost(&self) -> (Seconds, u32, f64) {
        (Seconds::new(self.gone), self.times, self.arc)
    }

    /// How much of its strips has worn away.
    #[must_use]
    pub const fn worn(&self) -> Meters {
        Meters::new(self.worn)
    }

    /// Whether its strips are worn through.
    #[must_use]
    pub fn spent(&self) -> bool {
        self.worn >= self.spec.strip.value()
    }

    /// Wears its strips `more`.
    pub fn wear(&mut self, more: Meters) {
        self.worn = (self.worn + more.value().max(0.0)).min(self.spec.strip.value());
    }

    /// New strips.
    pub const fn renew(&mut self) {
        self.worn = 0.0;
    }

    /// Goes on by a piece `dt` ([`Overhead::pieces`]) at `at` under `line` at `speed`, drawing `amps`; gives its push on the wire, for [`Overhead::step`].
    pub fn step(&mut self, line: &Overhead, at: Meters, speed: MetersPerSecond, amps: Amps, dt: Seconds) -> Newtons {
        let h = dt.value();
        if self.spent() {
            // The groove in its strips is open: their air is gone in a moment.
            self.air = Pascals::new(self.air.value() * libm::exp(-h / 0.15));
        }
        let s = self.spec;
        let share = self.air.value() / s.air.value();
        let v = speed.value();
        let wind = if self.force > 0.0 { s.lifts * v * v } else { 0.0 };
        let push = (s.push.value() + s.weight.value()) * share - s.weight.value() + wind;
        let was = self.force;
        self.force = (TOUCH * (self.head.0 - line.lift(at).value())).max(0.0);
        let ((m1, k1, c1), (m2, k2, c2)) = (s.head, s.arms);
        let between = k1 * (self.head.0 - self.arms.0) + c1 * (self.head.1 - self.arms.1);
        self.head.1 += h * (-self.force - between) / m1.value();
        self.arms.1 += h * (push + between - k2 * self.arms.0 - c2 * self.arms.1) / m2.value();
        self.head.0 += h * self.head.1;
        self.arms.0 += h * self.arms.1;
        // Folded, it lies on the roof a metre down.
        if self.arms.0 < -1.0 {
            (self.arms, self.head) = ((-1.0, 0.0), (-1.0, 0.0));
        }
        self.burn(was, v, amps.value().abs(), h);
        Newtons::new(self.force)
    }

    /// Its strips' wear and its arcs.
    fn burn(&mut self, was: f64, v: f64, amps: f64, h: f64) {
        // It arcs over a gap; dropped far off the wire it has let go of it.
        let near = self.head.0 > -0.3;
        let off = self.force <= 0.0 && near && v > 0.1;
        self.arc = if off { ARC * amps } else { 0.0 };
        if off {
            self.gone += h;
            self.times += u32::from(was > 0.0);
        }
        let ohms = OHMS * libm::sqrt(100.0 / self.force.max(1.0));
        let heat = if self.force > 0.0 { amps * amps * ohms } else { 0.0 };
        let [rubs, warms, arcs] = WEARS;
        let lost = rubs * RUBS * self.force * v + warms * heat + arcs * self.arc;
        self.wear(Meters::new(lost * h / (STRIPS.0 * STRIPS.1)));
    }
}

#[cfg(test)]
mod tests;
