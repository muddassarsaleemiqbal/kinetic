//! What a breaker's point does to concrete: every blow drives it a little deeper, its cone wedges the concrete apart, and when the crack
//! under it has come as far as the edge a piece is off.
//!
//! - **Down.** Concrete holds a pointed steel back with a pressure `S f_c` over the point's cross-section, `S = 82.6 (f_c/MPa)^−0.544`
//!   (Forrestal, Altman, Cargile & Hanchak, *An empirical equation for penetration depth of ogive-nose projectiles into concrete
//!   targets*, International Journal of Impact Engineering 15, 1994; at a breaker's 10 m/s its inertia term is nothing). So a point of
//!   half-angle `ψ` takes the work `S f_c π tan²ψ h³/3` to a depth `h`, till its shank fills the hole: hundreds of a hand breaker's
//!   40 J blows for a hand's width, a few seconds of an excavator's 3 kJ.
//! - **Apart.** The point presses the hole's sides out with `P/tan(ψ + φ)`, and a penny crack under it is held open to
//!   `c = (P / (π^{3/2} tan(ψ + φ) K))^{2/3}` (Lawn & Fuller, *Equilibrium penny-like cracks in indentation fracture*, Journal of
//!   Materials Science 10, 1975). Once it is through a slab of thickness `t` it is a through crack of half-length
//!   `c = (P / (2 t tan(ψ + φ) K))²/π` (Tada, Paris & Irwin), which runs far, so a thin slab breaks long before a block does.
//! - **Off.** At the edge the piece comes away as a wedge three times as wide at the edge as it is deep (the cone of 35° to the face of
//!   Fuchs, Eligehausen & Breen, *Concrete capacity design approach*, ACI Structural Journal 92, 1995).
//!
//! The concrete's toughness is `K = √(E G_F)` with `E = 21.5 GPa (f/10 MPa)^{1/3}` and `G_F = 73 N/m (f/MPa)^{0.18}` (*fib Model Code 2010*,
//! section 5.1). Its bars, which hold the pieces together, are not here.

use kn_math::det::{max, min, pow, sqrt};
use kn_units::{CubicMeters, Joules, Meters, Newtons, Pascals};

/// The share of a blow's energy that gets past the steel's end into the concrete; the rest goes back up the steel (an estimate).
const TAKEN: f64 = 0.8;
/// Steel's friction on crushed concrete.
const FRICTION: f64 = 0.35;

/// A breaker's steel.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Point {
    /// Its shank's diameter.
    pub shank: Meters,
    /// The tangent of its point's half-angle.
    pub taper: f64,
}

impl Point {
    /// A moil point on a shank of `shank`: a cone of 40° or so.
    #[must_use]
    pub const fn moil(shank: Meters) -> Self {
        Self { shank, taper: 0.364 }
    }
}

/// Concrete under a breaker: a slab, and the point standing in it some way from its edge.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Breaking {
    point: Point,
    /// What resists the point, Pa, and the concrete's toughness, Pa·√m.
    holds: f64,
    toughness: f64,
    thickness: f64,
    to_edge: f64,
    depth: f64,
}

/// What a blow did.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bite {
    /// How much deeper the point went.
    pub deeper: Meters,
    /// The most the point pressed with.
    pub force: Newtons,
    /// The piece that came off with it, and nothing if none did.
    pub off: CubicMeters,
}

impl Breaking {
    /// A point set `to_edge` from the edge of a slab `thickness` thick of concrete of compressive strength `strength`.
    #[must_use]
    pub fn new(point: Point, strength: Pascals, thickness: Meters, to_edge: Meters) -> Self {
        let mpa = max(strength.value() / 1e6, 1.0);
        let holds = 82.6 * pow(mpa, -0.544) * mpa * 1e6;
        let stiffness = 21.5e9 * pow(mpa / 10.0, 1.0 / 3.0);
        let toughness = sqrt(stiffness * 73.0 * pow(mpa, 0.18));
        Self { point, holds, toughness, thickness: thickness.value(), to_edge: to_edge.value(), depth: 0.0 }
    }

    /// How deep the point stands.
    #[must_use]
    pub const fn depth(&self) -> Meters {
        Meters::new(self.depth)
    }

    /// The point's cross-section at the surface `h` down, m².
    fn face(&self, h: f64) -> f64 {
        let r = min(h * self.point.taper, 0.5 * self.point.shank.value());
        core::f64::consts::PI * r * r
    }

    /// The depth that `work` joules more take it to from where it stands: the cone's cube, and a straight line past its nose.
    fn after(&self, work: f64) -> f64 {
        let t = self.point.taper;
        let nose = 0.5 * self.point.shank.value() / t;
        let per = self.holds * core::f64::consts::PI * t * t / 3.0;
        let done = per * pow(min(self.depth, nose), 3.0);
        let to_nose = per * nose * nose * nose - done;
        if self.depth < nose && work <= to_nose {
            return libm::cbrt((done + work) / per);
        }
        max(self.depth, nose) + (work - max(to_nose, 0.0)) / (self.holds * self.face(nose))
    }

    /// How far the crack under it has run with `force` on the point, m.
    fn crack(&self, force: f64) -> f64 {
        let t = self.point.taper;
        let apart = force * (1.0 - FRICTION * t) / (t + FRICTION);
        let opens = apart / self.toughness;
        let penny = pow(opens / pow(core::f64::consts::PI, 1.5), 2.0 / 3.0);
        if penny < self.thickness {
            return penny;
        }
        let through = opens / (2.0 * self.thickness);
        max(penny, through * through / core::f64::consts::PI)
    }

    /// One blow of `energy` on its steel. A piece that comes off leaves the point on a new edge as far away as the last, its hole gone.
    pub fn blow(&mut self, energy: Joules) -> Bite {
        let deep = min(self.after(TAKEN * max(energy.value(), 0.0)), self.thickness);
        let force = self.holds * self.face(deep);
        let deeper = deep - self.depth;
        self.depth = deep;
        if self.crack(force) < self.to_edge {
            return Bite { deeper: Meters::new(deeper), force: Newtons::new(force), off: CubicMeters::ZERO };
        }
        self.depth = 0.0;
        let off = 1.5 * self.to_edge * self.to_edge * min(self.thickness, self.to_edge);
        Bite { deeper: Meters::new(deeper), force: Newtons::new(force), off: CubicMeters::new(off) }
    }
}

#[cfg(test)]
mod tests;
