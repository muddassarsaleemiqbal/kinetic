//! Liquid tanks (`machines-storage.md` §5): a box tank's liquid as a rigid payload plus one sloshing mode per
//! horizontal axis, its free surface and its pick-up's immersion.
//!
//! The equivalent mechanical model (Abramson, ed., *The Dynamic Behavior of Liquids in Moving Containers*, NASA
//! SP-106, 1966, ch. 6; Dodge, *The New "Dynamic Behavior of Liquids in Moving Containers"*, SwRI 2000, ch. 3): in a
//! rectangular span `L` filled to `h`, the first mode has
//!
//! ```text
//! ω² = (π g / L) tanh(π h / L),      m₁ / m = (8 / π³) (L / h) tanh(π h / L),      h₁ = h − (L / π) tanh(π h / 2L)
//! ```
//!
//! `h₁` (the mode's height above the floor) is the resultant height of its wall pressure, `cosh(k y)` with
//! `k = π / L`, worked here from the potential flow; it was not checked against the books' text. `N` transverse
//! baffles cut the span along the tank to `L / (N + 1)` and damp the mode (`docs/decisions.md` §189).
//!
//! The coupling (plan 1.19) carries the whole liquid on the tank's body as a rigid payload (`World::set_body_payload`)
//! and adds, each step, the sloshing mass's lag behind it: with `f` the specific force the tank feels (its
//! acceleration less gravity, in its own frame), the mode obeys `q̈ + 2ζω q̇ + ω² q = −f` and the tank feels
//! `−m₁ q̈ = m₁ (ω² q + 2ζω q̇ + f)` at height `h₁` (`World::apply_force`). Standing still on a slope the extra force
//! is zero; the moment a train brakes it is `m₁ a`, and the full rigid force less it is the rigid mass's, `m₀ a`, as
//! the model has it. Each step solves the oscillator exactly for the step's force.

mod surface;
#[cfg(test)]
mod tests;

pub use surface::{level, volume};

use core::f64::consts::PI;

use kn_math::{DMat3, DVec3};
use kn_units::{CubicMeters, Kilograms};

/// The damping ratio of the mode in a bare tank (the design's `~0.015`).
pub const BARE: f64 = 0.015;

/// The damping ratio with one baffle or more (within the design's 0.18–0.35 for perforated baffles; §189).
pub const BAFFLED: f64 = 0.35;

/// The least vertical specific force the mode's frequency is worked from, m/s² (falling, or upside down).
const LEAST_G: f64 = 0.5;

/// The fill above which the roof stops the slosh: the sloshing mass fades to nothing between this and full.
const CROWDED: f64 = 0.95;

/// A box tank: its inside, liquid and pick-up.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct TankSpec {
    /// Its inside, m: along (`x`), up (`y`), across (`z`), centred on the tank's origin.
    pub size: DVec3,
    /// The liquid's density, kg/m³.
    pub density: f64,
    /// Transverse baffles along it.
    pub baffles: u16,
    /// The pick-up's mouth in the tank's frame, m.
    pub pickup: DVec3,
}

/// One horizontal mode: its natural frequency (rad/s), sloshing mass (kg), damping ratio and height above the floor
/// (m).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mode {
    /// `ω`.
    pub omega: f64,
    /// `m₁`.
    pub mass: f64,
    /// `ζ`.
    pub damping: f64,
    /// `h₁`.
    pub height: f64,
    /// The span it sloshes across, m.
    pub span: f64,
}

/// A box tank and its liquid.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Tank {
    spec: TankSpec,
    liquid: f64,
    /// Each mode's displacement (m) and velocity (m/s), along then across.
    q: [f64; 2],
    v: [f64; 2],
    /// The free surface's normal and offset at the last step.
    normal: DVec3,
    offset: f64,
    /// The specific force at the last step, m/s².
    force: DVec3,
}

impl Tank {
    /// `spec` holding `liquid` (m³, at most its volume), settled under gravity.
    #[must_use]
    pub fn new(spec: TankSpec, liquid: CubicMeters) -> Self {
        let mut tank = Self {
            spec,
            liquid: 0.0,
            q: [0.0; 2],
            v: [0.0; 2],
            normal: DVec3::Y,
            offset: 0.0,
            force: DVec3::new(0.0, 9.81, 0.0),
        };
        tank.set_liquid(liquid);
        tank
    }

    /// Fills or drains it to `liquid` (clamped to its volume); the slosh keeps its state.
    pub fn set_liquid(&mut self, liquid: CubicMeters) {
        let s = self.spec.size;
        self.liquid = kn_math::det::clamp(liquid.value(), 0.0, s.x * s.y * s.z);
        self.offset = level(self.normal, self.liquid, s);
    }

    /// Its liquid, m³.
    #[must_use]
    pub const fn liquid(&self) -> CubicMeters {
        CubicMeters::new(self.liquid)
    }

    /// Its spec.
    #[must_use]
    pub const fn spec(&self) -> &TankSpec {
        &self.spec
    }

    /// The level depth, m: the liquid spread flat over the floor.
    fn depth(&self) -> f64 {
        self.liquid / (self.spec.size.x * self.spec.size.z)
    }

    /// The mode along `axis` (0 along, 1 across) under a vertical specific force `g` (m/s²).
    #[must_use]
    pub fn mode(&self, axis: usize, g: f64) -> Mode {
        let s = self.spec.size;
        let (span, damping) = if axis == 0 {
            let n = f64::from(self.spec.baffles) + 1.0;
            (s.x / n, if self.spec.baffles > 0 { BAFFLED } else { BARE })
        } else {
            (s.z, BARE)
        };
        let h = self.depth();
        let m = self.spec.density * self.liquid;
        if h <= 0.0 {
            return Mode { omega: 0.0, mass: 0.0, damping, height: 0.0, span };
        }
        let k = PI / span;
        let t = kn_math::det::tanh(k * h);
        let g = kn_math::det::max(g, LEAST_G);
        let fill = h / s.y;
        let roof = kn_math::det::clamp((1.0 - fill) / (1.0 - CROWDED), 0.0, 1.0);
        let ratio = 8.0 / (PI * PI * PI) * (span / h) * t * roof * roof * (3.0 - 2.0 * roof);
        Mode {
            omega: kn_math::det::sqrt(g * k * t),
            mass: ratio * m,
            damping,
            height: h - kn_math::det::tanh(0.5 * k * h) / k,
            span,
        }
    }

    /// Advances its slosh over `dt` seconds under the specific force `f` (m/s², tank frame: the tank's acceleration
    /// less gravity, `+g` up at rest) and settles its free surface. Returns the force the sloshing adds to the rigid
    /// payload's, as (force, point) in the tank's frame, one along and one across.
    pub fn advance(&mut self, f: DVec3, dt: f64) -> [(DVec3, DVec3); 2] {
        let floor = -0.5 * self.spec.size.y;
        let forcing = [f.x, f.z];
        let mut out = [(DVec3::ZERO, DVec3::ZERO); 2];
        for (axis, slot) in out.iter_mut().enumerate() {
            let mode = self.mode(axis, f.y);
            let (Some(q), Some(v), Some(&u)) = (self.q.get_mut(axis), self.v.get_mut(axis), forcing.get(axis)) else {
                continue;
            };
            if mode.mass <= 0.0 {
                (*q, *v) = (0.0, 0.0);
                continue;
            }
            (*q, *v) = oscillate(*q, *v, -u, mode.omega, mode.damping, dt);
            // The wave cannot swing further than its compartment's half-span from where the steady force holds it;
            // there it breaks on the wall (its speed is lost).
            let w = mode.omega;
            let (rest, limit) = (-u / (w * w), 0.5 * mode.span);
            if (*q - rest).abs() > limit {
                *q = rest + kn_math::det::clamp(*q - rest, -limit, limit);
                *v = 0.0;
            }
            let push = mode.mass * (w * w * *q + 2.0 * mode.damping * w * *v + u);
            let along = if axis == 0 { DVec3::X } else { DVec3::Z };
            *slot = (along * push, DVec3::new(0.0, floor + mode.height, 0.0));
        }
        self.force = f;
        if f.length_squared() > 1e-12 {
            self.normal = f.normalize();
        }
        self.offset = level(self.normal, self.liquid, self.spec.size);
        out
    }

    /// Settles it at rest under the specific force `f` (m/s², tank frame): each mode where the force holds it, still,
    /// and the free surface normal to the force.
    pub fn settle(&mut self, f: DVec3) {
        self.force = f;
        let modes = [self.mode(0, f.y), self.mode(1, f.y)];
        for ((q, u), mode) in self.q.iter_mut().zip([f.x, f.z]).zip(modes) {
            *q = if mode.mass > 0.0 { -u / (mode.omega * mode.omega) } else { 0.0 };
        }
        self.v = [0.0; 2];
        if f.length_squared() > 1e-12 {
            self.normal = f.normalize();
        }
        self.offset = level(self.normal, self.liquid, self.spec.size);
    }

    /// The liquid as a rigid payload: its mass, its centre (level, in the tank's frame) and its inertia about it.
    #[must_use]
    pub fn payload(&self) -> (Kilograms, DVec3, DMat3) {
        let s = self.spec.size;
        let h = kn_math::det::min(self.depth(), s.y);
        let m = self.spec.density * self.liquid;
        let i = |a: f64, b: f64| m * (a * a + b * b) / 12.0;
        let inertia = DMat3::from_diagonal(DVec3::new(i(h, s.z), i(s.x, s.z), i(s.x, h)));
        (Kilograms::new(m), DVec3::new(0.0, 0.5 * (h - s.y), 0.0), inertia)
    }

    /// The pick-up's depth below the free surface, m (negative: it draws vapour): the steady surface's distance plus
    /// the sloshing wave's height at the pick-up. The wave is the mode's departure from where the steady force holds
    /// it, `e = q + f / ω²` (the steady tilt is the plane's already), as the tilt that moves the liquid's centre as
    /// the mode does, `12 m₁ e / (ρ L³ W)` across its compartment.
    #[must_use]
    pub fn pickup_depth(&self) -> f64 {
        let s = self.spec.size;
        let p = self.spec.pickup;
        let steady = self.offset - self.normal.dot(p);
        let g = self.normal.y.abs();
        let mut wave = 0.0;
        let places = [(compartment(p.x, s.x, self.spec.baffles), s.z, self.force.x), (p.z, s.x, self.force.z)];
        for (axis, (&q, (local, width, f))) in self.q.iter().zip(places).enumerate() {
            let mode = self.mode(axis, self.force.y);
            if mode.mass > 0.0 {
                let q = q + f / (mode.omega * mode.omega);
                let l = mode.span;
                let compartments = if axis == 0 { f64::from(self.spec.baffles) + 1.0 } else { 1.0 };
                let tilt = 12.0 * mode.mass / compartments * q / (self.spec.density * l * l * l * width);
                wave += tilt * local;
            }
        }
        steady + wave * g
    }

    /// Whether the pick-up draws vapour.
    #[must_use]
    pub fn starved(&self) -> bool {
        self.pickup_depth() <= 0.0
    }

    /// The free surface: its normal and offset (`n · p = d`, tank frame).
    #[must_use]
    pub const fn surface(&self) -> (DVec3, f64) {
        (self.normal, self.offset)
    }

    /// Each mode's displacement and velocity, along then across, m and m/s.
    #[must_use]
    pub const fn slosh(&self) -> ([f64; 2], [f64; 2]) {
        (self.q, self.v)
    }
}

/// `x`'s offset from the middle of its compartment, in a tank of length `length` with `baffles` evenly spaced.
fn compartment(x: f64, length: f64, baffles: u16) -> f64 {
    let n = f64::from(baffles) + 1.0;
    let span = length / n;
    let from = x + 0.5 * length;
    let k = kn_math::det::clamp(libm::floor(from / span), 0.0, n - 1.0);
    from - (k + 0.5) * span
}

/// The damped oscillator `q̈ + 2ζω q̇ + ω² q = u` over `dt` from `(q, v)` under a constant `u`, exactly (`ζ < 1`).
fn oscillate(q: f64, v: f64, u: f64, omega: f64, zeta: f64, dt: f64) -> (f64, f64) {
    let w2 = omega * omega;
    let rest = u / w2;
    let zeta = kn_math::det::min(zeta, 0.95);
    let sigma = zeta * omega;
    let wd = omega * kn_math::det::sqrt(1.0 - zeta * zeta);
    let (s, c) = kn_math::det::sin_cos(wd * dt);
    let decay = kn_math::det::exp(-sigma * dt);
    let e = q - rest;
    let e1 = decay * (e * c + (v + sigma * e) / wd * s);
    let v1 = decay * (v * c - (sigma * v + w2 * e) / wd * s);
    (rest + e1, v1)
}
