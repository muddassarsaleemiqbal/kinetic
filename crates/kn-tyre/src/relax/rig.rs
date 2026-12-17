//! A test rig, not the coupling: a quarter vehicle on one tyre along a slope, its hub's mass and its wheel's spin, a
//! hub brake held at position as the core's joint rows are, and the tyre's along row, solved together exactly (a
//! two-row box problem by projected Gauss–Seidel to convergence) at 240 Hz. The low-speed cases L1–L5 run on it;
//! the vehicle's own rows are `kn-couple-traction`'s (plan 1.14).

use kn_units::{Meters, MetersPerSecond, Newtons, Seconds};

use super::{Carcass, CarcassStiffness, SeriesRows, transport};
use crate::brush::{Brush, Savkoor};

pub(super) const G: f64 = 9.81;
pub(super) const H: f64 = 1.0 / 240.0;

/// The rig's tyre and body.
#[derive(Clone, Debug)]
pub(super) struct Rig {
    pub mass: f64,
    pub inertia: f64,
    pub radius: f64,
    /// The slope's rise toward `+x`.
    pub slope: f64,
    pub brush: Brush,
    pub stiffness: CarcassStiffness,
    pub savkoor: Savkoor,
    pub carcass: Carcass,
    /// Relax with the gate (`true`), or at the plain rolling speed.
    pub gate: bool,
    pub x: f64,
    pub v: f64,
    pub omega: f64,
    /// The wheel's angle from its hub.
    pub hinge: f64,
    pub anchor: Option<f64>,
}

/// What one step solved.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Solved {
    pub tread: f64,
    pub brake: f64,
    pub brake_max: f64,
}

impl Rig {
    /// A 400 kg quarter vehicle with a 1.2 kg·m², 0.3 m wheel on a car tyre (C_κ 80 kN, C_α 60 kN, μ 1.0 and 0.95),
    /// relaxation lengths 0.15 m and 0.4 m, its carcass damped at 5 % on the quarter mass.
    pub fn car(slope_deg: f64, speed: f64) -> Self {
        let mass = 400.0;
        let slope = slope_deg.to_radians();
        let brush = Brush {
            slip_stiffness: Newtons::new(80e3),
            cornering_stiffness: Newtons::new(60e3),
            friction: [1.0, 0.95],
            half_length: Meters::new(0.07),
        };
        let k = [80e3 / 0.15, 60e3 / 0.4];
        let damper = k.map(|k| 2.0 * 0.05 * libm::sqrt(k * mass));
        let stiffness = CarcassStiffness { spring: k, damper, torsion: 1500.0, torsion_damper: 0.0 };
        let carcass = Carcass::on(MetersPerSecond::new(speed), brush.half_length);
        Self {
            mass,
            inertia: 1.2,
            radius: 0.3,
            slope,
            brush,
            stiffness,
            savkoor: Savkoor::NONE,
            carcass,
            gate: true,
            x: 0.0,
            v: speed,
            omega: speed / 0.3,
            hinge: 0.0,
            anchor: None,
        }
    }

    pub fn load(&self) -> f64 {
        self.mass * G * libm::cos(self.slope)
    }

    /// One step: brake torque up to `brake_max` holding the hinge, drive torque `drive` on the wheel, a push `push`
    /// along the slope on the hub, and the hub's own pitch rate `pitch` (which a locked wheel turns with).
    pub fn step(&mut self, brake_max: f64, drive: f64, push: f64, pitch: f64) -> Solved {
        let (m, i, r, h) = (self.mass, self.inertia, self.radius, H);
        let load = Newtons::new(self.load());
        let rolling = MetersPerSecond::new(self.omega * r);
        let (speed, s) = transport(self.carcass.transport, rolling, self.brush.half_length, Seconds::new(h));
        let speed = if self.gate { speed } else { rolling.abs() };
        let rows = SeriesRows::build(
            &self.carcass,
            &self.stiffness,
            (&self.brush, load),
            &self.savkoor,
            speed,
            Seconds::new(h),
        );
        let (rr, b, fmax) = (rows.compliance[0][0], rows.bias[0].value(), rows.bound.semi[0].value());
        // Free motion.
        let vf = self.v + h * (push / m - G * libm::sin(self.slope));
        let wf = self.omega + h * drive / i;
        if brake_max > 0.0 && self.anchor.is_none() {
            self.anchor = Some(self.hinge);
        }
        let e = self.anchor.map_or(0.0, |a| self.hinge - a);
        // [F, T]: A [F, T] + c = 0, F on the hub along x (on the wheel −r F), T on the wheel.
        let a11 = h / m + h * r * r / i + rr;
        let (a12, a22) = (-h * r / i, h / i);
        let c1 = vf - r * wf + b;
        let c2 = wf - pitch + e / h;
        let (mut f, mut t) = (self.carcass.force[0].value(), 0.0);
        for _ in 0..2000 {
            f = (-(c1 + a12 * t) / a11).clamp(-fmax, fmax);
            t = if brake_max > 0.0 { (-(c2 + a12 * f) / a22).clamp(-brake_max, brake_max) } else { 0.0 };
        }
        self.v = vf + h * f / m;
        self.omega = wf + h * (-r * f + t) / i;
        self.x += h * self.v;
        self.hinge += h * (self.omega - pitch);
        if brake_max <= 0.0 || t.abs() >= brake_max * (1.0 - 1e-12) {
            self.anchor = if brake_max > 0.0 { Some(self.hinge) } else { None };
        }
        let slip = MetersPerSecond::new(self.v - r * self.omega);
        rows.finish(&mut self.carcass, &self.stiffness, [Newtons::new(f), Newtons::new(0.0)], slip);
        self.carcass.transport = s;
        Solved { tread: f, brake: t, brake_max }
    }
}
