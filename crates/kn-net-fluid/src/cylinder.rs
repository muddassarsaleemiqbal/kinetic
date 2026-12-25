//! A double-acting cylinder: each chamber's oil is compressed as the piston moves and flow enters
//! (`(V/β) dp/dt = Q − A v`, with cavitation near a vacuum), and the chambers' pressures push the rod,
//! `F = p_A A_A − p_B A_B` (Merritt, *Hydraulic Control Systems*, section 6.2). The rod is a mechanical port on a
//! slider joint: its velocity comes from the multibody solver and its force goes back. Seal friction is the joint's.
//!
//! Each chamber keeps the oil it holds as its state, `V (1 + p/β)` less any cavity, at the chamber's volume at the
//! end of the step (the travel at the last commit plus the rate times the step). Its backward-Euler law is then
//! `held(p, V_end) − held_before = Q dt`, so oil is neither made nor lost however the rod moves: the rate form
//! `C dp + A v dt`, its compliance taken at one end of the step, pumped oil into a sealed chamber worked back and
//! forth (issue #13).

use kn_units::{Meters, Newtons, Pascals};

use super::Fluid;
use super::compress::{squeezed, stored};
use kn_net_core::stamp::{at, shunt};
use kn_net_core::{Ctx, Element, Node, PortKind};

/// A double-acting cylinder. Terminals: the cap end (A, extends) and the rod end (B).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cylinder {
    terminals: [Node; 2],
    cap_area: f64,
    rod_area: f64,
    stroke: f64,
    dead: f64,
    bulk: f64,
    rate: f64,
    travel: f64,
    /// The travel at the last commit: the step's start.
    start: f64,
    /// The oil each chamber held at the last commit, m³ at gauge zero.
    oil: [f64; 2],
    /// Whether `start` and `oil` were set from the first motion.
    primed: bool,
    previous: [f64; 2],
    force: Newtons,
    /// Whether its rod is jammed in its gland ([`Cylinder::seize`]).
    seized: bool,
    /// The bubbles' share of its oil, at the atmosphere's pressure.
    #[serde(default)]
    air: f64,
}

impl Cylinder {
    /// A cylinder of `bore`, `rod` diameter and `stroke`, with `fluid`, each chamber holding a dead volume of 5 %
    /// of its swept volume plus its port.
    #[must_use]
    pub fn new(cap: Node, rod_end: Node, bore: Meters, rod: Meters, stroke: Meters, fluid: Fluid) -> Self {
        let cap_area = core::f64::consts::PI * bore.value() * bore.value() / 4.0;
        let rod_area = cap_area - core::f64::consts::PI * rod.value() * rod.value() / 4.0;
        Self {
            terminals: [cap, rod_end],
            cap_area,
            rod_area,
            stroke: stroke.value(),
            dead: 0.05 * cap_area * stroke.value() + 2e-5,
            bulk: fluid.bulk_modulus.value(),
            rate: 0.0,
            travel: 0.0,
            start: 0.0,
            oil: [0.0; 2],
            primed: false,
            previous: [0.0; 2],
            force: Newtons::ZERO,
            seized: false,
            air: 0.0,
        }
    }

    /// With its cap end's and rod end's oil at these pressures as it starts: a ram that carries its load from the first step, where one
    /// that starts empty of pressure lets it drop on its oil. Its nodes' potentials are the caller's to set.
    #[must_use]
    pub fn charged(mut self, pressures: [Pascals; 2]) -> Self {
        self.previous = pressures.map(Pascals::value);
        self
    }

    /// Sets the share of its oil that is bubbles of air, taken at the atmosphere's pressure ([`AirInOil`](crate::AirInOil)). They come and go
    /// with the oil that carries them, so its pressures stay.
    pub fn set_air(&mut self, share: f64) {
        self.air = kn_math::det::clamp(share, 0.0, 1.0);
        self.oil = self.held_by_each(self.previous, self.volumes(self.start));
    }

    /// Jams its piston where it stands, its rod bent and wedged in the gland: its oil pushes the barrel alone, and
    /// neither chamber's room changes again.
    pub fn seize(&mut self) {
        self.seized = true;
        self.rate = 0.0;
        self.travel = self.start;
        self.force = Newtons::ZERO;
    }

    /// Whether it is jammed.
    #[must_use]
    pub const fn is_seized(&self) -> bool {
        self.seized
    }

    /// The push of pressures `v` on its rod, N.
    fn push(&self, v: &[f64]) -> f64 {
        if self.seized { 0.0 } else { at(v, 0) * self.cap_area - at(v, 1) * self.rod_area }
    }

    /// The chambers' volumes at travel `x`: linear in it, past the stroke's ends too (the rod is held at its ends by
    /// its joint's stops in the multibody solver, which a travel a little past them stands for), never below a
    /// hundredth of a chamber's dead volume. Clamped at the stroke's ends instead, a chamber's volume stopped
    /// following the rod the step its end of travel fell inside the step: the drive line's damping `A² / (G + C / Δt)`
    /// went to zero, and the rod, light, took the line's whole effort alone. A crane's steering cylinder meeting its
    /// stop at 0.18 m/s was given 27 kN with no damping where 270 kN·s/m had held it, was thrown to 43 m/s in a
    /// substep, and its linkage was projected through to its other assembly (scene A at 4.3 s, the asweep spike).
    fn volumes(&self, x: f64) -> [f64; 2] {
        let floor = 0.01 * self.dead;
        [
            kn_math::det::max(self.dead + self.cap_area * x, floor),
            kn_math::det::max(self.dead + self.rod_area * (self.stroke - x), floor),
        ]
    }

    /// The chambers' volumes at the end of a step of `dt`.
    fn volumes_at_end(&self, dt: f64) -> [f64; 2] {
        self.volumes(self.start + self.rate * dt)
    }

    /// The oil a chamber of volume `vol` holds at gauge pressure `p`, m³ at gauge zero, and its derivative in `p`.
    fn held(&self, p: f64, vol: f64) -> (f64, f64) {
        let (pressed, slope) = stored(p, vol / self.bulk);
        let (room, more) = squeezed(p, self.air * vol);
        (vol + pressed + room, slope + more)
    }

    /// The oil each chamber holds at pressures `p` and volumes `vol`.
    fn held_by_each(&self, [pa, pb]: [f64; 2], [va, vb]: [f64; 2]) -> [f64; 2] {
        [self.held(pa, va).0, self.held(pb, vb).0]
    }

    /// The force on the rod at the last commit, extending positive.
    #[must_use]
    pub fn force(&self) -> Newtons {
        self.force
    }

    /// The oil both chambers hold at the last commit, at gauge zero.
    #[must_use]
    pub fn oil(&self) -> kn_units::CubicMeters {
        let [a, b] = self.oil;
        kn_units::CubicMeters::new(a + b)
    }

    /// The cap end's and rod end's pressures at the last commit.
    #[must_use]
    pub fn pressures(&self) -> [Pascals; 2] {
        self.previous.map(Pascals::new)
    }

    /// The rod's travel (the multibody solver's).
    #[must_use]
    pub fn travel(&self) -> Meters {
        Meters::new(self.travel)
    }

    /// The cap end's area.
    #[must_use]
    pub fn cap_area(&self) -> kn_units::SquareMeters {
        kn_units::SquareMeters::new(self.cap_area)
    }
}

impl Element<f64> for Cylinder {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn stores(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let dt = ctx.dt.value();
        for (k, (&vol, &before)) in self.volumes_at_end(dt).iter().zip(&self.oil).enumerate() {
            let (now, slope) = self.held(at(v, k), vol);
            shunt(flows, jac, 2, k, (now - before) / dt, slope / dt);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let volumes = self.volumes_at_end(ctx.dt.value());
        self.previous = [at(v, 0), at(v, 1)];
        self.oil = self.held_by_each(self.previous, volumes);
        self.start = self.travel;
        self.force = Newtons::new(self.push(v));
    }

    fn commit_linear(&mut self, ctx: &Ctx, from: &[f64], v: &[f64]) {
        let volumes = self.volumes_at_end(ctx.dt.value());
        let linear = |k: usize, vol: f64| {
            let (p0, p1) = (at(from, k), at(v, k));
            let (held, slope) = self.held(p0, vol);
            held + slope * (p1 - p0)
        };
        let [va, vb] = volumes;
        self.oil = [linear(0, va), linear(1, vb)];
        self.previous = [at(v, 0), at(v, 1)];
        self.start = self.travel;
        self.force = Newtons::new(self.push(v));
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Linear)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        if self.seized {
            return;
        }
        self.rate = rate;
        self.travel = position;
        if !self.primed {
            self.primed = true;
            self.start = position;
            self.oil = self.held_by_each(self.previous, self.volumes(position));
        }
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.travel)
    }

    fn effort(&self, _: &Ctx, v: &[f64]) -> f64 {
        self.push(v)
    }
}
