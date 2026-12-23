//! What makes an engine hold a truck back: a flap that shuts its exhaust, and exhaust valves opened a little at the top of
//! compression.
//!
//! - **A shut flap** in the pipe behind the turbine dams the exhaust up: the pistons push it out against that pressure, which its
//!   own leak and its relief valve set, below what would blow an exhaust valve off its seat against its spring.
//! - **Compression release** lets each charge out as it is squeezed: the piston has done the work of squeezing it and gets
//!   none of it back. It leaves for the exhaust and turns the turbine, whose boost makes the next charge bigger.
//!
//! Either is worked with no fuel in the cylinders.

use core::f64::consts::PI;

use kn_math::det;

use super::step::Engine;
use crate::combustion::Vent;
use crate::gas::{self, GAMMA_EXHAUST, R};

/// The valve that lets a charge out.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Release {
    /// Its effective opening, one valve lifted by a millimetre or two, m².
    pub area: f64,
    /// Where it begins to open and is shut again, rad from the top of compression.
    pub open: [f64; 2],
}

impl Release {
    /// For a cylinder of `bore`, m: an exhaust valve of 0.35 of it lifted 1/75 of it, 0.7 of the slit effective, from 50°
    /// before the top to 70° past it (an estimate of the class: a lift of 1 to 3 mm late in compression).
    #[must_use]
    pub fn sized(bore: f64) -> Self {
        Self { area: 0.7 * PI * 0.35 * bore * bore / 75.0, open: [-50.0 * PI / 180.0, 70.0 * PI / 180.0] }
    }
}

/// The flap in the exhaust.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Flap {
    /// The pipe's effective opening past it, open and shut, m².
    pub areas: [f64; 2],
    /// The pipe between the turbine and it, m³.
    pub volume: f64,
    /// The pressure over the air's its relief valve holds, Pa.
    pub holds: f64,
}

impl Flap {
    /// In a pipe of `bore`, m, half a metre of it to the turbine: it leaks a hundredth of the pipe, and its relief valve holds 3.5 bar
    /// (estimates of the class: exhaust brakes are held to 3 to 5 bar).
    #[must_use]
    pub fn sized(bore: f64) -> Self {
        let pipe = 0.25 * PI * bore * bore;
        Self { areas: [0.7 * pipe, 0.007 * pipe], volume: 0.5 * pipe, holds: 3.5e5 }
    }
}

/// How far over its holding pressure the relief valve is wide open, as far as the pipe is, Pa.
const RELIEVES: f64 = 1.5e5;
/// How long the flap takes to swing, s.
const SWINGS: f64 = 0.2;

/// An engine's brakes, as they are fitted and as they stand.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slowing {
    /// The valve train's, if it has one.
    pub release: Option<Release>,
    /// The exhaust's, if it has one.
    pub flap: Option<Flap>,
    /// Whether each is switched on.
    pub on: [bool; 2],
    /// How far the flap has swung shut, 0 to 1.
    pub shut: f64,
    /// The pressure in the pipe before it, Pa.
    pub dammed: f64,
}

impl Slowing {
    /// Both fitted to an engine whose cylinders are of `bore`, m, off, in air of `pressure`, Pa: its exhaust pipe 0.8 of
    /// that.
    #[must_use]
    pub fn fitted(bore: f64, pressure: f64) -> Self {
        Self {
            release: Some(Release::sized(bore)),
            flap: Some(Flap::sized(0.8 * bore)),
            on: [false; 2],
            shut: 0.0,
            dammed: pressure,
        }
    }

    /// Whether the valves let the charges out now.
    pub(super) const fn releasing(&self) -> bool {
        self.on[0] && self.release.is_some()
    }

    /// The pipe over a step of `dt`: `flow`, kg/s, of exhaust at `t`, K, comes into it from the turbine, and `after` is the pressure
    /// beyond the flap, Pa.
    fn step(&mut self, (flow, t): (f64, f64), after: f64, dt: f64) {
        let Some(flap) = self.flap else { return };
        let to = f64::from(u8::from(self.on[1]));
        self.shut += (to - self.shut).clamp(-dt / SWINGS, dt / SWINGS);
        if self.shut <= 0.0 {
            self.dammed = after;
            return;
        }
        let [open, shut] = flap.areas;
        let swung = open + (shut - open) * self.shut;
        let out = |p: f64| {
            let relief = ((p - after - flap.holds) / RELIEVES).clamp(0.0, 1.0) * open;
            gas::orifice(swung.max(relief), p, t, after, t, GAMMA_EXHAUST)
        };
        // Linearly implicit, as the air path's own volumes are.
        let fills = R * t / flap.volume;
        let (p, probe) = (self.dammed, 10.0);
        let slope = ((out(p + probe) - out(p)) / probe).max(0.0);
        self.dammed = p + dt * fills * (flow - out(p)) / (1.0 + dt * fills * slope);
    }
}

impl Engine {
    /// Fits it with both brakes, off.
    pub fn fit_brakes(&mut self) {
        self.slowing = Some(Slowing::fitted(self.spec.geometry.bore, self.air.p_exhaust));
    }

    /// The exhaust's pressure behind the turbine, `after` beyond the silencer, over a step of `dt`.
    pub(super) fn dam(&mut self, after: f64, dt: f64) -> f64 {
        let from = (self.air.flow_out.max(0.0), self.t_exhaust);
        let Some(s) = &mut self.slowing else { return after };
        s.step(from, after, dt);
        if s.flap.is_some() { s.dammed } else { after }
    }

    /// What a cylinder draws of what it would with its exhaust open: the gas left over the piston at the exhaust's pressure
    /// swells into the intake stroke first (Taylor, *The Internal-Combustion Engine in Theory and Practice* 1, 2nd ed., ch. 6).
    pub(super) fn swells(&self) -> f64 {
        if self.slowing.is_none_or(|s| s.shut <= 0.0) {
            return 1.0;
        }
        let over = (self.air.p_exhaust / self.air.p_intake.max(1.0)).max(1.0);
        let volumes = [0, crate::combustion::TDC].map(|k| self.table.volume.get(k).copied().unwrap_or(1.0));
        let ratio = volumes[0] / volumes[1];
        (1.0 - (det::pow(over, 1.0 / GAMMA_EXHAUST) - 1.0) / (ratio - 1.0)).clamp(0.05, 1.0)
    }

    /// Where a charge goes before its stroke is over: the exhaust manifold, while the valves let it out.
    pub(super) fn vent(&self) -> Option<Vent> {
        let s = self.slowing.filter(Slowing::releasing)?;
        let Release { area, open } = s.release?;
        Some(Vent { area, open, pressure: self.air.p_exhaust, temperature: self.t_exhaust })
    }
}
