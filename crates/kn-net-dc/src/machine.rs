//! Brushed DC machines with wound or permanent fields (`machines-electric.md` §2.1): permanent-magnet, series, shunt
//! and compound, with saturation, brush drop, winding temperature and exact exponential (zero-order-hold) RL steps.
//!
//! The armature loop (Hughes & Drury, *Electric Motors and Drives*, 5th ed., ch. 3; Fitzgerald, Kingsley & Umans,
//! *Electric Machinery*, 6th ed., ch. 7):
//!
//! ```text
//! V_a = R i_a + L di_a/dt + V_b(i_a) + k Φ(i_f) ω,      τ = k Φ(i_f) i_a
//! V_b(i) = V_b0 tanh(i / i_b0),      Φ(i) = Φ_res + Φ_sat tanh(i / i_sat)   (Φ ≡ 1 with magnets)
//! ```
//!
//! A series machine's field carries the armature current (`R` and `L` are both windings'); a shunt machine's field
//! has terminals of its own; a compound machine has both, on one pole: `Φ(i_sh ± (N_se/N_sh) i_a)`, the series turns
//! helping the shunt's (cumulative: the flux and the torque rise with load and the speed sags) or fighting them
//! (differential: the speed holds or rises, until more current makes no more torque). Over a step each RL loop moves exactly as it would under its end-of-step driving voltage
//! held (Franklin, Powell & Workman, *Digital Control of Dynamic Systems*, §4.3): `i' = α i + (1 − α) V / R` with
//! `α = e^(−R Δt / L)`, so an armature whose `L/R` is under a step (a starter's, about 2 ms) takes its first step's
//! current whole, where backward Euler lags it by up to a half (`validation.md` DC-05). The brush drop and the
//! series field's flux depend on the current being found, so the element solves its own scalar equation by Newton.
//!
//! Resistances rise with the windings' temperature, `R = R₂₀ (1 + 0.00393 (T − 20 °C))` (annealed copper, IEC 60028).
//! The existing [`crate::DcMotor`] is left as it was (backward Euler), since scenes are built on it
//! (`docs/decisions.md` §190).

use kn_units::{Amps, Coulombs, Henries, Kelvin, NewtonMeters, Ohms, Radians, RadiansPerSecond};
use kn_units::{VoltSecondsPerRadian, Volts, Watts};

use kn_net_core::stamp::{add, at};
use kn_net_core::{Branch, Ctx, Element, Node, PortKind};

mod brushes;

pub(crate) use brushes::Wear;

/// Annealed copper's resistance coefficient at 20 °C, 1/K (IEC 60028).
const COPPER: f64 = 0.003_93;

/// What an open armature still conducts, S, so its node is held.
const OPEN: f64 = 1e-6;

/// A wound field's flux against its current: `Φ_res + Φ_sat tanh(i / i_sat)`, per unit of the machine's `k`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Saturation {
    /// `Φ_sat`.
    pub saturated: f64,
    /// `i_sat`, where the curve bends.
    pub knee: Amps,
    /// `Φ_res`, the residual magnetism.
    pub residual: f64,
}

impl Saturation {
    /// Its flux and the flux's slope at field current `i`.
    #[must_use]
    pub fn flux(&self, i: f64) -> (f64, f64) {
        let knee = self.knee.value();
        let t = kn_math::det::tanh(i / knee);
        (self.residual + self.saturated * t, self.saturated * (1.0 - t * t) / knee)
    }
}

/// A DC machine's field.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Field {
    /// Magnets: `Φ ≡ 1`.
    Permanent,
    /// A field in series with the armature.
    Series {
        /// Its resistance at 20 °C.
        resistance: Ohms,
        /// Its inductance.
        inductance: Henries,
        /// Its flux curve.
        saturation: Saturation,
    },
    /// A field on terminals of its own.
    Shunt {
        /// Its resistance at 20 °C.
        resistance: Ohms,
        /// Its inductance.
        inductance: Henries,
        /// Its flux curve.
        saturation: Saturation,
    },
    /// A shunt field on terminals of its own and a series field carrying the armature current, on the same poles.
    Compound {
        /// The shunt field's resistance at 20 °C.
        resistance: Ohms,
        /// The shunt field's inductance.
        inductance: Henries,
        /// The series field's resistance at 20 °C and its inductance.
        series: (Ohms, Henries),
        /// The series field's turns over the shunt's, positive cumulative, negative differential.
        turns: f64,
        /// Its flux curve, against the shunt field's current.
        saturation: Saturation,
    },
}

/// The current through a resistance and inductance after `dt` under `volts` held, from `i`, and its slope in `volts`.
pub(crate) fn zoh(i: f64, r: f64, l: f64, dt: f64, volts: f64) -> (f64, f64) {
    let alpha = if l > 0.0 { kn_math::det::exp(-r * dt / l) } else { 0.0 };
    let g = (1.0 - alpha) / r;
    (alpha * i + g * volts, g)
}

/// A brushed DC machine.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DcMachine {
    terminals: [Node; 4],
    count: usize,
    field: Field,
    k: VoltSecondsPerRadian,
    resistance: Ohms,
    inductance: Henries,
    /// The brush drop `V_b0` and its knee current.
    brushes: (f64, f64),
    winding: f64,
    wear: Wear,
    rate: f64,
    angle: f64,
    current: f64,
    field_current: f64,
}

impl DcMachine {
    fn with(terminals: [Node; 4], count: usize, field: Field, k: VoltSecondsPerRadian, r: Ohms, l: Henries) -> Self {
        Self {
            terminals,
            count,
            field,
            k,
            resistance: r,
            inductance: l,
            brushes: (0.0, 1.0),
            winding: 293.15,
            wear: Wear::NONE,
            rate: 0.0,
            angle: 0.0,
            current: 0.0,
            field_current: 0.0,
        }
    }

    /// A permanent-magnet machine between its positive and negative terminals, armature `k`, `R` and `L`.
    #[must_use]
    pub fn permanent(positive: Node, negative: Node, k: VoltSecondsPerRadian, r: Ohms, l: Henries) -> Self {
        Self::with([positive, negative, Node::REFERENCE, Node::REFERENCE], 2, Field::Permanent, k, r, l)
    }

    /// A series machine (a starter, a winch): armature `R` and `L`, with `field` (a [`Field::Series`]) in series.
    #[must_use]
    pub fn series(positive: Node, negative: Node, k: VoltSecondsPerRadian, r: Ohms, l: Henries, field: Field) -> Self {
        Self::with([positive, negative, Node::REFERENCE, Node::REFERENCE], 2, field, k, r, l)
    }

    /// A shunt (or separately excited) or compound machine: armature terminals, shunt field terminals, and `field` (a
    /// [`Field::Shunt`] or [`Field::Compound`]).
    #[must_use]
    pub fn shunt(
        armature: (Node, Node),
        field_terminals: (Node, Node),
        k: VoltSecondsPerRadian,
        r: Ohms,
        l: Henries,
        field: Field,
    ) -> Self {
        Self::with([armature.0, armature.1, field_terminals.0, field_terminals.1], 4, field, k, r, l)
    }

    /// Gives it carbon brushes dropping `drop` (`V_b0`), rising to it as `tanh(i / knee)`.
    #[must_use]
    pub fn with_brushes(mut self, drop: Volts, knee: Amps) -> Self {
        self.brushes = (drop.value(), knee.value());
        self
    }

    /// Gives its brushes a life: they are gone after `charge` has crossed them, or after the armature has turned `turning`,
    /// or by a share of each.
    #[must_use]
    pub const fn with_brush_life(mut self, charge: Coulombs, turning: Radians) -> Self {
        self.wear.life = Some((charge.value(), turning.value()));
        self
    }

    /// Gives its armature the speed it flies apart at.
    #[must_use]
    pub const fn with_burst(mut self, rate: RadiansPerSecond) -> Self {
        self.wear.bursts = rate.value();
        self
    }

    /// The share of its brushes gone; over the last tenth they float and it runs weak, or not at all.
    #[must_use]
    pub const fn brushes_worn(&self) -> f64 {
        self.wear.worn
    }

    /// Wears its brushes by `charge` across them over `turning` of the armature, as a history it was not run through.
    pub fn wear_brushes(&mut self, charge: Coulombs, turning: Radians) {
        self.wear.wear(charge.value(), turning.value());
    }

    /// Fits new brushes.
    pub const fn renew_brushes(&mut self) {
        self.wear.worn = 0.0;
    }

    /// Whether its armature's winding is open: flown apart past its burst speed, or burnt ([`Self::burn`]).
    #[must_use]
    pub const fn open(&self) -> bool {
        self.wear.open
    }

    /// Burns its armature's winding open: the solder runs out of the commutator's risers.
    pub const fn burn(&mut self) {
        self.wear.open = true;
    }

    /// Its losses at the last commit: in the armature and its brushes, and in its fields.
    #[must_use]
    pub fn losses(&self) -> [Watts; 2] {
        let i = self.current;
        let (drop, knee) = self.brushes;
        let copper = self.copper();
        let contact = drop * kn_math::det::tanh(i / knee) * i;
        let armature = self.resistance.value() * copper / self.wear.contact().max(1e-9) * i * i + contact;
        let field = match self.field {
            Field::Permanent => 0.0,
            Field::Series { resistance, .. } => resistance.value() * copper * i * i,
            Field::Shunt { resistance, .. } => resistance.value() * copper * self.field_current * self.field_current,
            Field::Compound { resistance, series, .. } => {
                copper * (resistance.value() * self.field_current * self.field_current + series.0.value() * i * i)
            }
        };
        [Watts::new(armature), Watts::new(field)]
    }

    /// Sets its windings' temperature (their resistances follow).
    pub fn set_winding_temperature(&mut self, t: Kelvin) {
        self.winding = t.value();
    }

    fn copper(&self) -> f64 {
        1.0 + COPPER * (self.winding - 293.15)
    }

    /// The field current at the step's end under field voltage `volts` (a shunt field), and its slope.
    fn field_at(&self, ctx: &Ctx, volts: f64) -> (f64, f64) {
        match self.field {
            Field::Shunt { resistance, inductance, .. } | Field::Compound { resistance, inductance, .. } => {
                zoh(self.field_current, resistance.value() * self.copper(), inductance.value(), ctx.dt.value(), volts)
            }
            Field::Permanent | Field::Series { .. } => (0.0, 0.0),
        }
    }

    /// The flux at armature current `i` and shunt field current `i_f`, and its slopes in each.
    fn flux(&self, i: f64, i_f: f64) -> (f64, f64, f64) {
        match self.field {
            Field::Permanent => (1.0, 0.0, 0.0),
            Field::Series { saturation, .. } => {
                let (phi, slope) = saturation.flux(i);
                (phi, slope, 0.0)
            }
            Field::Shunt { saturation, .. } => {
                let (phi, slope) = saturation.flux(i_f);
                (phi, 0.0, slope)
            }
            Field::Compound { saturation, turns, .. } => {
                let (phi, slope) = saturation.flux(i_f + turns * i);
                (phi, slope * turns, slope)
            }
        }
    }

    /// The resistance (at 20 °C) and inductance in the armature's loop, its brushes' contact in the armature's.
    fn loop_of(&self) -> (f64, f64) {
        let (r, l) = match self.field {
            Field::Series { resistance, inductance, .. } => (resistance, inductance),
            Field::Compound { series, .. } => series,
            Field::Permanent | Field::Shunt { .. } => (Ohms::ZERO, Henries::ZERO),
        };
        (self.resistance.value() / self.wear.contact() + r.value(), self.inductance.value() + l.value())
    }

    /// The armature current at the step's end under armature voltage `va` with shunt field current `i_f`, and its
    /// slopes in `va` and in `i_f`.
    ///
    /// Where more current means less back-EMF (a differential field, or a series machine turned backwards) the step
    /// could have more than one answer, so there the flux is taken at the last step's armature current: the machine
    /// still runs away as its loop gain says, a step at a time.
    fn armature(&self, ctx: &Ctx, va: f64, i_f: f64) -> (f64, f64, f64) {
        if self.wear.contact() <= 0.0 {
            // Off its brushes, or open: a megohm of dust and film.
            return (va * OPEN, OPEN, 0.0);
        }
        let (r, l) = self.loop_of();
        let (i0, g) = zoh(self.current, r * self.copper(), l, ctx.dt.value(), 0.0);
        let (k, w) = (self.k.value(), self.rate);
        let (drop, knee) = self.brushes;
        let held = self.flux(self.current, i_f);
        let explicit = held.1 * w < 0.0;
        let solve_at = |i: f64| {
            let (phi, dphi, _) = if explicit { (held.0, 0.0, 0.0) } else { self.flux(i, i_f) };
            let t = kn_math::det::tanh(i / knee);
            let f = i - i0 - g * (va - drop * t - k * phi * w);
            let df = 1.0 + g * (drop * (1.0 - t * t) / knee + k * dphi * w);
            (f, kn_math::det::max(df, 1e-6))
        };
        let mut i = self.current;
        for _ in 0..60 {
            let (f, df) = solve_at(i);
            let step = f / df;
            i -= step;
            if step.abs() <= 1e-12 * (1.0 + i.abs()) {
                break;
            }
        }
        let (_, df) = solve_at(i);
        let shunt = if explicit { held.2 } else { self.flux(i, i_f).2 };
        (i, g / df, -g * k * shunt * w / df)
    }

    /// The armature and field currents at terminal potentials `v`.
    fn currents(&self, ctx: &Ctx, v: &[f64]) -> (f64, f64) {
        let (i_f, _) = self.field_at(ctx, at(v, 2) - at(v, 3));
        (self.armature(ctx, at(v, 0) - at(v, 1), i_f).0, i_f)
    }

    /// The armature current.
    #[must_use]
    pub const fn current(&self) -> Amps {
        Amps::new(self.current)
    }

    /// The field current (the armature's, for a series field; the shunt's, for a compound; zero with magnets).
    #[must_use]
    pub const fn field_current(&self) -> Amps {
        match self.field {
            Field::Series { .. } => Amps::new(self.current),
            Field::Shunt { .. } | Field::Compound { .. } => Amps::new(self.field_current),
            Field::Permanent => Amps::ZERO,
        }
    }

    /// The torque on its shaft, `k Φ i_a`.
    #[must_use]
    pub fn torque(&self) -> NewtonMeters {
        NewtonMeters::new(self.k.value() * self.flux(self.current, self.field_current).0 * self.current)
    }

    /// Its back-EMF.
    #[must_use]
    pub fn back_emf(&self) -> Volts {
        Volts::new(self.k.value() * self.flux(self.current, self.field_current).0 * self.rate)
    }

    /// Its shaft speed.
    #[must_use]
    pub const fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.rate)
    }
}

impl Element<f64> for DcMachine {
    fn terminals(&self) -> &[Node] {
        self.terminals.get(..self.count).unwrap_or(&[])
    }

    fn nonlinear(&self) -> bool {
        !matches!(self.field, Field::Permanent) || self.brushes.0 > 0.0
    }

    fn branches(&self) -> &[Branch] {
        // A shunt machine's armature current depends on its field's voltage: no branch structure.
        if self.count == 2 { &[Branch::Pair(0, 1)] } else { &[] }
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let n = self.count;
        let (i_f, gf) = self.field_at(ctx, at(v, 2) - at(v, 3));
        let (i, ga, gx) = self.armature(ctx, at(v, 0) - at(v, 1), i_f);
        let mut pair = |(p, q): (usize, usize), current: f64, rows: (usize, usize), g: f64, both: bool| {
            if both {
                add(flows, p, current);
                add(flows, q, -current);
            }
            add(jac, p * n + rows.0, g);
            add(jac, p * n + rows.1, -g);
            add(jac, q * n + rows.0, -g);
            add(jac, q * n + rows.1, g);
        };
        pair((0, 1), i, (0, 1), ga, true);
        if n == 4 {
            pair((2, 3), i_f, (2, 3), gf, true);
            pair((0, 1), 0.0, (2, 3), gx * gf, false);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        let (i, i_f) = self.currents(ctx, v);
        self.current = i;
        self.field_current = i_f;
        self.wear.step(i, self.rate, ctx.dt.value());
    }

    fn port(&self) -> Option<PortKind> {
        Some(PortKind::Rotary)
    }

    fn set_motion(&mut self, rate: f64, position: f64) {
        self.rate = rate;
        self.angle = position;
    }

    fn motion(&self) -> (f64, f64) {
        (self.rate, self.angle)
    }

    fn effort(&self, ctx: &Ctx, v: &[f64]) -> f64 {
        let (i, i_f) = self.currents(ctx, v);
        self.k.value() * self.flux(i, i_f).0 * i
    }
}
