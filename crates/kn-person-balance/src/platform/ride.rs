//! Riding a moving support on the reduced model (PER-03): the sagittal pendulum in the support's frame, with the
//! gated feed-forward, the ankle and capture steps, and the boots' friction demand.
//!
//! Along the support's acceleration `a(t)`, the centre of mass relative to the support moves as
//! `ẍ = ω² (x − p) − a`, so its capture point as `ξ̇ = ω (ξ − p) − a / ω`. The controller asks for
//! `p = ξ − a_ff / ω² − ξ̇* / ω + k_ξ (ξ − ξ*)`, `ξ* = x_rest + a_ff / ω²` (the lean into `a_ff` over the resting
//! centre of pressure), clamped to the reach. When even the centre of
//! pressure that holds the capture point still, `ξ − a_ff / ω²`, lies past the reach plus the hip's margin, it steps,
//! landing where the capture point's equilibrium will stand.
//! The friction asked of the boots is `|a + ẍ| / g`.

use kn_math::{DVec3, det};
use kn_units::{Meters, Radians, Seconds};

use super::{Gate, slips};
use crate::lipm::{G, Stance};

/// The model's step, s: 240 Hz.
const DT: f64 = 1.0 / 240.0;
/// The capture-point tracking gain.
const GAIN: f64 = 2.0;
/// The capture-point escape that makes a fall, m, and its duration in steps (§4.1).
const ESCAPE: f64 = 0.75;
const ESCAPE_STEPS: u32 = 20;
/// The share of the sole's half-width the centre of pressure reaches sideways: estimate, as along it.
const SIDE_REACH: f64 = 0.80;

/// How the person stands on the support, along its acceleration.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Facing {
    /// Facing the acceleration, feet together: the sole's reach, heel to toe.
    Forward,
    /// Side-on, feet `stance` apart along the acceleration (ankle to ankle).
    SideOn {
        /// The ankles' spacing.
        stance: Meters,
    },
}

/// How a ride went.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RideOutcome {
    /// The capture steps taken.
    pub steps: u32,
    /// Whether the person fell.
    pub fell: bool,
    /// Whether the boots' friction demand ever passed the friction available.
    pub slipped: bool,
    /// The largest friction coefficient the boots were asked for.
    pub peak_demand: f64,
    /// The body's lean at the end, centre of pressure to centre of mass, from vertical.
    pub lean: Radians,
    /// The largest change of the centre of mass's velocity over the ground, m/s.
    pub peak_ground_dv: f64,
}

/// A step in flight: lift-off and touchdown, in model steps, and how far the stance moves.
#[derive(Clone, Copy)]
struct Step {
    lift: u64,
    land: u64,
    shift: f64,
}

/// Rides `stance` on a support whose acceleration along the facing axis is `accel(t)` for `duration`, with boots of
/// friction coefficient `mu`.
#[must_use]
pub fn ride(stance: &Stance, facing: Facing, mu: f64, accel: impl Fn(f64) -> f64, duration: Seconds) -> RideOutcome {
    let omega = stance.omega();
    let w2 = omega * omega;
    let (mut lo, mut hi, mut rest) = reach(stance, facing);
    let (mut x, mut v, mut deck_v) = (rest, 0.0, 0.0);
    let mut gate = Gate::default();
    let mut out = RideOutcome {
        steps: 0,
        fell: false,
        slipped: false,
        peak_demand: 0.0,
        lean: Radians::new(0.0),
        peak_ground_dv: 0.0,
    };
    let (reaction, swing) = (whole_steps(stance.reaction.value()), whole_steps(stance.swing.value()));
    let longest = stance.longest_step.value();
    let (mut step, mut escaped, mut p_last, mut last_star) = (None::<Step>, 0_u32, rest, None::<f64>);
    let total = whole_steps(duration.value());
    for n in 0..total {
        let t = f64::from(u32::try_from(n).unwrap_or(u32::MAX)) * DT;
        let a = accel(t);
        let a_ff = gate.push(n, DVec3::new(a, 0.0, 0.0), Seconds::new(DT)).x;
        let xi = x + v / omega;
        // Lean into the feed-forward over the resting centre of pressure; §2.1's law with the lean's own rate.
        let x_star = rest + a_ff / w2;
        let x_star_rate = last_star.map_or(0.0, |l| (x_star - l) / DT);
        last_star = Some(x_star);
        let raw = xi - a_ff / w2 - x_star_rate / omega + GAIN * (xi - x_star);
        // A step when even the centre of pressure that would hold the capture point still is out of reach.
        let hold = xi - a_ff / w2;
        let margin = stance.hip_margin();
        if step.is_none() && (hold > hi + margin || hold < lo - margin) {
            step = Some(Step { lift: n + reaction, land: n + reaction + swing, shift: 0.0 });
        }
        let p = match step {
            Some(st) if n >= st.lift => {
                if raw > hi {
                    hi
                } else {
                    lo
                }
            }
            _ => det::clamp(raw, lo, hi),
        };
        if let Some(st) = step.as_mut().filter(|st| st.lift == n) {
            // Land where the capture point's equilibrium will stand: a_ff / ω² behind it.
            let eq = p + a / w2;
            let end = eq + (xi - eq) * det::exp(omega * f64::from(u32::try_from(swing).unwrap_or(0)) * DT);
            st.shift = det::clamp(end - a_ff / w2 - rest, -longest, longest);
        }
        // The pendulum, one exact step about p with a held.
        let eq = p + a / w2;
        let wt = omega * DT;
        let (c, sh) = (0.5 * (det::exp(wt) + det::exp(-wt)), 0.5 * (det::exp(wt) - det::exp(-wt)));
        let (x1, v1) = (eq + (x - eq) * c + v / omega * sh, (x - eq) * omega * sh + v * c);
        let rel_accel = (v1 - v) / DT;
        deck_v += a * DT;
        (x, v) = (x1, v1);
        out.peak_demand = det::max(out.peak_demand, (a + rel_accel).abs() / G);
        out.slipped |= slips(mu, a + rel_accel, G);
        out.peak_ground_dv = det::max(out.peak_ground_dv, (v + deck_v).abs());
        if let Some(st) = step.filter(|st| n + 1 == st.land) {
            lo += st.shift;
            hi += st.shift;
            rest += st.shift;
            out.steps += 1;
            step = None;
        }
        let xi = x + v / omega;
        let past = det::max(xi - hi, lo - xi);
        escaped = if past > ESCAPE { escaped + 1 } else { 0 };
        if escaped >= ESCAPE_STEPS {
            out.fell = true;
            break;
        }
        p_last = p;
    }
    out.lean = Radians::new(det::atan2(x - p_last, stance.height.value()));
    out
}

/// A duration in whole model steps, rounded down.
fn whole_steps(t: f64) -> u64 {
    let n = det::max(t / DT + 1e-9, 0.0);
    let mut k = 0_u64;
    while f64::from(u32::try_from(k + 1).unwrap_or(u32::MAX)) <= n && k < 1 << 30 {
        k += 1;
    }
    k
}

/// The centre of pressure's reach along the axis and the centre of mass's resting place.
fn reach(stance: &Stance, facing: Facing) -> (f64, f64, f64) {
    match facing {
        Facing::Forward => (-stance.foot.behind.value(), stance.foot.ahead.value(), stance.lead.value()),
        Facing::SideOn { stance: w } => {
            let half = 0.5 * w.value() + SIDE_REACH * 0.5 * stance.sole_width.value();
            (-half, half, 0.0)
        }
    }
}
