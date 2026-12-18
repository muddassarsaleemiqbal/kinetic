//! Push recovery on the reduced sagittal model (PER-02 (a)–(d)): a pendulum over its stance foot, the ankle and hip
//! strategies, and capture steps of the stance's reaction, swing and longest length.
//!
//! A push at the pelvis changes the centre of mass's velocity by `Δv` at once. While the capture point can be held
//! within the foot's reach plus the hip's margin, the ankle (and the hip's flywheel, once) bring it back. When it
//! cannot, a step lifts after the reaction and lands where the capture point will be at touchdown (Koolen et al.
//! 2012), clamped to the longest step. The person falls when the capture point stays more than 0.75 m past the
//! nearest foot for 80 ms (§4.1), or after four steps.

use kn_math::{DVec3, det};
use kn_units::{MetersPerSecond, Seconds};

use super::{G, Pendulum, Stance, capture_step};

/// The step of the reduced model, s: the world's 240 Hz.
const DT: f64 = 1.0 / 240.0;
/// The capture-point tracking gain `k_ξ` (§2.1's 1.8–2.5).
const GAIN: f64 = 2.0;
/// The capture-point escape that makes a fall, m (§4.1).
const ESCAPE: f64 = 0.75;
/// How long the escape must last, in steps: 80 ms at 240 Hz (§4.1).
const ESCAPE_STEPS: u32 = 20;
/// The most steps before the person is counted fallen.
const MOST_STEPS: u32 = 4;
/// How long the model runs, in steps: 5 s.
const RUN: u32 = 1200;

/// How a push ended.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PushOutcome {
    /// The capture steps taken.
    pub steps: u32,
    /// Whether the person fell.
    pub fell: bool,
    /// The largest distance between a step's landing and the capture point at its touchdown, m.
    pub landing_error: f64,
    /// Whether the hip strategy was used.
    pub hip: bool,
    /// When the person stood still again, if they did.
    pub settled: Option<Seconds>,
}

/// A step in flight.
#[derive(Clone, Copy)]
struct Swing {
    lift: u32,
    land: u32,
    target: f64,
}

/// Recovers `stance` from a sudden forward change of velocity `dv`.
#[must_use]
pub fn push_recovery(stance: &Stance, dv: MetersPerSecond) -> PushOutcome {
    let omega = stance.omega();
    let (ahead, behind) = (stance.foot.ahead.value(), stance.foot.behind.value());
    let lead = stance.lead.value();
    let mut p = Pendulum { x: DVec3::new(lead, 0.0, 0.0), v: DVec3::new(dv.value(), 0.0, 0.0), omega };
    let reaction = steps_of(stance.reaction);
    let swing_steps = steps_of(stance.swing);
    let hip_u = stance.hip_torque.value() / (stance.mass.value() * G);
    let hip_t1 = if stance.hip_torque.value() > 0.0 {
        steps_of(Seconds::new(det::sqrt(stance.hip_angle.value() * stance.trunk_inertia / stance.hip_torque.value())))
    } else {
        0
    };
    let (mut ankle, mut out) =
        (0.0, PushOutcome { steps: 0, fell: false, landing_error: 0.0, hip: false, settled: None });
    let (mut hip_from, mut hip_spent, mut swing) = (None::<u32>, false, None::<Swing>);
    let (mut escaped, mut still) = (0_u32, 0_u32);
    for n in 0..RUN {
        let xi = p.capture_point().x;
        let toe = ankle + ahead;
        if hip_from.is_none() && !hip_spent && swing.is_none() && xi > toe {
            hip_from = Some(n);
            out.hip = true;
        }
        // The hip's flywheel: the pivot pushed ahead, then back, once.
        let u = hip_from.filter(|_| swing.is_none()).map_or(0.0, |h| match n.saturating_sub(h) {
            k if k < hip_t1 => hip_u,
            k if k < 2 * hip_t1 => -hip_u,
            _ => 0.0,
        });
        // Once its push is spent, the flywheel's margin is used up.
        let spent = hip_spent || hip_from.is_some_and(|h| n.saturating_sub(h) >= hip_t1);
        let margin = if spent { 0.0 } else { stance.hip_margin() };
        if swing.is_none() && xi > toe + margin + 1e-9 {
            swing = Some(Swing { lift: n + reaction, land: n + reaction + swing_steps, target: 0.0 });
            // A step is taken instead: the trunk is not swung.
            hip_from = None;
            hip_spent = true;
        }
        let reference = ankle + lead;
        let cop = if swing.is_some() { toe } else { det::clamp(xi + GAIN * (xi - reference), ankle - behind, toe) };
        if let Some(s) = swing.as_mut().filter(|s| n == s.lift) {
            let remaining = Seconds::new(f64::from(s.land - s.lift) * DT);
            let at = capture_step(DVec3::new(xi, 0.0, 0.0), DVec3::new(cop, 0.0, 0.0), omega, remaining, DVec3::ZERO);
            s.target = det::min(at.x, ankle + stance.longest_step.value());
        }
        p.advance(DVec3::new(cop + u, 0.0, 0.0), Seconds::new(DT));
        if let Some(s) = swing.filter(|s| n + 1 == s.land) {
            out.landing_error = det::max(out.landing_error, (p.capture_point().x - s.target).abs());
            ankle = s.target;
            out.steps += 1;
            swing = None;
            hip_spent |= hip_from.is_none();
        }
        let past = p.capture_point().x - (ankle + ahead);
        escaped = if past > ESCAPE { escaped + 1 } else { 0 };
        if escaped >= ESCAPE_STEPS || out.steps > MOST_STEPS {
            out.fell = true;
            return out;
        }
        still = if p.v.x.abs() < 0.02 && swing.is_none() { still + 1 } else { 0 };
        if still == 120 && out.settled.is_none() {
            out.settled = Some(Seconds::new(f64::from(n + 1 - 120) * DT));
        }
    }
    out.fell = out.settled.is_none();
    out
}

/// A duration in whole steps of the model, rounded.
fn steps_of(t: Seconds) -> u32 {
    let n = det::max(t.value() / DT, 0.0) + 0.5;
    let mut k = 0_u32;
    while f64::from(k) + 1.0 <= n && k < u32::MAX {
        k += 1;
    }
    k
}
