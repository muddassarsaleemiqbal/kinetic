//! A hand onto a grip (`person-motion-interaction.md` §2.2): the arm's closed-form solution, and past its reach a lean
//! of the torso.
//!
//! The arm is solved in the torso's frame from its shoulder (`kn-person-motion`'s seven-joint limb). A grip up to
//! 0.28 m past the arm's reach is reached by leaning and twisting the torso about the lumbar joint: a damped
//! least-squares step on the lumbar's rotation (Buss, *Introduction to inverse kinematics with Jacobian transpose,
//! pseudoinverse and damped least squares methods*, 2004; `λ = 0.08`) brings the shoulder toward the grip until the arm
//! reaches it, within the lumbar's range of motion and, belted, the belt's slack. Beyond that the grip is refused
//! ("Out of reach: lean closer or unbuckle"). Whether something stands between, a wall or the vehicle, only the world
//! knows: `kn-couple-person`'s `hands.rs` asks it of each reach.

use kn_math::{DMat3, DQuat, DVec3, det, rotation_vector};
use kn_person_body::Joint;
use kn_person_body::limits::range;
use kn_person_body::skeleton::Side;
use kn_person_motion::limb::{Angles, Limb, LimbPose, Refusal, Target};
use kn_units::{Meters, Radians};

/// How far past the arm's reach the torso leans for a grip, m (§2.2's 0.28 m).
pub const LEAN_REACH: f64 = 0.28;
/// The damping (§2.2's `λ = 0.08`, Buss 2004).
const LAMBDA: f64 = 0.08;
/// The damped least-squares steps (§2.2 gives 2; estimate, `docs/decisions.md` §419, §422: 12, a grip low and across
/// needing the shoulder brought down, which a turn about the lumbar does only slowly).
const ITERATIONS: u32 = 12;
/// How far inside its reach the arm is aimed after a lean, as a share (estimate, §419).
const INSIDE: f64 = 0.995;

/// The torso the arm reaches from, world.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Torso {
    /// The torso's rotation from standing upright facing +x.
    pub rotation: DQuat,
    /// The lumbar joint the torso leans about.
    pub lumbar: DVec3,
    /// The shoulder joint of the reaching arm.
    pub shoulder: DVec3,
}

/// A grip, world: where the palm's grip point goes, and the hand's rotation from hanging at rest with the body
/// upright facing +x.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Grip {
    /// The grip point.
    pub point: DVec3,
    /// The hand's rotation.
    pub hand: DQuat,
}

/// A grip reached.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reached {
    /// The lean added at the lumbar joint, world (identity when the arm alone reaches).
    pub lean: DQuat,
    /// The arm's solution in the leaned torso's frame.
    pub arm: LimbPose,
}

/// Reaches `grip` with the `side` arm `arm` from `torso`, leaning the torso no more than `most_lean` rad (a belt's
/// slack; π unbelted) past what the lumbar's range allows.
///
/// # Errors
///
/// The grip out of reach even leaning, too near, or past the arm's ranges.
pub fn reach(arm: &Limb, side: Side, torso: &Torso, grip: &Grip, most_lean: Radians) -> Result<Reached, Refusal> {
    let solve = |rotation: DQuat, shoulder: DVec3| {
        let inv = rotation.inverse();
        arm.solve(side, &Target { tip: inv * (grip.point - shoulder), rotation: inv * grip.hand })
    };
    match solve(torso.rotation, torso.shoulder) {
        Ok(pose) => return Ok(Reached { lean: DQuat::IDENTITY, arm: pose }),
        Err(Refusal::OutOfReach { distance, reach }) if distance.value() - reach.value() <= LEAN_REACH => {}
        Err(e) => return Err(e),
    }
    // The wrist's place does not move with the lean: lean until the shoulder is within the arm's reach of it.
    let wrist = grip.point - grip.hand * arm.tip_of(side);
    let goal = INSIDE * arm.reach();
    let mut lean = DQuat::IDENTITY;
    for _ in 0..ITERATIONS {
        let r = lean * (torso.shoulder - torso.lumbar);
        let s = torso.lumbar + r;
        let d = wrist - s;
        let far = d.length();
        if far <= goal {
            break;
        }
        let e = d * ((far - goal) / far);
        // `∂s/∂ω = −[r]×`; the damped least-squares step `Δω = Jᵀ (J Jᵀ + λ² I)⁻¹ e`.
        let j = DMat3::from_cols(DVec3::new(0.0, -r.z, r.y), DVec3::new(r.z, 0.0, -r.x), DVec3::new(-r.y, r.x, 0.0));
        let jjt = j * j.transpose() + DMat3::from_diagonal(DVec3::splat(LAMBDA * LAMBDA));
        let step = j.transpose() * (jjt.inverse() * e);
        lean = clamp_lean(DQuat::from_scaled_axis(step) * lean, torso.rotation, most_lean);
    }
    let rotation = lean * torso.rotation;
    let shoulder = torso.lumbar + lean * (torso.shoulder - torso.lumbar);
    solve(rotation, shoulder).map(|pose| Reached { lean, arm: pose })
}

/// `lean` held within the lumbar's range from the torso's own rotation `torso`, and within `most` rad in all.
fn clamp_lean(lean: DQuat, torso: DQuat, most: Radians) -> DQuat {
    let r = range(Joint::Lumbar);
    // The lumbar's angles as the spine's: flexion forward about the medio-lateral axis, read in the torso's frame.
    let local = torso.inverse() * lean * torso;
    let a = Angles::of(local);
    let clamped = Angles {
        flexion: Radians::new(-det::clamp(-a.flexion.value(), r.flexion[0].value(), r.flexion[1].value())),
        abduction: Radians::new(det::clamp(a.abduction.value(), r.abduction[0].value(), r.abduction[1].value())),
        twist: Radians::new(det::clamp(a.twist.value(), r.twist[0].value(), r.twist[1].value())),
    };
    let held = torso * clamped.rotation() * torso.inverse();
    let v = rotation_vector(held);
    let angle = v.length();
    if angle > most.value() && angle > 0.0 { DQuat::from_scaled_axis(v * (most.value() / angle)) } else { held }
}

/// How far a grip at `point` stands from the arm's reach from `torso`'s shoulder, m (negative within).
#[must_use]
pub fn beyond(arm: &Limb, side: Side, torso: &Torso, grip: &Grip) -> Meters {
    let wrist = grip.point - grip.hand * arm.tip_of(side);
    Meters::new((wrist - torso.shoulder).length() - arm.reach())
}

#[cfg(test)]
mod tests;
