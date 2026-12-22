//! What a linkage's springs, dampers and stops give at its hubs, by virtual work: a joint's torque times its turn for
//! each metre a hub travels (Gillespie, *Fundamentals of Vehicle Dynamics*, SAE 1992, chapter 5: the motion ratio).

use kn_math::DVec3;
use kn_physics::{JointKind, Pose};

use super::{Frames, Linkage, Pin, Twist};

/// A joint's own coordinate and its limits, if it has one: a hinge's angle, a slider's travel.
fn coordinate(pin: &Pin, f: &Frames) -> Option<(f64, Option<[f64; 2]>)> {
    let x = f.parent.rotation * DVec3::X;
    match pin.desc.kind {
        JointKind::Hinge { limits } => {
            let turned = f.parent.rotation.inverse() * f.child.rotation;
            Some((kn_math::angle_about(turned, DVec3::X), limits.map(|l| l.map(kn_units::Radians::value))))
        }
        JointKind::Pin { .. } => {
            Some((kn_math::angle_about(f.parent.rotation.inverse() * f.child.rotation, DVec3::X), None))
        }
        JointKind::Slider { limits } => {
            let q = (f.child.position - f.parent.position).dot(x);
            Some((q, limits.map(|l| l.map(kn_units::Meters::value))))
        }
        JointKind::Fixed | JointKind::Ball | JointKind::Socket { .. } | JointKind::Bushing(_) => None,
    }
}

/// The torque (or force, as `carry`) a joint's springs hold it with, and its damping as what multiplies its rate,
/// along the vehicle's axes.
fn springs(pin: &Pin, f: &Frames) -> (Twist, impl Fn(Twist) -> Twist) {
    let c = pin.desc.compliance;
    let axes = f.parent.rotation;
    let x = axes * DVec3::X;
    let turned = kn_math::rotation_vector(axes.inverse() * f.child.rotation);
    let along = move |k: DVec3, v: DVec3| axes * (k * (axes.inverse() * v));
    let (stiff, turn_damp, carry_damp) = match pin.desc.kind {
        JointKind::Fixed | JointKind::Pin { .. } | JointKind::Socket { .. } => {
            (Twist::default(), DVec3::ZERO, DVec3::ZERO)
        }
        JointKind::Hinge { .. } => {
            let q = kn_math::angle_about(axes.inverse() * f.child.rotation, DVec3::X);
            let turn = x * (-c.angular_stiffness.value() * q);
            (Twist { turn, carry: DVec3::ZERO }, DVec3::X * c.angular_damping.value(), DVec3::ZERO)
        }
        JointKind::Slider { .. } => {
            let q = (f.child.position - f.parent.position).dot(x);
            let carry = x * (-c.linear_stiffness.value() * q);
            (Twist { turn: DVec3::ZERO, carry }, DVec3::ZERO, DVec3::X * c.linear_damping.value())
        }
        JointKind::Ball => {
            let turn = axes * turned * -c.angular_stiffness.value();
            (Twist { turn, carry: DVec3::ZERO }, DVec3::splat(c.angular_damping.value()), DVec3::ZERO)
        }
        // Its rubber turning; its give along its axes is left out (`Linkage::pin_rows`).
        JointKind::Bushing(b) => {
            let k = DVec3::from_array(b.angular.map(kn_units::NewtonMetersPerRadian::value));
            let d = DVec3::from_array(b.angular_damping.map(kn_units::NewtonMeterSecondsPerRadian::value));
            (Twist { turn: -(axes * (k * turned)), carry: DVec3::ZERO }, d, DVec3::ZERO)
        }
    };
    (stiff, move |v: Twist| Twist { turn: along(turn_damp, v.turn), carry: along(carry_damp, v.carry) })
}

impl Linkage {
    /// The force its springs push each hub along its travel with, the parts at `poses` and moving by `motions`
    /// ([`Linkage::motions`]), N.
    pub(crate) fn push(&self, poses: &[Pose], motions: &[Vec<Twist>]) -> Vec<f64> {
        let mut out = vec![0.0; motions.len()];
        for pin in &self.pins {
            let f = Frames::of(pin, poses);
            let (push, _) = springs(pin, &f);
            for (sum, v) in out.iter_mut().zip(motions) {
                *sum += push.dot(f.past(pin, v));
            }
        }
        out
    }

    /// Its dampers' coefficient between each two hubs, N·s/m, row by row.
    pub(crate) fn damping(&self, poses: &[Pose], motions: &[Vec<Twist>]) -> Vec<Vec<f64>> {
        let mut out = vec![vec![0.0; motions.len()]; motions.len()];
        for pin in &self.pins {
            let f = Frames::of(pin, poses);
            let (_, damp) = springs(pin, &f);
            for (row, a) in out.iter_mut().zip(motions) {
                let held = damp(f.past(pin, a));
                for (sum, b) in row.iter_mut().zip(motions) {
                    *sum += held.dot(f.past(pin, b));
                }
            }
        }
        out
    }

    /// Whether every joint is within its limits with the parts at `poses`.
    pub(crate) fn within(&self, poses: &[Pose]) -> bool {
        self.pins.iter().all(|pin| match coordinate(pin, &Frames::of(pin, poses)) {
            Some((q, Some([lo, hi]))) => (lo..=hi).contains(&q),
            _ => true,
        })
    }
}
