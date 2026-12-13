//! A ratio coupling's row: `Σ cₖ q̇ₖ = 0` over its joints' free motions, its drift `Σ cₖ qₖ − rest` held.

use kn_math::DVec3;

use super::{Joint, Rows};
use crate::body::Body;
use crate::model::{Kind, Settings};

/// Fills a coupling's one row: its terms are (joint, ratio).
pub(crate) fn coupling_rows(
    terms: &[(usize, f64)],
    rest: f64,
    joints: &[Joint],
    bodies: &[Body],
    s: &Settings,
    rows: &mut Rows,
) {
    let mut g = -rest;
    for &(ji, c) in terms {
        let Some(j) = joints.get(ji) else { continue };
        let (Some(a), Some(b)) = (bodies.get(j.a), bodies.get(j.b)) else { continue };
        let fa = a.q * j.fa;
        let axis = fa * DVec3::X;
        g += c * j.q;
        match j.kind {
            Kind::Hinge => {
                rows.add(0, j.b, DVec3::ZERO, axis * c);
                rows.add(0, j.a, DVec3::ZERO, -axis * c);
            }
            Kind::Slider => {
                let pb = b.x + b.q * j.ab;
                rows.add(0, j.b, axis * c, (pb - b.x).cross(axis) * c);
                rows.add(0, j.a, -axis * c, -(pb - a.x).cross(axis) * c);
            }
            Kind::Ball | Kind::Fixed => {}
        }
    }
    rows.spook(0, g, s.compliance, s.relax * s.step, s.step, bodies);
}
