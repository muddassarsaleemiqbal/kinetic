//! A manifold found again along its corrected normal, where parry's search direction was degenerate.

use kn_math::DVec3;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::ContactManifold;
use parry3d_f64::query::details::contact_manifold_pfm_pfm_shapes;
use parry3d_f64::shape::Shape as PShape;

/// The cosine below which a manifold's corrected normal is taken to differ from parry's found one: about 1°, parry's
/// own threshold for keeping a manifold's normal (`COS_1_DEGREES`). The search's tolerance tilts its direction by
/// microradians on a face (the round 14 review, risk 6), which [`super::face_normal`] puts right and which picks the
/// same features; a direction off by tens of degrees can pick others.
pub(super) const SAME_DIRECTION: f64 = 0.999_847_695_156_391_2;

/// The manifold `m` found again with its support features taken along `n` (a's axes, from a to b), where `n`, the
/// face's normal that [`super::face_normal`] put in place of parry's `found`, differs from it by more than about 1°;
/// else `None`, and `m` stands.
///
/// parry's polygonal-feature manifold takes each shape's feature along its distance search's direction, and at exactly
/// zero distance that direction is degenerate: a wheel lying on the ground was found along (−0.541, 0.644, 0.541) in
/// the ground's axes, and the wheel's feature taken along it was its end face, not its tread's lowest line. Its points
/// stood on the end's circle, 0.5 and 1 m above the ground, and read as round (`curvature`, `centre`) every one was the
/// tread's point at that end: the wheel stood on one edge of its tread (#107). The search started along `n` (parry's
/// `init_dir`, the manifold's normal) ends at once on it where the two shapes touch along it, and its features are the
/// ones that face `n`. Where it does not end on `n`, the first manifold stands.
pub(super) fn refound(
    m: &ContactManifold<(), ()>,
    (a, b): (&dyn PShape, &dyn PShape),
    pos12: &PPose,
    n: DVec3,
    found: DVec3,
    reach: f64,
) -> Option<ContactManifold<(), ()>> {
    if n.dot(found) >= SAME_DIRECTION {
        return None;
    }
    let (sub_a, sub_b) = (m.subshape_pos1().copied(), m.subshape_pos2().copied());
    let part_a = part(a, m.subshape1)?;
    let part_b = part(b, m.subshape2)?;
    let (into_a, into_b) = (sub_a.unwrap_or(PPose::IDENTITY), sub_b.unwrap_or(PPose::IDENTITY));
    let sub12 = into_a.inverse() * *pos12 * into_b;
    let along = into_a.rotation.inverse() * n;
    let mut again = ContactManifold::with_data(m.subshape1, m.subshape2, ());
    again.set_subshape_pos1(sub_a);
    again.set_subshape_pos2(sub_b);
    again.local_n1 = along;
    contact_manifold_pfm_pfm_shapes(&sub12, part_a, part_b, None, None, reach, &mut again);
    (again.local_n1.dot(along) >= SAME_DIRECTION && !again.points.is_empty()).then_some(again)
}

/// The part `index` of a collider: a compound's sub-shape, or the shape itself.
fn part(shape: &dyn PShape, index: u32) -> Option<&dyn PShape> {
    match shape.as_compound() {
        Some(c) => c.shapes().get(usize::try_from(index).ok()?).map(|(_, s)| s.as_ref()),
        None => Some(shape),
    }
}
