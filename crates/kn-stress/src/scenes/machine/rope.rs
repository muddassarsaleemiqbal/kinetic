//! Ropes: chains of short capsules joined by ball joints at their ends, laid along a path (straight runs and arcs
//! over sheaves), the first link on its drum's rim. A rope is an articulated chain in the same solver as the
//! machine (plan, section 5.1), touching its drum and sheaves through contacts.

use kn_math::DVec3;
use kn_physics::{BodyId, Compliance, JointKind, Material};
use kn_units::NewtonMeterSecondsPerRadian;

use crate::rig::{Rig, along, capsule};

/// The damping between a rope's links: its strands rubbing on each other as the rope bends and twists. A wire
/// rope's internal friction takes a few percent of its bending energy each cycle (Feyrer, *Wire Ropes*, 2nd ed.,
/// 2015, section 3.4); here it is set to damp a link's twist about its own axis, its least inertia `½ m r²`,
/// within a few milliseconds while barely touching the rope's slow swing. A ball joint
/// chain has no other resistance to twist, and a link touching a sheave was spun up by its friction.
fn strand_damping(radius: f64) -> Compliance {
    // 0.05 N·m·s/rad for the 20 mm hoist rope, in proportion to the link's twisting inertia (r⁴ for a given pitch).
    let scale = (radius / 0.02) * (radius / 0.02) * (radius / 0.02) * (radius / 0.02);
    Compliance { angular_damping: NewtonMeterSecondsPerRadian::new(0.05 * scale), ..Compliance::default() }
}

/// A rope's links and its last link's free end.
pub(super) struct Rope {
    /// Its links, drum end first.
    pub(super) links: Vec<BodyId>,
    /// The last link's free end, world.
    pub(super) end: DVec3,
}

/// `count + 1` points every `pitch` metres of arc length along the polyline `path`, the first at its start; past
/// the path's end they carry on straight down.
pub(super) fn walk(path: &[DVec3], pitch: f64, count: usize) -> Vec<DVec3> {
    let mut out = Vec::with_capacity(count + 1);
    let mut segments = path.windows(2).filter_map(|w| match w {
        &[a, b] => Some((a, b)),
        _ => None,
    });
    let mut current = segments.next();
    // How far along the current segment the next point lies.
    let mut along_segment = 0.0;
    let mut last = path.first().copied().unwrap_or(DVec3::ZERO);
    for _ in 0..=count {
        loop {
            let Some((a, b)) = current else {
                // Off the end: straight down from the last point.
                if !out.is_empty() {
                    last -= DVec3::Y * pitch;
                }
                break;
            };
            let len = (b - a).length();
            if along_segment <= len {
                last = a + (b - a).normalize_or(DVec3::NEG_Y) * along_segment;
                along_segment += pitch;
                break;
            }
            along_segment -= len;
            current = segments.next();
            if current.is_none() {
                last = b;
                along_segment = 0.0;
            }
        }
        out.push(last);
    }
    out
}

/// An arc of `radius` about `centre` in the plane normal to z, from angle `from` to `to` (rad), as points.
pub(super) fn arc(centre: DVec3, radius: f64, from: f64, to: f64) -> Vec<DVec3> {
    let n = 24_u32;
    (0..=n)
        .map(|i| {
            let a = from + (to - from) * f64::from(i) / f64::from(n);
            centre + DVec3::new(libm::cos(a), libm::sin(a), 0.0) * radius
        })
        .collect()
}

/// A rope of `count` links of `pitch` and `radius` along `path`, its first link ball-jointed to `drum` at the
/// path's start.
pub(super) fn lay(
    rig: &mut Rig<'_>,
    drum: BodyId,
    path: &[DVec3],
    (count, pitch, radius): (usize, f64, f64),
) -> Option<Rope> {
    let points = walk(path, pitch, count);
    let mut links = Vec::with_capacity(count);
    let mut prev = drum;
    for pair in points.windows(2) {
        let (&[a, b], true) = (pair, links.len() < count) else { break };
        let link = rig.loose(capsule(radius, pitch - 2.0 * radius), Material::STEEL, (a + b) * 0.5, along(b - a))?;
        let desc = rig.desc(JointKind::Ball, prev, link, a, b - a)?.with_compliance(strand_damping(radius));
        rig.add(prev, link, &desc)?;
        links.push(link);
        prev = link;
    }
    let end = points.get(links.len()).copied()?;
    Some(Rope { links, end })
}

/// The outer tangent over the tops of two circles in the plane normal to z (centres `a`, `b`, radii `ra`, `rb`):
/// the tangent points on each and the normal's angle.
pub(super) fn over_tops(a: DVec3, ra: f64, b: DVec3, rb: f64) -> (DVec3, DVec3, f64) {
    let gap = b - a;
    let d = gap.length();
    let u = gap / d;
    let up = DVec3::new(-u.y, u.x, 0.0);
    let c = (ra - rb) / d;
    let s = libm::sqrt(kn_math::det::max(1.0 - c * c, 0.0));
    let n = u * c + up * s;
    (a + n * ra, b + n * rb, libm::atan2(n.y, n.x))
}
