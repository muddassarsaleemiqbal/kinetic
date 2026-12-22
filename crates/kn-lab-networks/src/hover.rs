//! Point and read: the part, cable, hose or gauge under the pointer, and its values from the solver beside it.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::tip::{Pointer, hit_shape, hit_sphere};

use super::bench::Lab;

/// Finds what is under the pointer and shows its reading.
pub(super) fn read(lab: Res<Lab>, mut pointer: Pointer) {
    let hit = pointer.ray().and_then(|ray| pick(&lab, ray));
    let reading = hit.and_then(|(bench, probe)| Some(lab.benches.get(bench)?.bench.read(&lab.world, probe)));
    pointer.say(reading);
}

/// The nearest probe the ray meets: (bench, probe).
fn pick(lab: &Lab, (origin, dir): (DVec3, DVec3)) -> Option<(usize, u16)> {
    let mut best: Option<(f64, usize, u16)> = None;
    let mut offer = |t: Option<f64>, bench: usize, probe: u16| {
        if let Some(t) = t
            && t > 0.0
            && best.is_none_or(|(bt, _, _)| t < bt)
        {
            best = Some((t, bench, probe));
        }
    };
    for (n, b) in lab.benches.iter().enumerate() {
        for p in &b.props {
            let Some(probe) = p.probe else { continue };
            let pose = match p.body.and_then(|body| lab.world.pose(body)) {
                Some(body) => body.compose(&p.pose),
                None => p.pose,
            };
            offer(hit_shape((origin, dir), p.shape, pose.position, pose.rotation), n, probe);
        }
        for g in &b.gauges {
            offer(hit_sphere((origin, dir), g.at, g.radius), n, g.probe);
        }
        for w in &b.wires {
            let mut path = w.path.clone();
            for &(i, body, local) in &w.riders {
                if let (Some(p), Some(pose)) = (path.get_mut(i), lab.world.pose(body)) {
                    *p = pose.transform_point(local);
                }
            }
            let line = kn_flowview::tube::curve(&path);
            for pair in line.windows(2) {
                if let [a, c] = pair {
                    offer(hit_segment(origin, dir, *a, *c, w.radius + 0.008), n, w.probe);
                }
            }
        }
    }
    best.map(|(_, b, p)| (b, p))
}

/// Where a ray passes within `r` of a segment: the distance along the ray at its closest approach.
fn hit_segment(origin: DVec3, dir: DVec3, a: DVec3, b: DVec3, r: f64) -> Option<f64> {
    let u = b - a;
    let w = origin - a;
    let (uu, ud, uw, dw) = (u.dot(u), u.dot(dir), u.dot(w), dir.dot(w));
    let denom = uu - ud * ud;
    if uu < 1e-12 || denom.abs() < 1e-12 {
        return None;
    }
    let s = ((uw - ud * dw) / denom).clamp(0.0, 1.0);
    let t = (s * ud - dw).max(0.0);
    let gap = (origin + dir * t - (a + u * s)).length();
    (gap <= r).then_some(t)
}
