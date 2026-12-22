//! A pair's points where a side has a dented face ([`kn_geom::Skin`]): the search meets each column on its own, and
//! this puts the columns' points together as one surface's.
//!
//! Each column's normal is made the skin's ([`Skin::outward`]), its points moved onto the triangle where the search went
//! into a side inside the box, and the points the triangle does not hold left to the column that does. Then the
//! points of every column on one plane are kept as one face's are ([`super::pruned`]): a box on the undented part of a
//! panel stands on the same corners as on a box.

use kn_body::{BodyEntry, Pose};
use kn_math::DVec3;
use parry3d_f64::query::ContactManifold;

use super::{Side, known, pruned, sub_feature};

/// How near two points are one, or a point a line, m: a seam cuts one side's edge into points this near one another by
/// rounding alone.
pub(super) const SAME: f64 = 1e-6;
/// How near two unit normals are one.
pub(super) const SAME_NORMAL: f64 = 1e-9;
/// The cosine within which the other side's flat face is what the contact lies along: 8°, as [`flat`] takes a
/// cylinder's end.
const ALONG: f64 = 0.99;

/// One point found: on each body, in its own axes, and its features.
#[derive(Clone, Copy, Debug)]
pub(super) struct Met {
    pub local_a: DVec3,
    pub local_b: DVec3,
    pub features: (u32, u32),
    pub known: bool,
    /// The bodies' separation there.
    pub dist: f64,
}

impl Met {
    /// The points of one manifold, in the bodies' axes.
    pub(super) fn all(m: &ContactManifold<(), ()>) -> Vec<Self> {
        let (into_a, into_b) = (m.subshape_pos1().copied(), m.subshape_pos2().copied());
        let points = m.points.iter().map(|p| Self {
            local_a: into_a.map_or(p.local_p1, |s| s.transform_point(p.local_p1)),
            local_b: into_b.map_or(p.local_p2, |s| s.transform_point(p.local_p2)),
            features: (sub_feature(p.fid1.0, m.subshape1), sub_feature(p.fid2.0, m.subshape2)),
            known: known(p.fid1.0, p.fid2.0),
            dist: p.dist,
        });
        points.collect()
    }
}

/// The points on one plane, and its normal in a's axes from a to b.
pub(super) struct Face<'a> {
    /// The shape each body touches with there.
    pub sides: (Side<'a>, Side<'a>),
    pub normal: DVec3,
    pub met: Vec<Met>,
}

/// The faces a pair touches on, from its manifolds; `relative` is b's pose in a's axes.
pub(super) fn faces<'a>(
    manifolds: &[ContactManifold<(), ()>],
    (a, b): (&'a BodyEntry, &'a BodyEntry),
    relative: Pose,
) -> Vec<Face<'a>> {
    let mut faces: Vec<Face<'_>> = Vec::new();
    for m in manifolds {
        let found = m.subshape_pos1().map_or(m.local_n1, |s| s.transform_vector(m.local_n1));
        let mut met = Met::all(m);
        let normal = settled((m.subshape1, m.subshape2), (a, b), relative, found, &mut met);
        let level = |f: &Face<'_>| {
            let offset = met.first().zip(f.met.first()).map_or(0.0, |(p, q)| (p.local_a - q.local_a).dot(normal));
            (f.normal - normal).length() < SAME_NORMAL && offset.abs() < SAME
        };
        match faces.iter_mut().find(|f| level(f)) {
            Some(f) => {
                for p in met {
                    if !f.met.iter().any(|q| p.local_a.distance_squared(q.local_a) < SAME * SAME) {
                        f.met.push(p);
                    }
                }
            }
            None if met.is_empty() => {}
            None => faces.push(Face { sides: (Side::of(a, m.subshape1), Side::of(b, m.subshape2)), normal, met }),
        }
    }
    for f in &mut faces {
        thin(f);
    }
    faces
}

/// The skin's normal for one column's manifold (a's axes) in place of the search's `found`, its points moved to where
/// the triangle has them.
fn settled(
    (ka, kb): (u32, u32),
    (a, b): (&BodyEntry, &BodyEntry),
    relative: Pose,
    found: DVec3,
    met: &mut Vec<Met>,
) -> DVec3 {
    let (turn, back) = (relative.rotation, relative.inverse());
    let into_b = |n: DVec3| -(turn.conjugate() * n);
    let (mut n, mut own) = (found, false);
    if let Some(skin) = &a.skin {
        (n, own) = skin.outward(ka, n);
        if own {
            met.retain_mut(|p| {
                let on = skin.onto(ka, relative.transform_point(p.local_b));
                p.local_a = on.unwrap_or(p.local_a);
                on.is_some()
            });
        }
    }
    if let Some(skin) = &b.skin
        && !own
    {
        let (nb, its) = skin.outward(kb, into_b(n));
        (n, own) = (-(turn * nb), its);
        if own {
            met.retain_mut(|p| {
                let on = skin.onto(kb, back.transform_point(p.local_a));
                p.local_b = on.unwrap_or(p.local_b);
                on.is_some()
            });
        }
    }
    if own {
        for p in met {
            p.dist = (relative.transform_point(p.local_b) - p.local_a).dot(n);
        }
        return n;
    }
    // Off the skin's own faces, along the other side's flat one where the points lie on it.
    let along = |e: &BodyEntry, side: Side<'_>, mut points: std::vec::IntoIter<DVec3>, n: DVec3| {
        e.skin.is_none().then(|| side.face(&mut points).or_else(|| side.flat(n))).flatten()
    };
    let on = |f: fn(&Met) -> DVec3| met.iter().map(f).collect::<Vec<_>>().into_iter();
    let along_a = along(a, Side::of(a, ka), on(|p| p.local_a), n);
    let along_b = along(b, Side::of(b, kb), on(|p| p.local_b), into_b(n)).map(|f| -(turn * f));
    [along_a, along_b].into_iter().flatten().find(|f| f.dot(n) > ALONG).unwrap_or(n)
}

/// Keeps of a face's points the corners of their hull ([`pruned`]), less any that stands on the line between its
/// neighbours but for rounding.
pub(super) fn thin(f: &mut Face<'_>) {
    let all: Vec<usize> = (0..f.met.len()).collect();
    let mut kept = pruned(&all, |i| f.met.get(i).map(|p| (p.local_a, p.dist, p.known)), f.normal);
    while kept.len() > 2 {
        // The point nearest the segment between two others.
        let at = |i: usize| f.met.get(i).map_or(DVec3::ZERO, |p| p.local_a);
        let off = |i: usize| {
            let mut least = f64::INFINITY;
            for &j in &kept {
                for &k in &kept {
                    if j < k && j != i && k != i {
                        let (p, q) = (at(j), at(k) - at(j));
                        let t = ((at(i) - p).dot(q) / q.length_squared()).clamp(0.0, 1.0);
                        least = kn_math::det::min(least, (at(i) - p - q * t).length());
                    }
                }
            }
            least
        };
        let Some((place, _)) = kept
            .iter()
            .enumerate()
            .map(|(place, &i)| (place, off(i)))
            .filter(|&(_, d)| d < SAME)
            .min_by(|x, y| x.1.total_cmp(&y.1))
        else {
            break;
        };
        kept.remove(place);
    }
    let mut i = 0;
    f.met.retain(|_| {
        i += 1;
        kept.contains(&(i - 1))
    });
}
