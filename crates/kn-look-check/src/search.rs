//! The search for surfaces in one plane ([`crate::plane`]) over everything a held scene draws.

use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::Stage;

use crate::finding::Book;
use crate::plane::{Triangle, bounds, meet, over};
use crate::{mesh, plane};

/// The most pairs of triangles looked at: a scene with more says so.
const MOST: usize = 50_000_000;

/// Whether the scene held now has been searched.
#[derive(Resource, Default)]
pub(crate) struct Searched(bool);

/// Something drawn: its triangles where they are, the box round each and round all, and its paint.
struct Surface {
    triangles: Vec<(Triangle, [DVec3; 2])>,
    round: [DVec3; 2],
    paint: AssetId<StandardMaterial>,
}

/// What is drawn: its mesh, its paint, where, and whether it is shown.
type Shown<'a> = (&'a Mesh3d, &'a MeshMaterial3d<StandardMaterial>, &'a GlobalTransform, &'a InheritedVisibility);

fn surface((mesh, paint, at, shown): Shown, meshes: &Assets<Mesh>, stage: &Stage) -> Option<Surface> {
    let mesh = meshes.get(&mesh.0).filter(|_| shown.get())?;
    let points: Vec<DVec3> = mesh::points(mesh).iter().map(|p| stage.lab(at.transform_point(Vec3::from(*p)))).collect();
    let triangles: Vec<_> = mesh::triangles(mesh)?
        .into_iter()
        .filter_map(|[a, b, c]| Some([*points.get(a)?, *points.get(b)?, *points.get(c)?]))
        .map(|t| (t, bounds(&t)))
        .collect();
    Some(Surface { triangles, round: bounds(&points), paint: paint.id() })
}

/// The part of `s` within `other`'s box.
fn near(s: &Surface, other: [DVec3; 2]) -> Vec<(Triangle, [DVec3; 2])> {
    s.triangles.iter().filter(|(_, b)| meet(*b, other)).copied().collect()
}

/// Searches a scene once when it is held.
pub(crate) fn planes(
    time: Res<Time<Virtual>>,
    mut searched: ResMut<Searched>,
    mut book: ResMut<Book>,
    meshes: Res<Assets<Mesh>>,
    stage: Res<Stage>,
    drawn: Query<Shown>,
) {
    if !time.is_paused() {
        searched.0 = false;
        return;
    }
    if core::mem::replace(&mut searched.0, true) {
        return;
    }
    let mut all: Vec<Surface> = drawn.iter().filter_map(|s| surface(s, &meshes, &stage)).collect();
    let west = |s: &Surface| s.round[0].x;
    all.sort_by(|a, b| west(a).total_cmp(&west(b)));
    let mut left = MOST;
    for (i, a) in all.iter().enumerate() {
        for b in all.iter().skip(i + 1).take_while(|b| west(b) <= a.round[1].x + plane::GAP) {
            if a.paint == b.paint || !meet(a.round, b.round) {
                continue;
            }
            let (ts, us) = (near(a, b.round), near(b, a.round));
            let pairs = ts.len().saturating_mul(us.len());
            let Some(rest) = left.checked_sub(pairs) else {
                book.unsearched(format!("{pairs} pairs of triangles more than are looked at"));
                return;
            };
            left = rest;
            let mut shared = 0.0;
            let mut at = None;
            for (t, tb) in &ts {
                for (u, ub) in us.iter().filter(|(_, ub)| meet(*tb, *ub)) {
                    let area = over(*t, *u);
                    if area > 0.0 {
                        shared += area;
                        at = at.or(Some((tb[0].max(ub[0]) + tb[1].min(ub[1])) * 0.5));
                    }
                }
            }
            if let Some(at) = at {
                book.fault("CK-5", format!("two surfaces lie in one plane over {shared:.4} m², about {at:.3}"));
            }
        }
    }
}
