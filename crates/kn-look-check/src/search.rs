//! The search for surfaces in one plane ([`crate::plane`]) over everything a held scene draws.

use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::{Stage, pixel};

use crate::finding::Book;
use crate::plane::{Triangle, bounds, meet, over};
use crate::{mesh, plane};

/// The most pairs of triangles looked at: a scene with more says so.
const MOST: usize = 50_000_000;

/// The least of the picture that a shared patch covers for it to be told, pixels: a slim thing far off is widened to a little over a pixel ([`kn_shell::Slim`]), so
/// that its sides stand where no side of it is, and by chance in another's plane; a patch no larger than that is one pixel's own colour.
const SEEN: f64 = 2.5;

/// Whether the scene held now has been searched.
#[derive(Resource, Default)]
pub(crate) struct Searched(bool);

/// Something drawn: its triangles where they are, the box round each and round all, and its paint.
struct Surface {
    triangles: Vec<(Triangle, [DVec3; 2])>,
    round: [DVec3; 2],
    paint: usize,
}

/// The paints met so far, each number standing for one look: two materials made apart that say the same in every field
/// look the same, and surfaces of one look may lie in one plane, since whichever is drawn over the other shows no
/// difference (a wire's two spans of one colour, a shed's two walls at a corner).
#[derive(Default)]
struct Looks {
    of: HashMap<AssetId<StandardMaterial>, usize>,
    said: Vec<String>,
}

impl Looks {
    fn number(&mut self, paint: &MeshMaterial3d<StandardMaterial>, paints: &Assets<StandardMaterial>) -> usize {
        let said = &mut self.said;
        *self.of.entry(paint.id()).or_insert_with(|| {
            let look = paints.get(&paint.0).map_or_else(|| format!("{:?}", paint.id()), |m| format!("{m:?}"));
            said.iter().position(|s| *s == look).unwrap_or_else(|| {
                said.push(look);
                said.len() - 1
            })
        })
    }
}

/// What is drawn: its mesh, its paint, where, and whether it is shown.
type Shown<'a> = (&'a Mesh3d, &'a MeshMaterial3d<StandardMaterial>, &'a GlobalTransform, &'a InheritedVisibility);

fn surface((mesh, _, at, shown): Shown, paint: usize, meshes: &Assets<Mesh>, stage: &Stage) -> Option<Surface> {
    let mesh = meshes.get(&mesh.0).filter(|_| shown.get())?;
    let points: Vec<DVec3> = mesh::points(mesh).iter().map(|p| stage.lab(at.transform_point(Vec3::from(*p)))).collect();
    let triangles: Vec<_> = mesh::triangles(mesh)?
        .into_iter()
        .filter_map(|[a, b, c]| Some([*points.get(a)?, *points.get(b)?, *points.get(c)?]))
        .map(|t| (t, bounds(&t)))
        .collect();
    Some(Surface { triangles, round: bounds(&points), paint })
}

/// The part of `s` within `other`'s box.
fn near(s: &Surface, other: [DVec3; 2]) -> Vec<(Triangle, [DVec3; 2])> {
    s.triangles.iter().filter(|(_, b)| meet(*b, other)).copied().collect()
}

/// The eye and what a pixel covers a metre before it, m; none where no camera looks.
type Eye = Option<(DVec3, f64)>;

/// Whether a patch of `area` m² about `at` covers enough of the picture to be told.
fn told(eye: Eye, at: DVec3, area: f64) -> bool {
    eye.is_none_or(|(eye, pixel)| area >= SEEN * (pixel * (at - eye).length()).powi(2))
}

/// Searches a scene once when it is held.
pub(crate) fn planes(
    time: Res<Time<Virtual>>,
    mut searched: ResMut<Searched>,
    mut book: ResMut<Book>,
    (meshes, paints): (Res<Assets<Mesh>>, Res<Assets<StandardMaterial>>),
    stage: Res<Stage>,
    (drawn, cameras): (Query<Shown>, Query<(&Camera, &Projection, &GlobalTransform)>),
) {
    if !time.is_paused() {
        searched.0 = false;
        return;
    }
    if core::mem::replace(&mut searched.0, true) {
        return;
    }
    let eye: Eye = cameras
        .iter()
        .next()
        .map(|(camera, lens, at)| (stage.lab(at.translation()), f64::from(pixel(Some(camera), Some(lens)))));
    let mut looks = Looks::default();
    let mut all: Vec<Surface> =
        drawn.iter().filter_map(|s| surface(s, looks.number(s.1, &paints), &meshes, &stage)).collect();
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
            if let Some(at) = at.filter(|at| told(eye, *at, shared)) {
                let [one, other] = [a, b].map(|s| s.round[1] - s.round[0]);
                let what = format!(
                    "two surfaces lie in one plane over {shared:.4} m², about {at:.3}, of things {one:.2} and {other:.2}"
                );
                book.fault("CK-5", what);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The same patch of a crate's side is told from 20 m and is less than a pixel from 2 km; with no camera all are.
    #[test]
    fn a_patch_within_a_pixel_is_not_told() {
        let pixel = 2.0 * kn_math::det::tan(core::f64::consts::FRAC_PI_8) / 720.0;
        let from = |away: f64| told(Some((DVec3::Z * away, pixel)), DVec3::ZERO, 3.7);
        assert!(from(20.0) && from(500.0) && !from(2_000.0));
        assert!(told(None, DVec3::ZERO, 1e-3));
    }
}
