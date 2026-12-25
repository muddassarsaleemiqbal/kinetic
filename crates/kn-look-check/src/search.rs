//! The search for surfaces in one plane ([`crate::plane`]) over everything a held scene draws.

use bevy::platform::collections::HashMap;
use bevy::prelude::*;
use kn_math::DVec3;
use kn_shell::{Before, Placed, Slim, Stage, pixel};

use crate::finding::Book;
use crate::plane::{Triangle, bounds, meet, over};
use crate::{mesh, plane};

/// The most pairs of triangles looked at: a scene with more says so.
const MOST: usize = 50_000_000;

/// The least of the picture that a shared patch covers for it to be told, pixels: a patch no larger than that is one pixel's own colour.
const SEEN: f64 = 2.5;

/// Whether the scene held now has been searched.
#[derive(Resource, Default)]
pub(crate) struct Searched(bool);

/// Something drawn: its triangles where they are, the box round each and round all, and its paint.
struct Surface {
    triangles: Vec<(Triangle, [DVec3; 2])>,
    round: [DVec3; 2],
    paint: usize,
    /// Whether it is drawn from both sides.
    both: bool,
    /// Where it is and where it was a beat ago; none for what stands.
    moves: Option<[Placed; 2]>,
}

impl Surface {
    /// How far its point that is at `p` went in the last beat, m.
    fn went(&self, p: DVec3) -> DVec3 {
        self.moves.map_or(DVec3::ZERO, |[now, was]| {
            p - (was.position + was.rotation * (now.rotation.inverse() * (p - now.position)))
        })
    }
}

/// Whether `a` goes through the plane at `p` that it shares with `b` and that faces `way`: in it now, by the next beat it is past it, as a track's shoe that
/// rises through the ground's face. It is seen on one side of it and then on the other, once.
fn crosses(a: &Surface, b: &Surface, p: DVec3, way: DVec3) -> bool {
    (a.went(p) - b.went(p)).dot(way).abs() > plane::GAP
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
type Shown<'a> = (
    &'a Mesh3d,
    &'a MeshMaterial3d<StandardMaterial>,
    &'a GlobalTransform,
    &'a InheritedVisibility,
    Option<(&'a Placed, &'a Before, Option<&'a Slim>)>,
);

/// Where `at` has a slim thing with the thickness it has itself, `scale`, and not what it is widened to for being far off ([`Slim`]): that differs in every
/// picture as the camera comes nearer, so that its sides pass through a plane once and never stay in it.
fn own(at: &GlobalTransform, scale: Vec3) -> GlobalTransform {
    let (_, rotation, translation) = at.to_scale_rotation_translation();
    Transform { translation, rotation, scale }.into()
}

fn surface(
    (mesh, paint, at, shown, placed): Shown,
    number: usize,
    (meshes, paints): (&Assets<Mesh>, &Assets<StandardMaterial>),
    stage: &Stage,
) -> Option<Surface> {
    let mesh = meshes.get(&mesh.0).filter(|_| shown.get())?;
    let at = placed.filter(|(.., slim)| slim.is_some()).map_or(*at, |(p, ..)| own(at, p.scale));
    let points: Vec<DVec3> = mesh::points(mesh).iter().map(|p| stage.lab(at.transform_point(Vec3::from(*p)))).collect();
    let triangles: Vec<_> = mesh::triangles(mesh)?
        .into_iter()
        .filter_map(|[a, b, c]| Some([*points.get(a)?, *points.get(b)?, *points.get(c)?]))
        .map(|t| (t, bounds(&t)))
        .collect();
    let moves = placed.and_then(|(now, was, _)| Some([*now, was.0?]));
    let both = paints.get(&paint.0).is_some_and(|m| m.cull_mode.is_none());
    Some(Surface { triangles, round: bounds(&points), paint: number, both, moves })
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

/// Whether the eye sees `t` of `a` and `u` of `b`, of which one is drawn from both sides: a crate on a sheet hides it from above.
fn together(eye: Eye, (a, t): (&Surface, Triangle), (b, u): (&Surface, Triangle)) -> bool {
    let seen = |s: &Surface, t: Triangle| s.both || eye.is_none_or(|(eye, _)| plane::faces(t).dot(eye - t[0]) > 0.0);
    (a.both || b.both) && seen(a, t) && seen(b, u)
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
    // The one that looks at the scene, and not the flat one that lays its picture on the window.
    let eye: Eye = cameras
        .iter()
        .find(|(_, lens, _)| matches!(lens, Projection::Perspective(_)))
        .map(|(camera, lens, at)| (stage.lab(at.translation()), f64::from(pixel(Some(camera), Some(lens)))));
    let mut looks = Looks::default();
    let mut all: Vec<Surface> =
        drawn.iter().filter_map(|s| surface(s, looks.number(s.1, &paints), (&meshes, &paints), &stage)).collect();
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
                    let area = over(*t, *u, together(eye, (a, *t), (b, *u)));
                    if area > 0.0 {
                        shared += area;
                        at = at.or(Some(((tb[0].max(ub[0]) + tb[1].min(ub[1])) * 0.5, plane::faces(*t))));
                    }
                }
            }
            if let Some((at, _)) = at.filter(|(p, way)| told(eye, *p, shared) && !crosses(a, b, *p, *way)) {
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

    /// A plate 2 cm thick that is drawn 4 cm thick from afar is searched as thick as it is, where and as it is turned.
    #[test]
    fn a_widened_thing_is_searched_as_thick_as_it_is() {
        let there = Transform::from_xyz(1.0, 2.0, 3.0).with_rotation(Quat::from_rotation_y(0.3));
        let drawn = GlobalTransform::from(there.with_scale(Vec3::new(1.0, 1.0, 2.0)));
        let face = own(&drawn, Vec3::ONE).transform_point(Vec3::Z * 0.01);
        assert!((face - there.transform_point(Vec3::Z * 0.01)).length() < 1e-6, "{face}");
    }

    /// A shoe that rises through the ground's face at a decimetre a second is told from one that lies in it, going along at 2 m/s.
    #[test]
    fn what_goes_through_a_plane_does_not_lie_in_it() {
        let thing = |v: DVec3| {
            let now = Placed::at(DVec3::X);
            let moves = Some([now, Placed::at(now.position - v / 60.0)]);
            Surface { triangles: Vec::new(), round: [DVec3::ZERO; 2], paint: 0, both: false, moves }
        };
        let ground = Surface { moves: None, ..thing(DVec3::ZERO) };
        let passes = |v: DVec3| crosses(&thing(v), &ground, DVec3::new(1.3, 0.0, 0.2), DVec3::Y);
        assert!(passes(DVec3::Y * 0.1) && !passes(DVec3::X * 2.0) && !passes(DVec3::ZERO));
        assert!(
            !crosses(&thing(DVec3::Y), &thing(DVec3::Y), DVec3::ZERO, DVec3::Y),
            "a wheel in a truck's side goes with it"
        );
    }

    /// A sheet drawn from both sides that lies on a crate's top, its own face down, is seen with the top from above; a crate that
    /// stands on it hides it.
    #[test]
    fn a_sheet_drawn_from_both_sides_lies_in_a_plane_too() {
        let up = [DVec3::ZERO, DVec3::Z, DVec3::X];
        let [a, b, c] = up;
        let down = [a, c, b];
        let thing = |both: bool| Surface { triangles: Vec::new(), round: [a; 2], paint: 0, both, moves: None };
        let from = |y: f64| Some((DVec3::Y * y, 1e-3));
        let shared = |eye: Eye, (s, t): (bool, Triangle), (r, u): (bool, Triangle)| {
            over(t, u, together(eye, (&thing(s), t), (&thing(r), u)))
        };
        assert!((shared(from(2.0), (true, down), (false, up)) - 0.5).abs() < 1e-12);
        assert!((shared(from(-2.0), (true, down), (true, up)) - 0.5).abs() < 1e-12);
        assert_eq!(shared(from(2.0), (true, up), (false, down)).to_bits(), 0.0_f64.to_bits());
        assert_eq!(shared(from(2.0), (false, up), (false, down)).to_bits(), 0.0_f64.to_bits());
    }

    /// The same patch of a crate's side is told from 20 m and is less than a pixel from 2 km; with no camera all are.
    #[test]
    fn a_patch_within_a_pixel_is_not_told() {
        let pixel = 2.0 * kn_math::det::tan(core::f64::consts::FRAC_PI_8) / 720.0;
        let from = |away: f64| told(Some((DVec3::Z * away, pixel)), DVec3::ZERO, 3.7);
        assert!(from(20.0) && from(500.0) && !from(2_000.0));
        assert!(told(None, DVec3::ZERO, 1e-3));
    }
}
