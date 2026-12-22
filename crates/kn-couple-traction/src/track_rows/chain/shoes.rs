//! The chain's shoes on the terrain's ground each step.

use kn_math::DVec3;
use kn_physics::{ExternalKind, Pose, RowSide, World};
use kn_terrain::{GroundPoint, virgin_pressure};
use kn_terrain_world::{CellPos, UNIT, World as Ground};

use super::super::ground::{Probed, probe, shoe_query};
use super::super::prepare::{Footing, Yield, normal_law, shear_laws};
use super::mesh::SETTLING;
use super::{Floor, Grounded, LinkTrack, NEAR, assign, clear, place};

/// A shoe stands on the ground no steeper than this: the upward part of its face's normal.
const STANDING: f64 = 0.3;

/// A shoe over the ground: its bottom face's middle, that face's normal into the shoe, forward and to the right along the
/// level, and the middles of its face's quarters, rear left, rear right, front left, front right.
#[derive(Clone, Copy)]
pub(super) struct Shoe {
    pub point: DVec3,
    face: DVec3,
    pub level: [DVec3; 2],
    pub quarters: [DVec3; 4],
}

/// What a shoe slides onto over a step: how much of a quarter of it, along the track and to the side, and how deep the
/// shoe next to it that way has pressed the soil it comes onto.
#[derive(Clone, Copy, Default)]
struct Onto {
    along: f64,
    aside: f64,
    next: Option<f64>,
}

impl Onto {
    /// The soil's depth under a quarter that has pressed it `pressed` deep, on ground `ground` deep.
    fn slid(&self, pressed: f64, ground: f64) -> f64 {
        let part = |x: f64| -libm::expm1(-x.max(0.0));
        let along = pressed + (self.next.map_or(ground, |n| n.max(ground)) - pressed) * part(self.along);
        along + (ground - along) * part(self.aside)
    }
}

/// How each quarter of `shoe`, `area` in all, stands on the ground at `points`, sloping as `n`, its floors as the last
/// step left them in `was` and the shoe slid `onto` since; the soil yields at `pressure(cell, datum, low)` where the
/// shoe has reached `low` under its datum.
///
/// A link tilts freely on its pins, so each row must do the work its gap says it does: a quarter's gap is read where its
/// row pushes, from the highest ground under the quarter carried along the slope to its middle, and its row pushes along
/// the ground's normal. Read from the shoe's whole face, tilted, at the shoe's middle, a gap closed as the shoe turned
/// about the row, which did no work against it, and every link that rolled onto the ground lifted the machine a little:
/// 20 t gained 5 kJ in fifteen steps.
fn quarters(
    points: &[GroundPoint],
    shoe: &Shoe,
    (n, area): (DVec3, f64),
    (was, onto): ([Floor; 4], Onto),
    pressure: impl Fn(CellPos, f64, f64) -> f64,
) -> [Floor; 4] {
    let across = shoe.level[1];
    let up = n.y.max(1e-6);
    let each = area / f64::from(u32::try_from(points.len()).unwrap_or(u32::MAX).max(1));
    let mut was = was.into_iter();
    shoe.quarters.map(|middle| {
        let was = was.next().unwrap_or_default();
        let from = DVec3::new(middle.x - shoe.point.x, 0.0, middle.z - shoe.point.z);
        let (ahead, right) = (from.dot(shoe.level[0]) > 0.0, from.dot(across) > 0.0);
        let own = |g: &&GroundPoint| (g.at.dot(shoe.level[0]) > 0.0) == ahead && (g.at.dot(across) > 0.0) == right;
        let mut floor = f64::NEG_INFINITY;
        let (mut cap, mut virgin, mut count) = (0.0, 0.0, 0.0);
        for g in points.iter().filter(own) {
            let d = g.at - from;
            let along = (n.x * d.x + n.z * d.z) / up;
            floor = floor.max(g.surface.value() + along);
            virgin += g.datum.value() + along;
            count += 1.0;
            let low = shoe.point.y - (shoe.face.x * g.at.x + shoe.face.z * g.at.z) / shoe.face.y;
            if g.surface.value() >= low - UNIT.value() {
                cap += each * pressure(g.cell, g.datum.value(), low).max(0.0);
            }
        }
        if count <= 0.0 {
            return Floor { gap: NEAR, ..Floor::default() };
        }
        let datum = virgin / count;
        let ground = datum - floor;
        let depth = was.pressed.map_or(ground, |p| onto.slid(p, ground));
        let gap = (middle.y - (datum - depth)) * up;
        Floor { datum, pressed: (was.pressed.is_some() || gap <= 0.0).then_some(depth), gap, cap }
    })
}

impl LinkTrack {
    /// The shoe of the link at `pose`, if it faces the ground.
    pub(super) fn shoe(&self, pose: &Pose) -> Option<Shoe> {
        let face = pose.rotation * DVec3::NEG_Y;
        if face.y < STANDING {
            return None;
        }
        // Along the ground run a link points back from its rear pin to its front.
        let back = pose.rotation * DVec3::X;
        let forward = DVec3::new(-back.x, 0.0, -back.z).try_normalize()?;
        let point = pose.transform_point(DVec3::Y * (self.link.sole - self.link.centre));
        let (length, width) = (0.25 * self.link.pitch, 0.25 * self.plate.width.value());
        let quarters = [(1.0, -1.0), (1.0, 1.0), (-1.0, -1.0), (-1.0, 1.0)]
            .map(|(x, z)| point + pose.rotation * DVec3::new(x * length, 0.0, z * width));
        Some(Shoe { point, face, level: [forward, forward.cross(DVec3::Y)], quarters })
    }

    /// What the shoe of link `i` slides onto over a step, `[along, across]` metres forward and to the right.
    fn onto(&self, i: usize, [along, across]: [f64; 2]) -> Onto {
        let round = self.links.len().max(1);
        // Along the ground run the links count from the front to the rear.
        let (next, near) = if along < 0.0 { ((i + 1) % round, 2) } else { ((i + round - 1) % round, 0) };
        let floors = self.ground.iter().find(|g| g.link == Some(next)).map(|g| g.floors);
        let next = floors
            .and_then(|f| f.iter().skip(near).take(2).map(|q| q.pressed).try_fold(0.0, |s, p| Some(s + 0.5 * p?)));
        let quarter = |width: f64| 0.5 * width.max(1e-6);
        Onto {
            along: along.abs() / quarter(self.link.pitch),
            aside: across.abs() / quarter(self.plate.width.value()),
            next,
        }
    }

    /// Sets the shoes' rows for the coming step from what lies under each on `ground`. `None` where a link is gone.
    pub(super) fn shoes(&mut self, world: &mut World, ground: &Ground) -> Option<bool> {
        let poses: Vec<Pose> = self.links.iter().map(|l| world.pose(*l)).collect::<Option<_>>()?;
        let pitch = self.link.pitch;
        let area = pitch * self.plate.width.value();
        let h = world.settings().step.value();
        let near: Vec<(usize, Shoe, Probed, [Floor; 4], DVec3)> = poses
            .iter()
            .enumerate()
            .filter_map(|(i, pose)| {
                let shoe = self.shoe(pose)?;
                let last = self.ground.iter().find(|g| g.link == Some(i));
                let load = last.map_or(0.0, |g| g.state.load);
                let was = last.map_or_else(Default::default, |g| (g.floors, self.onto(i, g.rate.map(|u| u * h))));
                let query = shoe_query((self.id, i), (pitch, &self.plate), shoe.point, shoe.level.into());
                let probed = probe(ground, &query, (shoe.point, Some(shoe.face)), (load, (1.0, None)));
                let n = DVec3::from_array(probed.ground_is.normal).try_normalize()?;
                let most = probed.found.sample.bearing.embedded.value();
                let quarters = quarters(&probed.points, &shoe, (n, area), was, |cell, datum, low| {
                    virgin_pressure(ground, cell, (datum, low), self.plate.width).value().min(most)
                });
                quarters.iter().any(|q| q.gap < NEAR).then_some((i, shoe, probed, quarters, n))
            })
            .collect();
        let wanted: Vec<usize> = near.iter().map(|n| n.0).collect();
        assign(
            &mut self.ground,
            &wanted,
            |g| &mut g.link,
            |g| {
                clear(world, g.loads.iter_mut().chain(&mut g.shear));
                self.prints.extend(g.print);
                *g = Grounded::default();
            },
        );
        let mut ok = true;
        for under in &mut self.ground {
            let Some((i, shoe, probed, quarters, n)) = under.link.and_then(|l| near.iter().find(|n| n.0 == l)) else {
                continue;
            };
            let Some(body) = self.links.get(*i).copied() else { continue };
            under.found = Some(probed.found);
            under.floors = *quarters;
            under.up = n.y;
            let Grounded { loads, shear, state, .. } = under;
            let side = |force: DVec3, point: DVec3| [RowSide::Body { body, force, point, moment: DVec3::ZERO }];
            for ((row, at), quarter) in loads.iter_mut().zip(shoe.quarters).zip(quarters) {
                let soil = probed.footing.soil.map(|y| Yield { cap: 4.0 * quarter.cap, ..y });
                let law = normal_law(&Footing { soil, ..probed.footing }, area, quarter.gap, 0.25);
                ok &= place(world, row, &side(*n, at), settled(law, h));
            }
            let forward = (shoe.level[0] - *n * n.dot(shoe.level[0])).normalize_or_zero();
            let gap = quarters.iter().map(|q| q.gap).fold(f64::INFINITY, f64::min);
            let laws = shear_laws(&self.plate, pitch, state, &probed.footing, gap);
            for ((row, way), law) in shear.iter_mut().zip([forward, forward.cross(*n)]).zip(laws) {
                ok &= place(world, row, &side(way, shoe.point), law);
            }
            ok &= matches!(*shear, [Some(along), Some(across)] if world.pair_external_rows(along, across));
        }
        Some(ok)
    }
}

/// A shoe's normal row `law` with the damping a link's step can carry (`super::mesh`), where the ground's own waves
/// damp it less.
fn settled(law: ExternalKind, h: f64) -> ExternalKind {
    match law {
        ExternalKind::Compliant { stiffness, damping, position, least, most } => {
            let damping = damping.max(SETTLING * stiffness * h);
            ExternalKind::Compliant { stiffness, damping, position, least, most }
        }
        crushed => crushed,
    }
}
