//! Paving among the stones: slabs of concrete that lie on the ground, broken up by a breaker or by their own weight as they are lifted
//! (`terrain.md` §10.2, question 4: paving at work sites comes up).
//!
//! **Blows.** A breaker's point comes down through a slab and wedges a crack open under itself ([`kn_impact::Breaking`]). Once that crack has run as far as the
//! slab's two long edges it has two pieces, the crack across the longer way through the hole. A point set down anywhere else begins a hole of its own.
//!
//! **Lifted**, by an edge or off the ground altogether, a slab carries its own weight over its length `L`: `w L² / 8` at its middle in either case (a beam on
//! its two ends; two cantilevers of half its length). It breaks there where that is more than `f_r b t² / 6`, with `f_r = 0.62 √(f_c/MPa)` MPa the
//! modulus of rupture (ACI 318-19, section 19.2.3.1): from `√(4 f_r t / (3 ρ g))` on, 6.2 m of 200 mm paving and 4.4 of 100. Bars, which would hold the pieces
//! together, it has none of, as most paving over a prepared bed.
//!
//! Its pieces are stones like the others: they lie, ride in a bucket and are shoved about.

use kn_impact::{Breaking, Point};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::{Joules, Meters, Pascals};

use super::dug::{Boulders, Dug};
use crate::Rest;

/// How far from the hole it made a point still stands in it, m.
const SAME: f64 = 0.10;
/// The least a piece is long, m: less is crushed under the point.
pub(super) const LEAST: f64 = 0.15;

/// What a slab is, and how far a breaker has come through it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Slab {
    /// Its compressive strength, Pa.
    strength: f64,
    /// The hole in it, in its own frame, m.
    hole: Option<(DVec3, Breaking)>,
}

impl Slab {
    /// What it is made of.
    pub(crate) const fn material() -> Material {
        Material::CONCRETE
    }

    /// The bending stress it breaks at, Pa.
    fn rupture(&self) -> f64 {
        0.62e6 * libm::sqrt(self.strength.max(0.0) / 1e6)
    }

    /// The same in one of its pieces: whole.
    pub(super) const fn piece(self) -> Self {
        Self { hole: None, ..self }
    }
}

/// A slab's half sides in order: its longest way, across it, and through it, each the axis and how far.
fn ways(half: DVec3) -> [(DVec3, f64); 3] {
    let mut ways = [(DVec3::X, half.x), (DVec3::Y, half.y), (DVec3::Z, half.z)];
    ways.sort_by(|a, b| b.1.total_cmp(&a.1));
    ways
}

impl Boulders {
    /// Lays a slab of concrete of compressive strength `strength` and half extents `half` at `pose` in `world`; `None` where that is no box, or the world took none.
    pub fn pave(&mut self, world: &mut World, half: DVec3, pose: Pose, strength: Pascals) -> Option<BodyId> {
        let (shape, made) = (Shape::cuboid(half * 2.0), Slab::material());
        let body = world.add_body(&BodyDesc::dynamic(shape, made, pose)).ok()?;
        let rest = Rest::new(body, shape, made.friction)?.through_loose();
        let floor = pose.position.y - (pose.rotation.inverse() * DVec3::Y).abs().dot(half);
        let slab = Some(Slab { strength: strength.value(), hole: None });
        self.dug.push(Dug { body, rest, half, floor, struck: 0.0, slab });
        Some(body)
    }

    /// A blow of `energy` on a steel `steel` across whose point is at `point` on the slab at `i`: its pieces, or none where it holds.
    pub(super) fn drive_in(
        &mut self,
        world: &mut World,
        i: usize,
        (point, energy, steel): (DVec3, Joules, Meters),
    ) -> Vec<BodyId> {
        let Some(dug) = self.dug.get_mut(i) else { return Vec::new() };
        let (Some(slab), Some(pose)) = (&mut dug.slab, world.pose(dug.body)) else { return Vec::new() };
        let at = pose.inverse().transform_point(point);
        let [(along, long), (across, wide), (_, thick)] = ways(dug.half);
        let fresh = || {
            let edge = wide + at.dot(across).abs();
            Breaking::new(Point::moil(steel), Pascals::new(slab.strength), Meters::new(2.0 * thick), Meters::new(edge))
        };
        let (stood, mut hole) = match slab.hole {
            Some((stood, hole)) if (stood - at).length() < SAME => (stood, hole),
            _ => (at, fresh()),
        };
        let off = hole.blow(energy).off.value() > 0.0;
        slab.hole = Some((stood, hole));
        if !off || long < LEAST {
            return Vec::new();
        }
        let seam = stood.dot(along).clamp(LEAST - long, long - LEAST);
        let whole = self.dug.remove(i);
        self.part(world, whole, along, seam)
    }

    /// After the world's step: the slabs that broke of their own weight as something lifted them, in two at their middles. The pieces.
    pub fn sag(&mut self, world: &mut World) -> Vec<BodyId> {
        let gravity = world.settings().gravity.length();
        let mut out = Vec::new();
        let mut i = 0;
        while let Some(dug) = self.dug.get(i) {
            i += 1;
            let (Some(slab), Some(pose)) = (&dug.slab, world.pose(dug.body)) else { continue };
            let [(along, long), _, (_, thick)] = ways(dug.half);
            let rises = (pose.rotation * along).y;
            let level = libm::sqrt((1.0 - rises * rises).max(0.0));
            let reach = (pose.rotation.inverse() * DVec3::Y).abs().dot(dug.half);
            let lifted = 2.0 * long * rises.abs() > 2.0 * thick || pose.position.y - reach - dug.floor > 2.0 * thick;
            let load = Slab::material().density.value() * gravity * level * long * long;
            if lifted && 3.0 * load > 2.0 * slab.rupture() * thick {
                let whole = self.dug.remove(i - 1);
                // The pieces are looked at in the next step.
                out.extend(self.part(world, whole, along, 0.0));
                i -= 1;
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DQuat;
    use kn_physics::Settings;

    use super::*;

    const C30: Pascals = Pascals::new(30e6);

    fn site() -> (World, Boulders) {
        (World::new(Settings::default()), Boulders::new(900, 7, Vec::new()))
    }

    /// The whole of what is in `stones`, m³.
    fn whole(stones: &Boulders) -> f64 {
        stones.dug.iter().map(|d| 8.0 * d.half.x * d.half.y * d.half.z).sum()
    }

    /// A slab 2.4 × 1.6 m and 200 mm thick of 30 MPa under an excavator's breaker, 3 kJ a blow on a 135 mm steel. The crack comes to its long edges, 0.8 m
    /// off, with `P = 2 t K √(π c) (t_ψ + μ) / (1 − μ t_ψ)` = 1,060 kN on the point, 81 mm down, which takes 28.6 kJ: the twelfth blow, a fifth of each lost. It is in
    /// two halves then, nothing gone, and a point set down on one begins again.
    #[test]
    fn a_breaker_breaks_a_slab_across() {
        let (mut world, mut stones) = site();
        let half = DVec3::new(1.2, 0.1, 0.8);
        let slab = stones.pave(&mut world, half, Pose::at(DVec3::Y * 0.1), C30).unwrap();
        let (point, blow) = (DVec3::Y * 0.2, (Joules::new(3e3), Meters::new(0.135)));
        let mut pieces = Vec::new();
        let mut blows = 0;
        while pieces.is_empty() && blows < 100 {
            let (on, broke) = stones.peck(&mut world, point, blow);
            assert!(on);
            (pieces, blows) = (broke, blows + 1);
        }
        assert_eq!((blows, pieces.len()), (12, 2));
        assert!(world.pose(slab).is_none() && (whole(&stones) - 2.4 * 1.6 * 0.2).abs() < 1e-12);
        assert!(stones.dug.iter().all(|d| (d.half - DVec3::new(0.6, 0.1, 0.8)).length() < 1e-12));
        // Off its middle the next hole is a new one, and that half goes across its longer way.
        let at = DVec3::new(-0.6, 0.2, 0.3);
        assert!((0..8).all(|_| stones.peck(&mut world, at, blow).1.is_empty()));
        while stones.peck(&mut world, at, blow).1.is_empty() {}
        assert!(stones.dug.len() == 3 && (whole(&stones) - 0.768).abs() < 1e-12);
    }

    /// Paving 150 mm thick bears its own weight by its ends over 5.37 m and no more (`√(4 f_r t / (3 ρ g))`, 3.40 MPa): a strip of 5.2 m comes up by one end whole, one of
    /// 5.5 breaks in its middle, and lying it does not.
    #[test]
    fn a_long_strip_breaks_as_it_is_lifted() {
        let lifts = |long: f64, tilt: f64| {
            let (mut world, mut stones) = site();
            let half = DVec3::new(0.5 * long, 0.075, 0.4);
            let turn = DQuat::from_rotation_z(tilt);
            let pose = Pose::new(DVec3::Y * (0.075 + 0.5 * long * tilt), turn);
            stones.pave(&mut world, half, pose, C30).unwrap();
            stones.sag(&mut world).len()
        };
        assert_eq!([lifts(5.2, 0.05), lifts(5.5, 0.05), lifts(5.5, 0.0)], [0, 2, 0]);
    }
}
