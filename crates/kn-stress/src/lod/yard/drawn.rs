//! What of the site there is to draw: every body of every machine, where its ground lies and what is on top of it, and
//! where its foreman is.

use kn_math::DVec3;
use kn_physics::{BodyId, Pose, Shape, World};
use kn_terrain_world::CellPos;
use kn_units::Meters;

use super::{SETS, Yard};
use crate::seen::Moving;

/// How the machine a body belongs to stands.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stands {
    /// At work.
    Working,
    /// Parked on its brakes, its functions locked.
    Parked,
    /// Under the foreman's gauge.
    Gauged,
}

/// A body of the site, or a genset's box.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct YardPart {
    /// Which world it is in, the ground's then each crane's then the sets', and which body of it: a set's number has none.
    pub key: (u32, Option<BodyId>),
    /// Its shape.
    pub shape: Shape,
    /// Where it is.
    pub pose: Pose,
    /// The tier its machine is held at.
    pub tier: usize,
    /// How its machine stands.
    pub stands: Stands,
}

/// What lies on top of the ground at a point.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Lies {
    /// Rock.
    Rock,
    /// Soil nobody has touched.
    Bank,
    /// Soil cut into.
    Cut,
    /// Loose soil.
    Loose,
}

/// A genset's box, half of each side, m.
const SET: DVec3 = DVec3::new(1.6, 0.9, 0.6);

/// The bodies of `world` that can move, with their shapes and places.
fn movers(world: &World) -> impl Iterator<Item = (BodyId, Shape, Pose)> + '_ {
    world.bodies().filter(|&b| world.mass(b).is_some()).filter_map(|b| Some((b, world.shape(b)?, world.pose(b)?)))
}

impl Yard {
    /// Every body of the machines on it.
    #[must_use]
    pub fn parts(&self) -> Vec<YardPart> {
        let mut tiers = vec![0; usize::try_from(self.size.machines()).unwrap_or(0)];
        for k in self.manager.kept() {
            if let Some(tier) = usize::try_from(k.id.0).ok().and_then(|n| tiers.get_mut(n)) {
                *tier = k.tier.index();
            }
        }
        let tier = |id: u32| usize::try_from(id).ok().and_then(|n| tiers.get(n)).copied().unwrap_or(0);
        let gauge = self.patrol.gauge();
        let stands = |id: u32, parked: bool| match (gauge == Some(id), parked) {
            (true, _) => Stands::Gauged,
            (false, true) => Stands::Parked,
            (false, false) => Stands::Working,
        };
        let mains: Vec<(u32, DVec3)> = (self.size.cranes..)
            .zip(&self.bodies)
            .filter_map(|(id, &b)| Some((id, self.world.pose(b)?.position)))
            .collect();
        // A part of a machine on the ground is the machine's whose main body is nearest.
        let whose = |at: DVec3| {
            let near = mains.iter().min_by(|a, b| a.1.distance_squared(at).total_cmp(&b.1.distance_squared(at)));
            near.map_or(0, |m| m.0)
        };
        let mut out: Vec<YardPart> = movers(&self.world)
            .map(|(b, shape, pose)| {
                let id = whose(pose.position);
                YardPart { key: (0, Some(b)), shape, pose, tier: tier(id), stands: stands(id, false) }
            })
            .collect();
        for (id, c) in (0u32..).zip(&self.cranes) {
            let (tier, stands) = (tier(id), stands(id, c.parked));
            let of = |(b, shape, pose)| YardPart { key: (id + 1, Some(b)), shape, pose, tier, stands };
            out.extend(movers(&c.stage.world).map(of));
        }
        for k in 0..self.size.sets {
            let id = self.size.machines() - self.size.sets + k;
            let pose = Pose::at(SETS + DVec3::new(6.0 * f64::from(k), SET.y, 0.0));
            let shape = Shape::Box { half_extents: SET };
            out.push(YardPart { key: (id + 1, None), shape, pose, tier: tier(id), stands: stands(id, false) });
        }
        out
    }

    /// The tracks and wheels of the machines on its ground that are no bodies.
    #[must_use]
    pub fn moving(&self) -> Moving {
        self.works.moving(&self.world)
    }

    /// The lines the cranes' ropes lie on.
    #[must_use]
    pub fn ropes(&self) -> Vec<Vec<DVec3>> {
        let of = |world: &World| world.ropes().map(|r| world.rope_curve(r)).collect::<Vec<_>>();
        self.cranes.iter().flat_map(|c| of(&c.stage.world)).collect()
    }

    /// The ground's height at `x`, `z`, m, and what lies on top there.
    #[must_use]
    pub fn ground(&self, x: f64, z: f64) -> (f64, Lies) {
        let (soil, cell) = (self.works.terrain().world(), CellPos::under(Meters::new(x), Meters::new(z)));
        let lies = if soil.loose_ticks(cell).iter().any(|t| *t > 0) {
            Lies::Loose
        } else if soil.strata(cell).is_none_or(|s| s.kind_at(0).is_none()) {
            Lies::Rock
        } else if soil.original_units(cell) > soil.solid_units(cell) {
            Lies::Cut
        } else {
            Lies::Bank
        };
        (soil.surface(cell), lies)
    }

    /// Where the foreman is on his round.
    #[must_use]
    pub fn foreman(&self) -> DVec3 {
        self.patrol.at()
    }

    /// Where the machine his gauge is on stands, if it is on one.
    #[must_use]
    pub fn gauged(&self) -> Option<DVec3> {
        use super::patrol::Gauged;
        Some(match self.patrol.on()? {
            Gauged::Crane(k) => super::cranes::place(k),
            Gauged::Set(k) => SETS + DVec3::X * (6.0 * f64::from(k)),
        })
    }
}
