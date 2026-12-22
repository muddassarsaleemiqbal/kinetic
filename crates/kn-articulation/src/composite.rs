//! Composite links: bodies welded together ride one link.
//!
//! A weld adds no degree of freedom, so a subtree of links joined only by fixed joints moves as one rigid body; its
//! equations of motion are those of one body with the members' mass and inertia combined (the composite-rigid-body
//! inertia; Featherstone, *Rigid Body Dynamics Algorithms*, Springer 2008, section 6.2), exactly. Each member is a
//! [`Rider`] of the link: its body's pose in the link's frame (the composite's centre of mass and principal axes),
//! mass and inertia, the weld it hangs from, and the loads on it this step.
//!
//! The welds' loads are recovered from the composite's motion by tree statics (Newton-Euler, Featherstone 2008,
//! section 5.3's inward pass): the force a weld passes into the members below it is what those members' own
//! accelerations need, less what acts on them directly (gravity, applied forces, the rows' impulses on them, the
//! joints of the links hanging from them). The same balance a fixed joint's link gave in the articulated-body
//! readout (`f = Iᴬ a + pᴬ`, section 7.3), with nothing solved twice.

use kn_body::{Pose, Si, Sv};
use kn_math::{DMat3, DVec3};

use crate::{Tree, world_inertia};

/// A body welded into a composite link.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Rider {
    /// The body's index in the world.
    pub body: usize,
    /// Its pose (its centre of mass and axes) in the link's frame.
    pub offset: Pose,
    /// Its mass.
    pub mass: f64,
    /// Its principal central inertia, in its own axes.
    pub inertia: DVec3,
    /// The weld it hangs from, and the rider on its other side (always earlier in the list): `None` for the first
    /// rider, the one the link's own joint holds.
    pub weld: Option<(usize, usize)>,
    /// The force applied to it this step (world, through its centre of mass).
    pub force: DVec3,
    /// The moment applied to it this step (world), about its own centre of mass. A rider's applied force acts through
    /// its own centre of mass with this moment, held through the free motion at that point of the link (`held.rs` in
    /// `kn-constraint`), as it would on the body alone: the link's own force and moment leave it out. Taken through
    /// the link's centre instead, the moment's lever turned with the link through the step, and a pushed arm stood
    /// 4.6e-5 m from its links' run in half a second.
    pub torque: DVec3,
    /// The rows' impulses on it over the last substep, a spatial force about the link's reference point.
    pub impulse: Sv,
    /// What it carries (a bucket's soil, a tank's fuel), riding it rigidly; `None` for nothing.
    pub load: Option<Load>,
}

/// What a body carries: mass that rides it rigidly, at its own centre of mass with its own inertia, as soil in a
/// bucket, fuel in a tank or water in a hull does over one step (`docs/design/consistency.md` §2,
/// `set_body_payload`). Its weight acts at its own centre of mass, so a tank's fuel at one end tips its body.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Load {
    /// Its mass.
    pub mass: f64,
    /// Its centre of mass in the body's frame (from the body's own centre of mass, along its axes).
    pub centre: DVec3,
    /// Its inertia about its own centre of mass, along the body's axes: symmetric and positive semidefinite.
    pub inertia: DMat3,
}

impl Load {
    /// This load and `other`, carried by the same body, as one.
    #[must_use]
    pub fn and(&self, other: &Self) -> Self {
        let each = [self, other].map(|l| (l.mass, l.centre, l.inertia));
        kn_body::combined(each.into_iter()).map_or(*self, |(mass, centre, inertia)| Self { mass, centre, inertia })
    }

    /// Its spatial inertia about the point `at`, for a body at `pose`: a rigid body's (Featherstone, *Rigid Body
    /// Dynamics Algorithms*, Springer 2008, eq. 2.63).
    #[must_use]
    pub fn about(&self, pose: Pose, at: DVec3) -> Si {
        let r = DMat3::from_quat(pose.rotation);
        Si::rigid(self.mass, pose.transform_point(self.centre) - at, r * self.inertia * r.transpose())
    }
}

impl Rider {
    /// A rider at `offset` in its link of `mass` and principal `inertia`, hanging from `weld`, with no loads yet.
    #[must_use]
    pub fn new(body: usize, offset: Pose, mass: f64, inertia: DVec3, weld: Option<(usize, usize)>) -> Self {
        Self {
            body,
            offset,
            mass,
            inertia,
            weld,
            force: DVec3::ZERO,
            torque: DVec3::ZERO,
            impulse: Sv::ZERO,
            load: None,
        }
    }
}

impl Tree {
    /// The force each weld of composite link `link` passes into the riders below it, as a spatial force about the
    /// link's reference point, by rider (the first rider's entry is the link's own joint's), after
    /// [`Tree::transmitted_forces`] over a substep of `h` under gravity `g`. `children` are the links hanging from
    /// the composite: each its link index and the rider its joint's parent body is. Empty for a link with no riders.
    #[must_use]
    pub fn weld_forces(&self, link: usize, g: DVec3, h: f64, children: &[(usize, usize)]) -> Vec<Sv> {
        let Some(l) = self.links.get(link) else { return Vec::new() };
        if l.riders.is_empty() || h <= 0.0 {
            return Vec::new();
        }
        // The velocity the composite's own bias forces were found at: its riders' must sum to them, or each weld's
        // load would carry part of the difference (a free body spinning at 200 rad/s read its welds 20 % apart by
        // which rider was the first).
        let (at, a, v) = (l.dyn_.at, l.dyn_.a, l.dyn_.vb);
        // Each rider's own balance: what its acceleration needs, less what acts on it directly.
        let mut w: Vec<Sv> = l
            .riders
            .iter()
            .map(|r| {
                let pose = l.pose.compose(&r.offset);
                let c = pose.position - at;
                let mut inertia = Si::rigid(r.mass, c, world_inertia(pose.rotation, r.inertia));
                let f = g * r.mass + r.force;
                let mut acting = Sv::new(r.torque + c.cross(f), f);
                // Its load rides it: its inertia is the rider's, and its weight acts at its own centre of mass.
                if let Some(load) = r.load {
                    inertia += load.about(pose, at);
                    let w = g * load.mass;
                    acting += Sv::new((pose.transform_point(load.centre) - at).cross(w), w);
                }
                let need = inertia.mul_motion(a) + v.cross_force(inertia.mul_motion(v));
                need - acting - r.impulse * (1.0 / h)
            })
            .collect();
        // A link hanging from a rider pulls on it with the opposite of what its joint passes into it.
        for &(child, rider) in children {
            if let (Some(k), Some(slot)) = (self.links.get(child), w.get_mut(rider)) {
                *slot += k.dyn_.dv.shift_force(k.dyn_.at - at);
            }
        }
        // Leaves to the first: each weld carries everything below it.
        for i in (1..w.len()).rev() {
            let (Some(up), Some(&wi)) = (l.riders.get(i).and_then(|r| r.weld).map(|(_, p)| p), w.get(i)) else {
                continue;
            };
            if let Some(slot) = w.get_mut(up) {
                *slot += wi;
            }
        }
        w
    }
}
