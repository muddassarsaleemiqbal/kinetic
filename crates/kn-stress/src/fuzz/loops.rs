//! The fuzzer's closed linkages: four-bars and cylinders pinned between their members, as an excavator's arm, a loader's
//! or a scissor lift is built, that hang and fall from rest with friction, stops, springs and gears on them. Their loops
//! are closed by rows and their projection, which the open linkages (`linkages.rs`) have none of. Nothing in one gives
//! energy but what its springs hold.

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, BodyId, JointDesc, JointFriction, JointId, JointKind, Material, Pose, World};
use kn_units::{Meters, NewtonMeters, Newtons, Radians};

use super::linkages::{Linkage, finished, geared, hung};
use super::physics::{built, grounded, off};
use crate::rig::cuboid;
use crate::rng::Rng;

/// A machine in the making: its members with the points others may be pinned to, and its joints with what each
/// weighs on its own.
struct Made {
    world: World,
    /// Each member and one of its far points, in the world.
    ends: Vec<(BodyId, DVec3)>,
    bodies: Vec<BodyId>,
    joints: Vec<(JointId, BodyId, f64)>,
    /// One joint of each of its four-bars: each four-bar has one freedom, and so has a gear between two of them. One across
    /// a four-bar's own joints would lock it, and near the ratio they turn at already, all but not.
    cranks: Vec<(JointId, BodyId, f64)>,
    /// The members joined to something already.
    joined: Vec<BodyId>,
    said: String,
}

impl Made {
    /// A bar from `a` to `b`, still, of any real mass for its length, that passes the others.
    fn bar(&mut self, rng: &mut Rng, (a, b): (DVec3, DVec3), what: &str) -> Result<BodyId, String> {
        let way = b - a;
        let long = way.length();
        let kg = rng.log_range(0.5, 2e3);
        let side = (kg / Material::STEEL.density.value() / long).sqrt().max(5e-3);
        let pose = Pose::new(0.5 * (a + b), DQuat::from_rotation_z(kn_math::det::atan2(way.y, way.x)));
        let body = built(&mut self.world, &BodyDesc::dynamic(cuboid(long, side, side), Material::STEEL, pose))?;
        for &(other, _) in &self.ends {
            self.world.ignore_contacts(other, body);
        }
        self.bodies.push(body);
        self.said += &format!("\n  {}: {what} {kg:.1} kg {long:.2} m", self.ends.len());
        Ok(body)
    }

    /// Joins `b` to `a` at `at`, on a pin across the linkage's plane or, along `slides`, a slide; some rub and some
    /// have stops about where they stand. One that closes a loop has none: the world closes loops on free pins alone.
    fn join(
        &mut self,
        rng: &mut Rng,
        (a, b): (BodyId, BodyId),
        at: DVec3,
        slides: Option<DVec3>,
    ) -> Result<(), String> {
        let turn = |w: &World, b: BodyId| w.pose(b).map_or(DQuat::IDENTITY, |p| p.rotation);
        let (qa, qb) = (turn(&self.world, a), turn(&self.world, b));
        let local = |w: &World, b: BodyId| w.pose(b).map_or(DVec3::ZERO, |p| p.inverse().transform_point(at));
        let (pa, pb) = (local(&self.world, a), local(&self.world, b));
        let open = !self.joined.contains(&b);
        self.joined.push(b);
        let stops = rng.chance(0.3) && open && !off("LIMITS");
        let far = rng.log_range(0.05, 1.0);
        let axis = slides.unwrap_or(DVec3::Z);
        let mut joint = JointDesc::new(JointKind::Hinge { limits: None }, pa, pb, qa.inverse() * axis);
        // The child's frame stands on the parent's as built, so its angle starts at nothing.
        joint.frame_child = qb.inverse() * qa * joint.frame_parent;
        joint.kind = if slides.is_some() {
            JointKind::Slider { limits: stops.then(|| [-far, far].map(Meters::new)) }
        } else {
            JointKind::Hinge { limits: stops.then(|| [-far, far].map(Radians::new)) }
        };
        let id = self.world.add_joint(a, b, &joint).map_err(|e| format!("no joint: {e:?}"))?;
        let (rubbing, share) = (rng.chance(0.5), rng.log_range(0.01, 1.0));
        let kg = self.world.mass(b).map_or(1.0, |m| m.mass.value());
        let rubs = if rubbing && !off("RUBS") { kg * 9.81 * share } else { 0.0 };
        if rubs > 0.0 {
            let friction = JointFriction { force: Newtons::new(rubs), torque: NewtonMeters::new(rubs * 0.05) };
            self.world.set_joint_friction(id, friction);
        }
        let what = if slides.is_some() { "slide" } else { "pin" };
        self.said += &format!(", {what} stops {stops} {far:.2} rubs {rubs:.0}");
        // Only a joint of the tree has a coordinate for a row or a gear to stand on.
        if self.world.joint_motion(id).is_some() {
            let feels = self.world.mass(b).map_or(1.0, |m| {
                let arm = self.world.pose(b).map_or(0.0, |p| (p.position - at).length());
                if slides.is_some() { kg } else { m.inertia[2].value() + kg * arm * arm }
            });
            self.joints.push((id, b, feels));
        }
        Ok(())
    }

    /// A crank, its coupler and its rocker, on two points of one member.
    fn four_bar(&mut self, rng: &mut Rng, onto: BodyId, (a, d): (DVec3, DVec3)) -> Result<(), String> {
        let base = (d - a).length();
        let across = DVec3::new(a.y - d.y, d.x - a.x, 0.0) / base;
        let side = if rng.chance(0.5) { across } else { -across };
        let reach = |rng: &mut Rng| base * rng.log_range(0.4, 2.5);
        let lean = |rng: &mut Rng| (d - a) * rng.range(-0.5, 0.5);
        let b = a + side * reach(rng) + lean(rng);
        let c = d + side * reach(rng) + lean(rng);
        if (c - b).length() < 0.05 {
            return Ok(());
        }
        let crank = self.bar(rng, (a, b), "crank")?;
        self.join(rng, (onto, crank), a, None)?;
        self.cranks.extend(self.joints.last().copied());
        self.ends.push((crank, b));
        let coupler = self.bar(rng, (b, c), "coupler")?;
        self.join(rng, (crank, coupler), b, None)?;
        self.ends.push((coupler, 0.5 * (b + c)));
        let rocker = self.bar(rng, (d, c), "rocker")?;
        self.join(rng, (onto, rocker), d, None)?;
        self.ends.push((rocker, c));
        self.join(rng, (coupler, rocker), c, None)
    }

    /// A cylinder pinned between two members, its rod sliding in its barrel.
    fn cylinder(&mut self, rng: &mut Rng, (from, a): (BodyId, DVec3), (to, b): (BodyId, DVec3)) -> Result<(), String> {
        let way = b - a;
        if from == to || way.length() < 0.1 {
            return Ok(());
        }
        let barrel = self.bar(rng, (a, a + way * 0.6), "barrel")?;
        self.join(rng, (from, barrel), a, None)?;
        self.ends.push((barrel, a + way * 0.6));
        let rod = self.bar(rng, (a + way * 0.4, b), "rod")?;
        self.join(rng, (barrel, rod), a + way * 0.5, Some(way.normalize()))?;
        self.ends.push((rod, b));
        self.join(rng, (to, rod), b, None)
    }

    /// One of its members and a point of it.
    fn any(&self, rng: &mut Rng) -> Option<(BodyId, DVec3)> {
        self.ends.get(rng.below(self.ends.len())).copied()
    }
}

/// A random closed linkage.
pub(super) fn closed(rng: &mut Rng) -> Result<Linkage, String> {
    let mut world = grounded(rng)?;
    let high = DVec3::Y * rng.range(8.0, 12.0);
    let frame = built(&mut world, &BodyDesc::fixed(cuboid(0.1, 0.1, 0.1), Material::STEEL, Pose::at(high)))?;
    let mut made = Made {
        world,
        ends: vec![(frame, high)],
        bodies: Vec::new(),
        joints: Vec::new(),
        cranks: Vec::new(),
        joined: Vec::new(),
        said: String::new(),
    };
    let base = DVec3::new(rng.log_range(0.1, 2.0), rng.range(-0.5, 0.5), 0.0);
    // One whose crank and rocker nearly meet is drawn again.
    while made.bodies.is_empty() {
        made.four_bar(rng, frame, (high, high + base))?;
    }
    for _ in 0..rng.below(3) {
        let Some((onto, at)) = made.any(rng) else { continue };
        if rng.chance(0.4) {
            let Some((to, there)) = made.any(rng) else { continue };
            made.cylinder(rng, (onto, at), (to, there))?;
        } else {
            // Another four-bar on a member, from its far point back toward its middle.
            let toward = made.world.pose(onto).map_or(DVec3::X * 0.3, |p| p.position - at);
            if toward.length() > 0.05 {
                made.four_bar(rng, onto, (at, at + toward))?;
            }
        }
    }
    let Made { mut world, ends, bodies, joints, cranks, mut said, .. } = made;
    let parts = hung(rng, &mut world, (&ends, &joints), &mut said)?;
    geared(rng, &mut world, &cranks, &mut said);
    Ok(finished(world, bodies, joints, parts, said))
}
