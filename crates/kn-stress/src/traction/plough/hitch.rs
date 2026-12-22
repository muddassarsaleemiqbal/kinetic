//! The tractor's three-point hitch and the fully mounted plough on it: the plough its own body, hinged to the frame at
//! the lower links' pivot, its six bodies on it, each with its landside's heel riding the floor its share has just cut,
//! which carries the body's pull down into the ground and its push to the side (Srivastava et al. below, ch. 4: the
//! landside and its heel take the soil's side and vertical forces on a body). Ploughing, the hitch is on position
//! control: the lift holds the plough at its working place in the tractor's frame, against its weight and the soil's
//! pull down on its bodies, and being single-acting it can only lift, never push the plough down, so a stone or a rise
//! that lifts the bodies lifts the plough freely and the lift lets it back down no faster than its valve takes up the
//! miss. On the headland the same lift holds it raised out.
//!
//! On draft control ([`Holds::Pull`]) the same valve follows the pull that the lower links' pins feel, as Ferguson's hydraulics did (British patent 253,566, 1926): what is over the pull the driver has set raises the plough and what is under it lets it down, never deeper than a
//! little under the lever. In a hard patch the plough comes up instead of stopping the tractor, and its depth wanders with the soil, which is why makers
//! mix the two (Srivastava et al. below, ch. 5).
//!
//! Position control on a mounted plough, its depth set by the
//! hitch and so following the tractor's pitch on its tyres, is one of the standard set-ups (ASABE S217.12, *Three-Point
//! Free-Link Attachment for Hitching Implements to Agricultural Wheel Tractors*; Srivastava, Goering, Rohrbach and
//! Buckmaster, *Engineering Principles of Agricultural Machines*, 2nd ed., ASABE 2006, ch. 3 and 4). The linkage is
//! taken as one hinge at the lower links' pivot (it lifts the plough as an arc, not parallel), an estimate.

use kn_couple_terrain::{Shoe, Tine};
use kn_math::DVec3;
use kn_physics::{
    BodyId, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, Pose, RowSide, World,
};
use kn_terrain_world::{CellPos, UNIT, World as Ground};
use kn_units::{Meters, Radians};

use crate::terrain::dozer::f64_of;
use crate::terrain::tillage::{FURROW, plough};
use crate::traction::crawler::{body, box_inertia};

/// The plough's mass, kg: a six-furrow fully mounted mouldboard plough weighs about 250 kg a body (manufacturers'
/// tables for the class).
pub(super) const PLOUGH: f64 = 1500.0;
/// The plough's frame, m, and its centre in the tractor's frame from the ground under the rear axle.
const BEAM: DVec3 = DVec3::new(5.0, 0.6, 2.2);
pub(super) const CENTRE: DVec3 = DVec3::new(-5.0, 0.3, 0.0);
/// The lower links' pivot in the tractor's frame, m: 1.2 m behind the rear axle, 0.6 m over the ground under it.
const PIVOT: DVec3 = DVec3::new(-2.2, 0.6, 0.0);
/// A body's landside heel, m: 0.5 m long and 0.1 m across, its middle 0.35 m behind the share's edge and 0.125 m
/// from the body's middle toward the land, its bottom at the share's edge (manufacturers' parts lists for the class
/// give 0.6–0.75 m landsides with a heel iron about 0.1 m wide).
const HEEL: [f64; 2] = [0.5, 0.1];
const HEEL_AT: DVec3 = DVec3::new(-0.35, 0.0, -0.125);
/// The lift's greatest torque at the pivot, N·m: a 150 kW tractor's rear lift raises 7–10 t at its lower links' ends
/// (manufacturers' tables for the class), about 1.1 m behind the pivot.
const LIFT: f64 = 1.0e5;
/// How far the lift raises the plough out of work, rad, how fast its valve takes up a miss, 1/s, and the most its
/// flow moves the links, rad/s: a rear lift raises its links through their travel (about 0.7 rad) in about 2 s
/// (manufacturers' tables for the class), and its lowering valve is set to let them down no faster.
const RAISED: f64 = 0.35;
const RAISING: f64 = 2.0;
const FLOW: f64 = 0.35;
/// How long the driver takes to reset the lift's lever to a miss in the bodies' depth, s: four times the lift's own
/// half-second, so the driver's slow hand and the valve's quick one do not fight (an estimate).
const RESET: f64 = 2.0;

/// How quickly the links' pins and their amplifier follow the pull, s, and how slowly the driver takes what is usual, s (estimates).
const FEELS: f64 = 0.15;
const USUAL: f64 = 1.0;
/// The pull that a radian of the lift is worth, N: six bodies' 25 kN at 0.2 m, some 4.5 m behind the pivot in the middle.
const WORTH: f64 = 5.0e5;
/// How far under the lever draft control lets the plough go, rad: some 5 cm at the middle body.
const DEEPER: f64 = 0.011;

/// What the lift's valve follows while ploughing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Holds {
    /// The plough's place in the tractor's frame: position control.
    #[default]
    Place,
    /// The pull of its links: draft control.
    Pull,
}

/// The hitch and its plough.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Hitch {
    pub(super) plough: BodyId,
    joint: JointId,
    lift: ExternalRowId,
    /// Each body's heel, in the bodies' order.
    pub(super) heels: Vec<Shoe>,
    /// Where the driver has set the lift's lever for work, rad raised.
    held: f64,
    /// What the lift follows, the pull the pins feel, what has been usual, and what the driver has set, N.
    holds: Holds,
    felt: f64,
    usual: f64,
    wanted: f64,
    /// The bodies' mean depth in the land ahead of them over the last step, m.
    depth: f64,
    /// The tractor's frame and the pivot in it.
    frame: BodyId,
    pivot: DVec3,
}

impl Hitch {
    /// The hitch on `frame`, standing at `pose`, its rear axle's ground `ground` m under the frame's origin, the
    /// plough numbered `id`'s, and the plough's bodies on it, set at their working depth for flat ground.
    pub(super) fn new(world: &mut World, frame: BodyId, pose: Pose, ground: f64, id: u32) -> Option<(Self, Vec<Tine>)> {
        let base = DVec3::new(0.0, ground, 0.0);
        let centre = base + CENTRE;
        let at = Pose::new(pose.transform_point(centre), pose.rotation);
        let plough_body = body(world, (PLOUGH, BEAM), box_inertia(PLOUGH, BEAM), at, id)?;
        let pivot = base + PIVOT;
        let hinge = JointDesc::new(JointKind::Hinge { limits: None }, pivot, pivot - centre, DVec3::Z);
        let joint = world.add_joint(frame, plough_body, &hinge).ok()?;
        let side = [RowSide::Joint { joint, j: DVec3::NEG_X }];
        let lift = world.add_external_row(&side, ExternalKind::Resist { cap: 0.0, rate: 0.0 }).ok()?;
        let (mut tines, mut heels) = (Vec::new(), Vec::new());
        let heel = HEEL.map(Meters::new);
        for (n, t) in (51u32..).zip(plough(ground)) {
            heels.push(Shoe::new(world, (plough_body, id * 100 + n + 10), t.at - centre + HEEL_AT, heel).ok()?);
            let half = DVec3::Z * (0.5 * t.width);
            let ends = [t.at - centre - half, t.at - centre + half];
            let rake = Radians::new(t.rake.to_radians());
            tines.push(Tine::new(world, (plough_body, id * 100 + n), ends, rake, t.throw).ok()?);
        }
        Some((
            Self {
                plough: plough_body,
                joint,
                lift,
                heels,
                held: 0.0,
                holds: Holds::Place,
                felt: 0.0,
                usual: 0.0,
                wanted: 0.0,
                depth: 0.0,

                frame,
                pivot,
            },
            tines,
        ))
    }

    /// How far the plough stands raised from where it was built, rad: its hinge's angle grows as it falls.
    pub(super) fn raised(&self, world: &World) -> f64 {
        match world.joint_motion(self.joint) {
            Some(JointMotion::Turning { angle, .. }) => -angle.value(),
            _ => 0.0,
        }
    }

    /// The lift's push on the hinge over the last step, N·m.
    pub(super) fn push(&self, world: &World) -> f64 {
        world.external_row_force(self.lift).unwrap_or(0.0)
    }

    /// Where the driver has set the lift's lever for work, rad raised.
    pub(super) const fn lever(&self) -> f64 {
        self.held
    }

    /// The bodies' mean depth, m, none of them in the ground none.
    pub(super) const fn depth(&self) -> f64 {
        self.depth
    }

    /// The pull on the links that their pins feel, N, and what the driver has set where the lift follows it.
    pub(super) fn pull(&self) -> (f64, Option<f64>) {
        (self.felt, (self.holds == Holds::Pull).then_some(self.wanted))
    }

    /// Puts the lift to following `holds`; on draft control the driver sets the pull that has been usual.
    pub(super) const fn follow(&mut self, holds: Holds) {
        self.holds = holds;
        self.wanted = self.usual;
    }

    /// The pull back along the tractor that the links carry, N, from the last step.
    fn links(&self, world: &World) -> f64 {
        let (Some(load), Some(at), Some(frame)) =
            (world.joint_load(self.joint), world.joint_frame(self.joint), world.pose(self.frame))
        else {
            return 0.0;
        };
        (at.rotation * load.force).dot(frame.rotation * DVec3::X).abs()
    }

    /// Sets the lift for the coming step: holding the plough raised out of work, or at its working place, the lever the
    /// driver resets as the bodies of `tines` that are in the ground run deeper or shallower than `FURROW` in the land
    /// ahead of them (the tractor sits back on its tyres under the plough and the draft, and the hitch, holding the
    /// plough to the tractor, lets it follow). False where the world refused the row.
    pub(super) fn set(&mut self, world: &mut World, ground: &Ground, up: bool, tines: &[Tine]) -> bool {
        let raised = self.raised(world);
        let h = world.settings().step.value();
        self.felt += (self.links(world) - self.felt) * (h / FEELS).min(1.0);
        self.depth = 0.0;
        if !up {
            let pivot = world.pose(self.frame).map(|p| p.transform_point(self.pivot));
            let (mut miss, mut reach, mut n) = (0.0, 0.0, 0.0);
            for lip in tines.iter().filter_map(|t| t.cutter().ahead(world)) {
                let cell = CellPos::under(Meters::new(lip.x), Meters::new(lip.z));
                let depth = f64_of(ground.solid_units(cell)) * UNIT.value() - lip.y;
                if depth <= 0.0 {
                    // Out of the ground, as it comes down onto the land: nothing yet to set the depth by.
                    continue;
                }
                miss += depth - FURROW;
                reach += pivot.map_or(0.0, |p| DVec3::new(p.x - lip.x, 0.0, p.z - lip.z).length());
                n += 1.0;
            }
            if n > 0.0 {
                self.depth = FURROW + miss / n;
            }
            let place = self.holds == Holds::Place;
            if n > 0.0 && reach > 0.0 && place {
                self.held += miss / reach * h / RESET;
                self.usual += (self.felt - self.usual) * h / USUAL;
            }
            if n > 0.0 && place && self.push(world) <= 0.0 {
                // The lift idles while the bodies in the ground carry the plough: setting the lever lower moves
                // nothing, and the driver, seeing that, leaves it where the plough stands rather than winding it on.
                self.held = self.held.max(raised);
            }
        }
        // The row's positive force and rate turn the hinge's angle down, which raises the plough. Single-acting: it
        // pushes up to its cap and never down, and lets the plough fall no faster than it takes up the miss.
        let held = match self.holds {
            _ if up => RAISED,
            Holds::Place => self.held,
            Holds::Pull => (raised + (self.felt - self.wanted) / WORTH).clamp(self.held - DEEPER, RAISED),
        };
        let rate = ((held - raised) * RAISING).clamp(-FLOW, FLOW);
        world.set_external_row(self.lift, ExternalKind::Resist { cap: LIFT, rate })
    }
}
