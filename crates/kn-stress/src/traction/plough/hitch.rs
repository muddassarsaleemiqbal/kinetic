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
//! Buckmaster, *Engineering Principles of Agricultural Machines*, 2nd ed., ASABE 2006, ch. 3 and 4).
//!
//! **The linkage** (`docs/decisions.md` §908): the two lower links are one body, hinged to the tractor and to the plough's lower pins, with the lift's
//! arms on it; the top link is a rod from the tractor to the top of the plough's mast, as long as the driver has screwed it. So the plough goes up and
//! down nearly level, and tips its tail up only as it is raised out. The driver screws the top link until the first body runs as deep as the last.

use kn_couple_terrain::{Leg, Shoe, Tine};
use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{
    Assembly, BodyId, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, JointMotion, Parts, Pose, RowSide,
    World,
};
use kn_terrain_tool::Guard;
use kn_terrain_world::{CELL, CellPos, UNIT, World as Ground};
use kn_units::{Kilograms, Meters, Radians};

use super::scene::Implement;
use super::{gangs, legs};
use crate::terrain::dozer::f64_of;
use crate::terrain::tillage::{FURROW, plough};
use crate::traction::crawler::{body, box_inertia};

/// The plough's mass, kg: a six-furrow fully mounted mouldboard plough weighs about 250 kg a body (manufacturers'
/// tables for the class).
pub(super) const PLOUGH: f64 = 1500.0;
/// The plough's frame, m, and its centre in the tractor's frame from the ground under the rear axle.
const BEAM: DVec3 = DVec3::new(5.0, 0.6, 2.2);
pub(super) const CENTRE: DVec3 = DVec3::new(-5.0, 0.3, 0.0);
/// The linkage in the tractor's frame from the ground under the rear axle, m: where the lower links and the top link are pinned to the
/// tractor, and to the plough at work. A 730 mm lower link's tractor has them 95 mm behind and 170 mm under its rear axle and 285 mm behind and 245 mm over it,
/// with a top link of 533 to 630 mm (G. V. Prasanna Kumar on a John Deere 5036C, *Res. Agr. Eng.* 61:47, 2015); the class's
/// links are 1 m long, and all of it is taken 1.37 times as large. The mast is ISO 730's 685 mm for category 3.
const LOWER: DVec3 = DVec3::new(-1.13, 0.675, 0.0);
const UPPER: DVec3 = DVec3::new(-1.39, 1.24, 0.0);
const PINS: DVec3 = DVec3::new(-2.12, 0.55, 0.0);
const MAST: f64 = 0.685;
/// How far the top link screws either way of its middle, m (the same table's).
const SCREW: f64 = 0.066;
/// The top link's stiffness, N/m, and its damping, N·s/m: a 40 mm steel rod 0.73 m long is 3.4e8, and its screw and
/// ball ends give more than it does (an estimate); a tenth of critical on the plough.
const ROD: [f64; 2] = [5.0e7, 5.5e4];
/// The lower links' mass, kg, with their share of the lift's rods, and their size, m.
const LINKS: f64 = 90.0;
const LINK: DVec3 = DVec3::new(1.0, 0.1, 0.9);
/// A body's landside heel, m: 0.5 m long and 0.1 m across, its middle 0.35 m behind the share's edge and 0.125 m
/// from the body's middle toward the land (manufacturers' parts lists for the class
/// give 0.6–0.75 m landsides with a heel iron about 0.1 m wide). Its bottom stands over the share's edge by the share's down suction, 1.6 to 3.2 mm
/// (T. Cleaver and R. I. Shawl, *Better Plowing*, Illinois Circular 450, 1936), which has the share lead it into the ground.
const HEEL: [f64; 2] = [0.5, 0.1];
const HEEL_AT: DVec3 = DVec3::new(-0.35, 0.0024, -0.125);
/// The lift's greatest torque on the lower links, N·m: a 150 kW tractor's rear lift raises 7–10 t at their ends
/// (manufacturers' tables for the class).
const LIFT: f64 = 1.0e5;
/// How far the lift raises the plough out of work, rad, how fast its valve takes up a miss, 1/s, and the most its
/// flow moves the links, rad/s: a rear lift raises its links through their travel (about 0.7 rad) in about 2 s
/// (manufacturers' tables for the class), and its lowering valve is set to let them down no faster.
const RAISED: f64 = 0.6;
const RAISING: f64 = 2.0;
const FLOW: f64 = 0.35;
/// How long the driver takes to reset the lift's lever to a miss in the bodies' depth, s: four times the lift's own
/// half-second, so the driver's slow hand and the valve's quick one do not fight (an estimate).
const RESET: f64 = 2.0;

/// How far ahead he looks by the way the depth is going, s: without it his hand swung the plough 2 cm up and down for 20 s after it was let in (tried, `docs/decisions.md` §1268).
const FORESEES: f64 = 1.0;
/// How quickly the links' pins and their amplifier follow the pull, s, and how slowly the driver takes what is usual, s (estimates).
const FEELS: f64 = 0.15;
const USUAL: f64 = 1.0;
/// The pull that a radian of the lift is worth, N: six bodies' 25 kN at 0.2 m, the links 1 m long.
const WORTH: f64 = 1.25e5;
/// How far under the lever draft control lets the plough go, rad: some 5 cm.
const DEEPER: f64 = 0.05;
/// How much of what the valve follows on draft control is the plough's place and not its pull: the driver's knob for the mix, in its middle. The pins of a plough that
/// hangs 5 m behind them feel the moment of its weight and its slices' too, and the pull alone lifted it nearly out of clay (`docs/decisions.md` §1268).
const MIX: f64 = 0.5;

/// What the lift's valve follows while ploughing.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Holds {
    /// The plough's place in the tractor's frame: position control.
    #[default]
    Place,
    /// The pull of its links: draft control.
    Pull,
}

/// The hitch and its plough, or what stands in its place.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Hitch {
    pub(super) plough: BodyId,
    /// The lower links' hinge on the tractor.
    joint: JointId,
    lift: ExternalRowId,
    /// The top link: its row, where it is pinned to the frame and to the plough, and how long the driver has screwed it, m.
    rod: ExternalRowId,
    eyes: [DVec3; 2],
    long: f64,
    /// Each body's heel, in the bodies' order.
    pub(super) heels: Vec<Shoe>,
    /// Each body's leg, where they are not welded to the frame.
    pub(super) legs: Vec<Leg>,
    /// A harrow's gangs of discs, in the plough's place.
    pub(super) gangs: Vec<gangs::Gang>,
    /// Where the driver has set the lift's lever for work, rad raised.
    held: f64,
    /// What the lift follows, the pull the pins feel, what has been usual, and what the driver has set, N.
    holds: Holds,
    felt: f64,
    usual: f64,
    wanted: f64,
    /// The bodies' mean depth in the land ahead of them over the last step, m.
    depth: f64,
    /// The tractor's frame.
    frame: BodyId,
}

impl Hitch {
    /// The hitch on `frame`, standing at `pose`, its rear axle's ground `ground` m under the frame's origin, the
    /// plough numbered `id`'s, and the plough's bodies on it, set at their working depth for flat ground, each on a leg held by `guard` or, without one, fast to
    /// the frame; or a harrow, by `implement`.
    pub(super) fn new(
        world: &mut World,
        (frame, pose): (BodyId, Pose),
        ground: f64,
        id: u32,
        (implement, guard): (Implement, Option<Guard>),
    ) -> Option<(Self, Vec<Tine>)> {
        let base = DVec3::new(0.0, ground, 0.0);
        let harrows = implement == Implement::Harrow;
        let (mass, beam, high) = match guard {
            _ if harrows => (PLOUGH - 4.0 * gangs::GANG, gangs::FRAME, gangs::CENTRE),
            None => (PLOUGH, BEAM, CENTRE),
            Some(_) => (PLOUGH - 6.0 * legs::LEG, legs::BEAM, CENTRE.with_y(legs::HIGH)),
        };
        let centre = base + high;
        let at = Pose::new(pose.transform_point(centre), pose.rotation);
        let plough_body = body(world, (mass, beam), box_inertia(mass, beam), at, id)?;
        // What it is seen as and what meets it: its frame and mast, and where they hang on no legs of their own, its bodies.
        let eye = PINS - (centre - base);
        let made = if harrows {
            gangs::frame(eye, MAST)
        } else {
            let points: Vec<DVec3> = plough(ground).iter().map(|t| t.at - centre).collect();
            legs::frame(&points, (eye, MAST), guard.is_none())
        };
        let made = Assembly {
            parts: Parts::new(made)?,
            mass: Kilograms::new(mass),
            centre: DVec3::ZERO,
            inertia: DMat3::from_diagonal(DVec3::from_array(box_inertia(mass, beam))),
        };
        if !world.reshape(plough_body, &made) {
            return None;
        }
        let hinge = |a, b| JointDesc::new(JointKind::Hinge { limits: None }, a, b, DVec3::Z);
        let (lower, pins, along) = (base + LOWER, base + PINS, PINS - LOWER);
        let lies = DQuat::from_rotation_z(libm::atan2(-along.y, -along.x));
        let middle = Pose::new(base + (LOWER + PINS) * 0.5, lies);
        let links = body(world, (LINKS, LINK), box_inertia(LINKS, LINK), pose.compose(&middle), id)?;
        let end = DVec3::X * (0.5 * along.length());
        let joint = world.add_joint(frame, links, &hinge(lower, end)).ok()?;
        let _ = world.add_joint(links, plough_body, &hinge(-end, pins - centre)).ok()?;
        let eyes = [base + UPPER, pins + DVec3::Y * MAST - centre];
        let long = (eyes[1] + centre - eyes[0]).length();
        let slack = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };
        let (rod_sides, _) = rod(world, (frame, plough_body), eyes)?;
        let rod = world.add_external_row(&rod_sides, slack).ok()?;
        world.follow_external_row(rod, true);
        let side = [RowSide::Joint { joint, j: DVec3::NEG_X }];
        let lift = world.add_external_row(&side, ExternalKind::Resist { cap: 0.0, rate: 0.0 }).ok()?;
        let (mut tines, mut heels, mut legs) = (Vec::new(), Vec::new(), Vec::new());
        let heel = HEEL.map(Meters::new);
        let gangs = if harrows {
            gangs::hang(world, (plough_body, centre, pose), ground, (id * 100 + 51, id))?
        } else {
            Vec::new()
        };
        for (n, t) in (51u32..).zip(plough(ground)).filter(|_| !harrows) {
            let (host, centre) = match guard {
                None => (plough_body, centre),
                Some(guard) => {
                    let (made, middle, leg) = legs::hang(world, (plough_body, centre, pose), t.at, guard, id)?;
                    legs.push(leg);
                    (made, middle)
                }
            };
            heels.push(Shoe::new(world, (host, id * 100 + n + 10), t.at - centre + HEEL_AT, heel).ok()?);
            let half = DVec3::Z * (0.5 * t.width);
            let ends = [t.at - centre - half, t.at - centre + half];
            let rake = Radians::new(t.rake.to_radians());
            tines.push(Tine::new(world, (host, id * 100 + n), ends, rake, t.throw).ok()?);
        }
        Some((
            Self {
                plough: plough_body,
                joint,
                lift,
                rod,
                eyes,
                long,
                heels,
                legs,
                gangs,
                held: -libm::atan2(-along.y, -along.x),
                holds: Holds::Place,
                felt: 0.0,
                usual: 0.0,
                wanted: 0.0,
                depth: 0.0,
                frame,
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

    /// The pull back along the tractor that the lower links carry, N, from the last step.
    fn links(&self, world: &World) -> f64 {
        let (Some(load), Some(at), Some(frame)) =
            (world.joint_load(self.joint), world.joint_frame(self.joint), world.pose(self.frame))
        else {
            return 0.0;
        };
        (at.rotation * load.force).dot(frame.rotation * DVec3::X)
    }

    /// Sets the top link for the coming step. False where the world refused its row.
    fn brace(&self, world: &mut World) -> bool {
        let Some((sides, now)) = rod(world, (self.frame, self.plough), self.eyes) else { return false };
        let [stiffness, damping] = ROD;
        let (position, most) = (now - self.long, f64::INFINITY);
        let kind = ExternalKind::Compliant { stiffness, damping, position, least: -most, most };
        world.set_external_row_sides(self.rod, &sides) && world.set_external_row(self.rod, kind)
    }

    /// Sets the lift for the coming step: holding the plough raised out of work, or at its working place, the lever the
    /// driver resets as the bodies of `tines` that are in the ground run deeper or shallower than `FURROW` in the land
    /// ahead of them (the tractor sits back on its tyres under the plough and the draft, and the hitch, holding the
    /// plough to the tractor, lets it follow), and the top link, screwed as the last of them run deeper or shallower than the first. False where the world refused
    /// a row.
    pub(super) fn set(&mut self, world: &mut World, ground: &Ground, up: bool, tines: &[Tine]) -> bool {
        let raised = self.raised(world);
        let h = world.settings().step.value();
        self.felt += (self.links(world) - self.felt) * (h / FEELS).min(1.0);
        let was = core::mem::take(&mut self.depth);
        if !up {
            let front = world.pose(self.plough);
            let (mut miss, mut n) = (0.0, 0.0);
            // How far back each body stands and how deep it is: the sums of a straight line through them.
            let [mut back, mut square, mut both] = [0.0; 3];
            // The land is read two cells on, where no lip has cut into it yet.
            let on = front.map_or(DVec3::ZERO, |p| p.rotation * DVec3::X * (2.0 * CELL.value()));
            for lip in tines.iter().filter_map(|t| t.cutter().ahead(world)) {
                let cell = CellPos::under(Meters::new(lip.x + on.x), Meters::new(lip.z + on.z));
                let depth = f64_of(ground.solid_units(cell)) * UNIT.value() - lip.y;
                if depth <= 0.0 {
                    // Out of the ground, as it comes down onto the land: nothing yet to set the depth by.
                    continue;
                }
                miss += depth - FURROW;
                let at = front.map_or(0.0, |p| (p.rotation * DVec3::NEG_X).dot(lip - p.position));
                back += at;
                square += at * at;
                both += at * (depth - FURROW);
                n += 1.0;
            }
            if n > 0.0 {
                self.depth = FURROW + miss / n;
            } else if !self.gangs.is_empty() {
                let n = u32::try_from(self.gangs.len()).map_or(1.0, f64::from);
                self.depth = self.gangs.iter().map(|g| g.discs.depth().value()).sum::<f64>() / n;
            }
            let place = self.holds == Holds::Place;
            if n > 0.0 && place {
                let goes = if was > 0.0 { self.depth - was } else { 0.0 };
                self.held += (miss / n * h + goes * FORESEES) / LINK.x / RESET;
                let spread = square - back * back / n;
                if n > 1.0 && spread > 0.0 {
                    let steep = (both - back * miss / n) / spread;
                    let middle = (PINS + DVec3::Y * MAST - UPPER).length();
                    self.long = (self.long - steep * MAST * h / RESET).clamp(middle - SCREW, middle + SCREW);
                }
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
            // Let right down: a harrow lies on its discs, and goes as deep as its weight takes it.
            _ if !self.gangs.is_empty() => raised - FLOW / RAISING,
            Holds::Place => self.held,
            Holds::Pull => {
                let miss = (self.felt - self.wanted) / WORTH * (1.0 - MIX) + (self.held - raised) * MIX;
                (raised + miss).clamp(self.held - DEEPER, self.held + FURROW)
            }
        };
        let rate = ((held - raised) * RAISING).clamp(-FLOW, FLOW);
        let holds = self.legs.iter_mut().filter_map(|leg| (!leg.prepare(world)).then_some(())).count() == 0;
        holds && self.brace(world) && world.set_external_row(self.lift, ExternalKind::Resist { cap: LIFT, rate })
    }
}

/// The top link between `eyes`, the first in the first of `ends` and the other in the second: its row's sides, which push them apart,
/// and how long it is, m.
fn rod(world: &World, ends: (BodyId, BodyId), eyes: [DVec3; 2]) -> Option<([RowSide; 2], f64)> {
    let [a, b] = [world.pose(ends.0)?.transform_point(eyes[0]), world.pose(ends.1)?.transform_point(eyes[1])];
    let way = (b - a).normalize_or_zero();
    let side = |body, force, point| RowSide::Body { body, force, point, moment: DVec3::ZERO };
    Some(([side(ends.0, -way, a), side(ends.1, way, b)], (b - a).length()))
}
