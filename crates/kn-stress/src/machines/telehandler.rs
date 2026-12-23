//! A telehandler (`docs/catalogue/coverage-machines.md`, TH): a 4 t fork truck of 14 m whose forks are on the end of a boom of three sections.
//!
//! - **The boom** lifts on one ram and grows by another, which pushes the second section out of the first; the third hangs between two leaf chains that take as much again out of the
//!   second, so it goes twice as far as the ram. A chain that parts lets the third section run home with whatever is on it.
//! - **Its forks stay level** as the boom rises, for a slave cylinder at the boom's foot pushes its oil into the one that tilts them ([`Telehandler::burst`]).
//! - **It is a see-saw** over its front wheels, and what it may lift falls with every metre it reaches. So it weighs its rear axle, and when that grows light it lets the boom
//!   only up and in (EN 15000's limiter). Two feet put down ahead of the wheels move the point it tips over.
//! - **On a slope** it stands on three points, its front wheels and the middle of a rear axle that rocks, and it levels itself by a ram between its frame and its front axle, up to 10°.
//!
//! Its size, reach and rating are the class's (4 t, 14 m); its masses and rams are **estimates** of it, the rams at 250 bar.

mod build;

pub use build::{Site, tips_at};
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointId, JointMotion, Pose, World};

const DT: f64 = 1.0 / 240.0;
const G: f64 = 9.806_65;
/// How fast each lever's function goes: the boom's ram, m/s, the other's, m/s, the forks' tilt, rad/s, the feet's, m/s, its sway, rad/s, and it itself, m/s.
const SPEEDS: [f64; 6] = [0.12, 0.35, 0.15, 0.15, 0.03, 2.0];
/// What the boom's ram pushes with, N, the other, the tilt, N·m, a foot, the sway, N·m, and a wheel's drive and its brake, N·m.
const RAMS: [f64; 5] = [3.85e5, 1.96e5, 8.0e4, 1.2e5, 1.5e5];
const DRIVE: f64 = 2_500.0;
const BRAKE: f64 = 9_000.0;
/// The share of its rear axle's load as it stands empty at which its limiter stops it.
const LIGHT: f64 = 0.12;
/// The share at which it lets it go on: more, or it would stop and start as the boom swings.
const HEAVY: f64 = 0.22;
/// How long its valves take from shut to full open, s.
const OPENS: f64 = 0.6;
/// A pair of leaf chains: what they stretch by, N/m, and part at, N.
const CHAINS: (f64, f64) = (6.0e6, 1.6e5);

/// Its levers, each -1 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Levers {
    /// The boom up or down.
    pub boom: f64,
    /// Out or in.
    pub reach: f64,
    /// Its forks back or ahead.
    pub tilt: f64,
    /// Its feet down or up.
    pub feet: f64,
    /// Its frame over to its left or right on its front axle.
    pub sway: f64,
    /// Ahead or back.
    pub go: f64,
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Shown {
    /// The boom's angle over its frame, degrees, how far it is out, m, and how much of that is the third section's.
    pub boom: [f64; 3],
    /// How high its forks are and how far ahead of its front wheels, m.
    pub forks: [f64; 2],
    /// How far out of level the forks are, degrees, up at their tips.
    pub tilt: f64,
    /// What its rear axle carries, kN, and whether its limiter holds it back.
    pub rear: (f64, bool),
    /// What the chains pull, kN, and whether they have parted.
    pub chains: (f64, bool),
    /// How far its frame leans sideways, degrees.
    pub leans: f64,
    /// Whether its load is still on its forks.
    pub on: bool,
    /// Whether it has gone over.
    pub over: bool,
}

/// The machine and its load.
pub struct Telehandler {
    world: World,
    frame: BodyId,
    /// Its boom's foot, its second section, its third, the forks' tilt, its front axle's and its rear axle's hinge.
    joints: [JointId; 6],
    /// Its boom's three sections.
    boom: [BodyId; 3],
    carriage: BodyId,
    pallet: Option<BodyId>,
    /// The boom, the ram, the chains, the tilt, the sway, the two feet, and the four wheels.
    rows: [ExternalRowId; 11],
    levers: Levers,
    /// The forks' angle that its slave cylinder holds, over the ground's level.
    level: f64,
    /// Whether its limiter is switched off, and whether its slave cylinder's hose is burst.
    pub bypassed: bool,
    /// See `bypassed`.
    pub burst: bool,
    /// How far its valves for the boom and the reach stand open now, and whether its limiter has cut in.
    open: [f64; 2],
    cut_in: bool,
    chain: f64,
    parted: bool,
    /// What its frame puts on its rear axle now, and put on it as it stood empty, N: less than nothing when the axle hangs from it.
    rear: [f64; 2],
    parks: f64,
}

/// A ram that holds or moves at `rate`, with `cap` at the most.
const fn row(cap: f64, rate: f64) -> ExternalKind {
    ExternalKind::Bounded { cap, slope: 0.0, rate }
}

/// `rate` slowed as `at` comes near the end of its travel, as a ram's cushions do.
fn cushioned(rate: f64, at: f64, [low, high]: [f64; 2]) -> f64 {
    let left = if rate > 0.0 { high - at } else { at - low };
    rate.clamp(-0.02 - 1.5 * left.max(0.0), 0.02 + 1.5 * left.max(0.0))
}

/// How far its lift ram's line passes from the boom's foot at `angle`, m: its own foot 1.0 m ahead of the boom's and 1.15 under it, its eye 1.9 m out along the boom.
fn arm(angle: f64) -> f64 {
    let (s, c) = kn_math::det::sin_cos(angle);
    let eye = (1.9 * c + 0.2 * s, 1.9 * s - 0.2 * c);
    let (x, y) = (eye.0 - 1.0, eye.1 + 1.15);
    (eye.0 * y - eye.1 * x) / kn_math::det::hypot(x, y)
}

impl Telehandler {
    /// The world, to read.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Its frame, for a camera to follow.
    #[must_use]
    pub const fn frame_body(&self) -> BodyId {
        self.frame
    }

    /// Its lift ram's barrel and rod and its boom's chains, as boxes: size, m, and place.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let at = |b: BodyId| self.world.pose(b).unwrap_or(Pose::IDENTITY);
        let [_, second, third] = self.boom.map(at);
        let (frame, first) = (at(self.frame), at(self.boom[0]));
        let (foot, eye) = (frame.transform_point(build::RAM[0]), first.transform_point(build::RAM[1]));
        let between = |a: DVec3, b: DVec3, thick: DVec3| {
            let way = (b - a).normalize_or(DVec3::X);
            let turn = kn_math::DQuat::from_rotation_arc(DVec3::X, way);
            (thick + DVec3::X * (b - a).length(), Pose::new(0.5 * (a + b), turn))
        };
        let middle = foot + (eye - foot).normalize_or(DVec3::X) * 1.1;
        let mut out =
            vec![between(foot, middle, DVec3::new(0.0, 0.17, 0.17)), between(middle, eye, DVec3::new(0.0, 0.10, 0.10))];
        if !self.parted {
            let [head, tail] = build::CHAIN;
            // It ends on its anchor, a little inside the section's own end.
            let head = head - DVec3::X * 0.02;
            out.push(between(second.transform_point(head), third.transform_point(tail), DVec3::new(0.0, 0.03, 0.08)));
        }
        out
    }

    /// Puts its levers at `to`.
    pub const fn hold(&mut self, to: Levers) {
        self.levers = to;
    }

    fn motion(&self, n: usize) -> (f64, f64) {
        match self.joints.get(n).and_then(|&j| self.world.joint_motion(j)) {
            Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
            Some(JointMotion::Sliding { travel, rate }) => (travel.value(), rate.value()),
            _ => (0.0, 0.0),
        }
    }

    /// Whether its limiter holds it back now.
    const fn limited(&self) -> bool {
        !self.bypassed && self.cut_in
    }

    /// Moves its valves toward its levers, as far as its limiter lets it, and gives how far they stand open.
    fn valves(&mut self, boom: f64, reach: f64) -> [f64; 2] {
        for (open, to) in self.open.iter_mut().zip([boom, reach]) {
            *open += (to - *open).clamp(-DT / OPENS, DT / OPENS);
        }
        self.open
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let Levers { mut boom, mut reach, mut tilt, feet, sway, go } = self.levers;
        if self.limited() {
            (boom, reach, tilt) = (boom.max(0.0), reach.min(0.0), tilt.max(0.0));
        }
        let [boom, reach] = self.valves(boom, reach);
        let [lifts, grows, tilts, stands, leans, drives] = SPEEDS;
        let [ram, push, hold, foot, side] = RAMS;
        let (angle, turning) = self.motion(0);
        let by = arm(angle);
        let (tips, _) = self.motion(3);
        let commanded = tilt * tilts;
        // The slave cylinder gives the forks back what the boom turns them by; without it they keep their angle to the boom.
        let turns = if self.burst {
            self.level = angle + tips;
            turning + commanded
        } else {
            self.level += commanded * DT;
            commanded - 4.0 * (angle + tips - self.level)
        };
        let (stiff, strength) = CHAINS;
        let (second, third) = (self.motion(1).0, self.motion(2).0);
        let chains = if self.parted {
            ExternalKind::Compliant { stiffness: stiff, damping: 6e4, position: 0.0, least: 0.0, most: 0.0 }
        } else {
            ExternalKind::Compliant {
                stiffness: stiff,
                damping: 6e4,
                position: second - third,
                least: -f64::MAX,
                most: f64::MAX,
            }
        };
        let turned = if go == 0.0 { 0.0 } else { -go * drives / build::WHEEL.0 };
        self.parks = if go == 0.0 { BRAKE } else { DRIVE };
        let wheel = row(self.parks, turned);
        let kinds = [
            row(ram * by, cushioned(boom * lifts / by, angle, build::SWINGS)),
            row(push, cushioned(reach * grows, self.motion(1).0, [0.0, build::OUT])),
            chains,
            row(hold, turns),
            row(side, sway * leans),
            row(foot, feet * stands),
            row(foot, feet * stands),
            wheel,
            wheel,
            wheel,
            wheel,
        ];
        for (id, kind) in self.rows.into_iter().zip(kinds) {
            self.world.set_external_row(id, kind);
        }
        self.world.step();
        self.chain = self.rows.get(2).and_then(|r| self.world.external_row_force(*r)).unwrap_or(0.0).abs();
        self.parted |= self.chain > strength;
        let carried = self.joints.get(5).and_then(|j| self.world.joint_load(*j)).map_or(0.0, |l| -l.force.y);
        let [rear, _] = &mut self.rear;
        *rear += (carried - *rear) * (4.0 * DT);
        let [now, empty] = self.rear;
        self.cut_in = now < if self.cut_in { HEAVY } else { LIGHT } * empty;
    }

    /// One 60 fps frame of four steps.
    pub fn frame(&mut self) {
        (0..4).for_each(|_| self.step());
    }

    /// Runs `seconds` with its levers at `to`, and lets them go.
    pub fn run(&mut self, to: Levers, seconds: f64) {
        self.levers = to;
        let steps = (0..).take_while(|n| f64::from(*n) * DT < seconds - 0.5 * DT).count();
        (0..steps).for_each(|_| self.step());
        self.levers = Levers::default();
    }

    /// Lets it settle on its tyres and takes what its rear axle carries for its empty load, its load's own share added back.
    fn settle(&mut self, lost: f64) {
        self.run(Levers::default(), 2.0);
        let [now, empty] = &mut self.rear;
        *empty = *now + lost;
    }

    /// Cuts the chains through.
    pub const fn cut(&mut self) {
        self.parted = true;
    }

    /// Where its load lies in its carriage's axes, m.
    fn lies(&self) -> Option<DVec3> {
        let (head, load) = (self.world.pose(self.carriage)?, self.world.pose(self.pallet?)?);
        Some(head.inverse().transform_point(load.position))
    }

    /// What it shows now.
    #[must_use]
    pub fn shown(&self) -> Shown {
        let (angle, second, third) = (self.motion(0).0, self.motion(1).0, self.motion(2).0);
        let at = |b: BodyId| self.world.pose(b).unwrap_or(Pose::IDENTITY);
        let (frame, head) = (at(self.frame), at(self.carriage));
        let heel = head.transform_point(build::HEEL);
        let on = self.lies().is_none_or(|l| (0.0..build::FORK.x + 0.1).contains(&l.x) && l.y > -0.5 && l.z.abs() < 0.6);
        let along = head.rotation * DVec3::X;
        let up = frame.rotation * DVec3::Y;
        Shown {
            boom: [angle.to_degrees(), second + third, third],
            forks: [heel.y, heel.x - frame.transform_point(build::AXLE).x],
            tilt: libm::asin(along.y.clamp(-1.0, 1.0)).to_degrees(),
            rear: (1e-3 * self.rear[0], self.limited()),
            chains: (1e-3 * self.chain, self.parted),
            leans: libm::atan2(up.z, up.y).to_degrees(),
            on,
            over: up.y < 0.9,
        }
    }
}

#[cfg(test)]
mod tests;
