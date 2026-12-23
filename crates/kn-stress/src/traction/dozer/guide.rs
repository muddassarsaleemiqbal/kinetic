//! The dozer's blade on a laser (`docs/decisions.md` §1017): a rotating laser on a tripod beside the lane, a receiver on a mast that stands on the blade, and a valve that lifts and drops the
//! blade by what the receiver reads, whatever the hull under it does.
//!
//! Switched on, the receiver is slid up or down its mast until the beam crosses its middle: where the edge stands then is the grade. After that the valve takes the blade up while the beam is over the
//! strip's middle and down while it is under it, and for some seconds more the way the beam left its strip. The blade's lever then moves the receiver on its mast, and so the grade. Without the beam the blade stays where it was, and the panel says so.

pub use kn_couple_sensors::Beam;
use kn_couple_sensors::{Finder, Laser, Mount};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::Seconds;

/// How far off its middle the beam opens the valve in full, m, and how little leaves it shut.
const FULL: f64 = 0.08;
const DEAD: f64 = 0.003;
/// How far from its middle the beam must have been last for it to have run off the strip's end, m, and how long the valve goes on after it, s.
const SEEKS: (f64, f64) = (0.06, 5.0);
/// How far the receiver slides on its mast over the blade's edge, m.
const MAST: [f64; 2] = [1.9, 3.6];
/// How fast a hand on the blade's lever moves the receiver on its mast, m/s: the grade goes the lever's way.
const MOVES: f64 = 0.05;
/// How high the laser's head stands on its tripod, m.
const HEAD: f64 = 2.6;

/// What the guide shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Guided {
    /// What the laser does.
    pub beam: Beam,
    /// Whether the valve is the guide's.
    pub on: bool,
    /// How far under the grade the blade is, m; none without the beam.
    pub low: Option<f64>,
}

/// The laser, its receiver and the valve.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Guide {
    /// The laser on its tripod.
    laser: Laser,
    finder: Finder,
    /// The blade's edge's middle in the blade's axes, which the mast stands over.
    edge: DVec3,
    on: bool,
    /// Where the beam was last, m over the strip's middle, and for how long it has been gone, s.
    last: (f64, f64),
}

impl Guide {
    /// A laser at `foot` on the ground, and a mast on `blade` over its edge's middle, `edge` in its axes. `None` if the tripod cannot be set up.
    pub(super) fn new(world: &mut World, foot: DVec3, (blade, edge): (BodyId, DVec3)) -> Option<Self> {
        let size = DVec3::new(0.18, 0.24, 0.18);
        let head = BodyDesc::fixed(Shape::cuboid(size), Material::ALUMINIUM, Pose::at(foot + DVec3::Y * HEAD));
        let head = world.add_body(&head).ok()?;
        let finder = Finder::new(Mount::at(blade, edge + DVec3::Y * MAST[0]));
        Some(Self { laser: Laser::new(Mount::at(head, DVec3::ZERO), 17), finder, edge, on: false, last: (0.0, 0.0) })
    }

    /// Switches it on with the blade's edge where it is as the grade, or off. Whether it is on: it cannot be while the beam does not reach its mast.
    pub(super) fn switch(&mut self, world: &World, on: bool) -> bool {
        self.on = on
            && self.finder.off(world, &self.laser).is_some_and(|off| {
                let up = self.finder.mount.pose.position.y - self.edge.y + off;
                let slides = (MAST[0]..=MAST[1]).contains(&up);
                if slides {
                    self.finder.mount.pose.position.y = self.edge.y + up;
                }
                slides
            });
        self.on
    }

    /// Kicks a leg of the tripod: its head comes down by a centimetre and leans; or sets it up again.
    pub(super) fn kick(&mut self) {
        if self.laser.beam() == Beam::Knocked {
            self.laser.set_up();
        } else {
            let pose = &mut self.laser.mount.pose;
            pose.position.y -= 0.01;
            pose.rotation = kn_math::DQuat::from_rotation_z(0.012) * pose.rotation;
        }
    }

    /// The laser's head and its receiver, for whoever draws them.
    pub(super) fn places(&self, world: &World) -> Option<[Pose; 2]> {
        let at = |m: &Mount| Some(m.motion(world)?.0);
        Some([at(&self.laser.mount)?, at(&self.finder.mount)?])
    }

    /// Follows a step, a hand holding the blade's lever at `lever`: how far the valve stands open, up positive; none while the blade is not its own.
    pub(super) fn step(&mut self, world: &World, own: &[BodyId], lever: f64, dt: f64) -> Option<f64> {
        if self.on {
            let mast = &mut self.finder.mount.pose.position.y;
            *mast = (*mast - MOVES * lever.clamp(-1.0, 1.0) * dt).clamp(self.edge.y + MAST[0], self.edge.y + MAST[1]);
        }
        self.laser.step(world, Seconds::new(dt));
        self.finder.step(world, &self.laser, own, |_, _| 1.0);
        self.last = match self.finder.read() {
            Some(low) => (low, 0.0),
            None => (self.last.0, self.last.1 + dt),
        };
        if !self.on {
            return None;
        }
        let (last, gone) = self.last;
        // Off its end, it seeks the beam where it went; hidden from it, it holds.
        let low = match gone {
            0.0 => last,
            _ if last.abs() > SEEKS.0 && gone < SEEKS.1 => FULL.copysign(last),
            _ => 0.0,
        };
        Some(if low.abs() < DEAD { 0.0 } else { (low / FULL).clamp(-1.0, 1.0) })
    }

    /// What it shows.
    pub(super) const fn shows(&self) -> Guided {
        Guided { beam: self.laser.beam(), on: self.on, low: self.finder.read() }
    }
}
