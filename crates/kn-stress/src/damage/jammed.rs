//! The testing machine's car door (`damage-wear-impacts.md` §6): a 25 kg door hung in its frame, whose head a ram racks along
//! towards the latch 5 mm at a time. After each a hand takes the handle and pulls; the door swings out and is pushed shut
//! again, until the frame has pinched it. Then a pry bar at its latch's edge pulls harder and harder until it comes out.

use kn_couple_impact::Closure;
use kn_impact::{Latch, Opening};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Newtons, NewtonsPerMeter, Radians};

/// The door: across, high and thick, m, and its mass, kg; how high its middle stands, m.
const DOOR: (DVec3, f64) = (DVec3::new(1.0, 1.1, 0.05), 25.0);
const MIDDLE: f64 = 1.0;
/// What the ram racks the head by at a time, m, and how long each try takes, frames.
const RACK: f64 = 0.005;
const TRY: u32 = 120;
/// The hand's pull and its push shut, N, and how much harder the bar pulls each second, N.
const HAND: f64 = 200.0;
const SHUT: f64 = -40.0;
const BAR: f64 = 500.0;
/// How far open counts as opened, rad.
const OPENED: f64 = 0.4;

/// How the door stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hung {
    /// How far its frame's head has been racked, m.
    pub racked: f64,
    /// The room its diagonal has left, m: pinched under nothing.
    pub room: f64,
    /// The frame's pinch, N.
    pub pinch: f64,
    /// How far it stands open, rad.
    pub open: f64,
    /// The pull on it, N.
    pub pull: f64,
    /// The bar's pull that brought it out, N, once it has.
    pub pried: Option<f64>,
}

/// The door in its frame.
pub struct CarDoor {
    world: World,
    door: BodyId,
    closure: Closure,
    racked: f64,
    frames: u32,
    opened: bool,
    pull: f64,
    bar: Option<f64>,
    pried: Option<f64>,
}

impl CarDoor {
    /// The door shut in a square frame; `None` only if the world would not take it.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let (size, mass) = DOOR;
        let fixed = |size: DVec3, at: DVec3| BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at));
        world.add_body(&fixed(DVec3::new(3.0, 0.2, 2.0), DVec3::Y * -0.1)).ok()?;
        // The frame: its sill, its two posts and its head, behind the door's face.
        let mut frame = |size: DVec3, at: DVec3| {
            let id = world.add_body(&fixed(size, at)).ok()?;
            world.set_group(id, 1);
            Some(id)
        };
        let (w, h) = (0.5 * size.x + 0.052, 0.5 * size.y + 0.052);
        let sill = frame(DVec3::new(2.0 * w + 0.1, 0.1, 0.1), DVec3::Y * (MIDDLE - h))?;
        frame(DVec3::new(2.0 * w + 0.1, 0.1, 0.1), DVec3::Y * (MIDDLE + h))?;
        for x in [-w, w] {
            frame(DVec3::new(0.1, 2.0 * h - 0.1, 0.1), DVec3::new(x, MIDDLE, 0.0))?;
        }
        let density = KilogramsPerCubicMeter::new(mass / size.element_product());
        let light = Material { density, ..Material::STEEL };
        let door = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), light, Pose::at(DVec3::Y * MIDDLE))).ok()?;
        world.set_group(door, 1);
        let limits = Some([Radians::new(0.0), Radians::new(1.2)]);
        let edge = DVec3::X * (0.5 * size.x);
        let desc = JointDesc::new(JointKind::Hinge { limits }, edge + DVec3::Y * h, edge, DVec3::Y);
        let hinge = world.add_joint(sill, door, &desc).ok()?;
        // A 2 mm shut line; the stiffness, the crumpling and the friction are estimates for pressed steel on steel.
        let opening = Opening {
            door: [Meters::new(size.x), Meters::new(size.y)],
            gap: Meters::new(0.002),
            edge: Meters::new(0.05),
            stiffness: NewtonsPerMeter::new(1e6),
            crumple: Newtons::new(10e3),
            friction: 0.4,
        };
        let closure = Closure::new((sill, DVec3::X), hinge, Latch::CAR, opening);
        let (racked, frames, opened, pull) = (0.0, 0, false, 0.0);
        Some(Self { world, door, closure, racked, frames, opened, pull, bar: None, pried: None })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 60 fps frame of the test.
    pub fn frame(&mut self) {
        if self.pried.is_none() && self.bar.is_none() && self.frames.is_multiple_of(TRY) {
            if self.frames > 0 && !self.opened {
                self.bar = Some(HAND);
            } else {
                self.opened = false;
                if self.frames > 0 {
                    self.racked += RACK;
                    self.closure.rack(Meters::new(RACK));
                }
            }
        }
        self.frames += 1;
        for _ in 0..4 {
            self.step();
        }
    }

    /// One step: the hand or the bar pulls until the door is out, then pushes it shut for the next try.
    fn step(&mut self) {
        let open = self.closure.swung(&self.world).value();
        if open > OPENED {
            self.opened = true;
            if let Some(bar) = self.bar.take() {
                self.pried = Some(bar);
            }
        }
        if let Some(bar) = &mut self.bar {
            *bar += BAR * self.world.settings().step.value();
        }
        self.closure.handle = !self.opened;
        self.pull = match (self.opened, self.pried) {
            (_, Some(_)) => 0.0,
            (true, None) => SHUT,
            (false, None) => self.bar.unwrap_or(HAND),
        };
        let _ = self.closure.prepare(&mut self.world);
        if let Some(pose) = self.world.pose(self.door) {
            let at = pose.position - pose.rotation * DVec3::X * (0.5 * DOOR.0.x);
            self.world.apply_force(self.door, pose.rotation * DVec3::Z * self.pull, at);
        }
        self.world.step();
    }

    /// How it stands.
    #[must_use]
    pub fn standing(&self) -> Hung {
        let (opening, corners) = (&self.closure.opening, self.closure.corners);
        Hung {
            racked: self.racked,
            room: opening.room(corners).value(),
            pinch: opening.pinch(corners).value(),
            open: self.closure.swung(&self.world).value(),
            pull: self.pull,
            pried: self.pried,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{CarDoor, TRY};

    /// The hand opens it square and with its frame racked by 5 mm; by 10 mm its diagonal is 1.1 mm short and 0.42 kN holds it,
    /// more than the hand, and the bar brings it out with a little over that.
    #[test]
    fn the_door_opens_by_hand_until_its_frame_has_racked() {
        let mut door = CarDoor::new().unwrap();
        for _ in 0..TRY * 10 {
            door.frame();
        }
        let now = door.standing();
        assert!((now.racked - 0.010).abs() < 1e-9 && now.room < 0.0, "{now:?}");
        let held = 0.4 * now.pinch;
        assert!(now.pried.is_some_and(|p| p > held && p < held + 150.0), "{now:?} against {held}");
        assert!(now.open > 0.4, "{now:?}");
    }
}
