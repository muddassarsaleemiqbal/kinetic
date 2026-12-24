//! The testing machine's car door (`damage-wear-impacts.md` §6): a 25 kg door hung in its frame, whose head a ram racks along
//! towards the latch 5 mm at a time. After each a hand takes the handle and pulls; the door swings out and is pushed shut
//! again, until the frame has pinched it. Then a pry bar at its latch's edge pulls harder and harder until it comes out.
//!
//! The frame's posts stand on pins, and its head on theirs, so the whole of it leans. A side window is bonded into it behind the door, between two posts ([`Racked`]): it stays in one piece for a while
//! after the door has jammed, since its bead lets the frame lean a millimetre at each edge, and then it dices all at once.

use kn_couple_impact::{Closure, Racked};
use kn_impact::glazing::{Kind, Pane};
use kn_impact::{Glazing, Latch, Opening, Rebate};
use kn_math::DVec3;
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointDesc, JointKind, Material, Pose, RowSide, Settings, Shape,
    World,
};
use kn_units::{KilogramsPerCubicMeter, Meters, Newtons, NewtonsPerMeter, Pascals, Radians};

use super::rams::ram;

/// The door: across, high and thick, m, and its mass, kg; how high its middle stands, m.
const DOOR: (DVec3, f64) = (DVec3::new(1.0, 1.1, 0.05), 25.0);
const MIDDLE: f64 = 1.0;
/// What the ram racks the head by at a time, m, and how long each try takes, frames.
const RACK: f64 = 0.005;
const TRY: u32 = 120;
/// How long after the ram sets off the hand pulls, frames.
const STANDS: u32 = 30;
/// How fast the ram moves the head, m/s, how it closes on where it is to be, 1/s, and its push, N; and the furthest it racks it, m.
const RAM: (f64, f64, f64) = (0.05, 20.0, 60e3);
const FURTHEST: f64 = 0.030;
/// The side window's pane: across, high and thick, m, and the gap its bead gives at each edge, m (an estimate).
const WINDOW: DVec3 = DVec3::new(0.70, 0.45, 0.004);
const BEAD: f64 = 0.001;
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
    /// The shear its frame leans by, rad, and whether its side window is whole.
    pub window: (f64, bool),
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
    /// The frame's head, where it stood, and the ram on it.
    head: (BodyId, DVec3, ExternalRowId),
    /// How far its closure has been told that its frame is racked, m.
    told: f64,
    /// The side window's corners, its glass and the body that shows it.
    window: (Racked, Glazing, Option<BodyId>),
}

impl CarDoor {
    /// The door shut in a square frame; `None` only if the world would not take it.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let (size, mass) = DOOR;
        let fixed = |size: DVec3, at: DVec3| BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at));
        world.add_body(&fixed(DVec3::new(6.0, 0.2, 5.0), DVec3::new(0.6, -0.1, 0.4))).ok()?;
        // The frame: its sill, three posts on pins in it and its head on their tops, behind the door's face.
        let (w, h) = (0.5 * size.x + 0.052, 0.5 * size.y + 0.052);
        let beyond = w + WINDOW.x + 0.12;
        let long = DVec3::new(w + beyond + 0.1, 0.1, 0.1);
        let middle = 0.5 * (beyond - w);
        let sill = world.add_body(&fixed(long, DVec3::new(middle, MIDDLE - h, 0.0))).ok()?;
        world.set_group(sill, 1);
        let mut moves = |size: DVec3, at: DVec3| {
            let id = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, Pose::at(at))).ok()?;
            world.set_group(id, 1);
            Some(id)
        };
        let stood = DVec3::new(middle, MIDDLE + h, 0.0);
        let head = moves(long, stood)?;
        let feet = [-w, w, beyond];
        let [a, b, c] = feet.map(|x| moves(DVec3::new(0.1, 2.0 * h - 0.1, 0.1), DVec3::new(x, MIDDLE, 0.0)));
        let posts = [a?, b?, c?];
        for (post, x) in posts.into_iter().zip(feet) {
            let pin = |to: DVec3, from: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, to, from, DVec3::Z);
            let along = DVec3::X * (x - middle);
            world.add_joint(sill, post, &pin(along, DVec3::Y * -h)).ok()?;
            world.add_joint(post, head, &pin(DVec3::Y * h, along)).ok()?;
        }
        let side = [RowSide::Body { body: head, force: DVec3::NEG_X, point: stood, moment: DVec3::ZERO }];
        let ram = world.add_external_row(&side, ExternalKind::Bounded { cap: RAM.2, slope: 0.0, rate: 0.0 }).ok()?;
        let window = window(&mut world, (posts[1], posts[2], head), (0.5 * (w + beyond), MIDDLE + h - 0.06))?;
        let density = KilogramsPerCubicMeter::new(mass / size.element_product());
        let light = Material { density, ..Material::STEEL };
        let door = world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), light, Pose::at(DVec3::Y * MIDDLE))).ok()?;
        world.set_group(door, 1);
        let limits = Some([Radians::new(0.0), Radians::new(1.2)]);
        let edge = DVec3::X * (0.5 * size.x);
        let desc = JointDesc::new(JointKind::Hinge { limits }, edge + DVec3::new(-middle, h, 0.0), edge, DVec3::Y);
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
        Some(Self {
            world,
            door,
            closure,
            racked,
            frames,
            opened,
            pull,
            bar: None,
            pried: None,
            head: (head, stood, ram),
            told: 0.0,
            window,
        })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 60 fps frame of the test.
    pub fn frame(&mut self) {
        let due = self.frames.is_multiple_of(TRY);
        if self.pried.is_some() {
            // The door is out: the ram goes on, for the window.
            if due && self.racked < FURTHEST && self.window.2.is_some() {
                self.racked += RACK;
            }
        } else if self.bar.is_none() && due {
            if self.frames > 0 && !self.opened {
                self.bar = Some(HAND);
            } else {
                self.opened = false;
                if self.frames > 0 {
                    self.racked += RACK;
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
        self.lean();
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
        // The hand waits until the ram stands.
        let waits = self.frames % TRY < STANDS && self.bar.is_none();
        self.pull = match (self.opened, self.pried) {
            (_, Some(_)) => 0.0,
            (false, None) if waits => 0.0,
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

    /// The ram brings the head to where it is to be; the door's opening and the window lean with it.
    fn lean(&mut self) {
        let (head, stood, ram) = self.head;
        let Some(pose) = self.world.pose(head) else { return };
        let (fast, closes, push) = RAM;
        let at = stood.x - pose.position.x;
        let rate = (closes * (self.racked - at)).clamp(-fast, fast);
        let side = [RowSide::Body { body: head, force: DVec3::NEG_X, point: pose.position, moment: DVec3::ZERO }];
        let _ = self.world.set_external_row_sides(ram, &side)
            && self.world.set_external_row(ram, ExternalKind::Bounded { cap: push, slope: 0.0, rate });
        self.closure.rack(Meters::new(at - self.told));
        self.told = at;
        let (racked, glass, shown) = &mut self.window;
        racked.rack(&self.world, glass);
        if glass.pane != Pane::Intact
            && let Some(pane) = shown.take()
        {
            self.world.remove_body(pane);
        }
    }

    /// The ram that racks the frame's head and the one that opens the door and shuts it: foot and eye.
    #[must_use]
    pub fn rams(&self) -> Vec<[DVec3; 2]> {
        let (head, stood, _) = self.head;
        let (size, _) = DOOR;
        let w = 0.5 * size.x + 0.052;
        let end = DVec3::X * (0.5 * (2.0 * w + WINDOW.x + 0.22) - 0.02);
        let racks = self.world.pose(head).map(|p| p.transform_point(end));
        // By its latch's edge.
        let handle = DVec3::new(0.06 - 0.5 * size.x, 0.0, 0.5 * size.z + 0.02);
        let pulls = self.world.pose(self.door).map(|p| p.transform_point(handle));
        vec![
            ram(stood + end + DVec3::X * 0.7, racks, DVec3::NEG_X),
            ram(DVec3::new(-0.75, MIDDLE, 1.75), pulls, DVec3::NEG_Z),
        ]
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
            window: (self.window.0.lean(&self.world).map_or(0.0, |l| l.0.abs()), self.window.2.is_some()),
        }
    }
}

/// The side window between the posts `near` and `far` under the `head`, across its middle at `x` with its top at `top`: its corners, its glass and a body for it to be seen by.
fn window(
    world: &mut World,
    (near, far, head): (BodyId, BodyId, BodyId),
    (x, top): (f64, f64),
) -> Option<(Racked, Glazing, Option<BodyId>)> {
    let [across, high, thick] = WINDOW.to_array();
    let corner = |s: f64, y: f64| DVec3::new(x + 0.5 * s * across, y, 0.0);
    let at = [
        (near, corner(-1.0, top - high)),
        (far, corner(1.0, top - high)),
        (far, corner(1.0, top)),
        (near, corner(-1.0, top)),
    ];
    let m = Meters::new;
    let rebate = Rebate { size: [m(across), m(high)], thickness: m(thick), gaps: [m(BEAD); 2] };
    let racked = Racked::on(world, at, rebate)?;
    // What is seen of it is as thick as a body may be, and weighs what the pane does.
    let seen = DVec3::new(across, high, 0.01);
    let glass = Material {
        density: KilogramsPerCubicMeter::new(2_500.0 * thick / seen.z),
        // Soda-lime glass (EN 572-1): as stiff as aluminium, and brittle.
        youngs_modulus: Pascals::new(70e9),
        crushes: Some(Pascals::new(800e6)),
        ..Material::STEEL
    };
    let middle = DVec3::new(x, top - 0.5 * high, 0.0);
    let pane = world.add_body(&BodyDesc::dynamic(Shape::cuboid(seen), glass, Pose::at(middle))).ok()?;
    world.set_group(pane, 1);
    let hangs = middle - world.pose(head)?.position;
    world.add_joint(head, pane, &JointDesc::new(JointKind::Fixed, hangs, DVec3::ZERO, DVec3::X)).ok()?;
    Some((racked, Glazing::new(Kind::Toughened { dice: 15.0 }), Some(pane)))
}

#[cfg(test)]
mod tests {
    use super::{CarDoor, TRY};

    /// The hand opens it square and with its frame racked by 5 mm; by 10 mm its diagonal is 1.1 mm short and 0.42 kN holds it,
    /// more than the hand, and the bar brings it out with a little over that.
    #[test]
    fn the_door_opens_by_hand_until_its_frame_has_racked() {
        let mut door = CarDoor::new().unwrap();
        while door.standing().pried.is_none() {
            door.frame();
        }
        let now = door.standing();
        assert!((now.racked - 0.010).abs() < 1e-9 && now.room < 0.0, "{now:?}");
        let held = 0.4 * now.pinch;
        assert!(now.pried.is_some_and(|p| p > held && p < held + 150.0), "{now:?} against {held}");
        assert!(now.open > 0.4, "{now:?}");
    }

    /// The side window's posts lean by their head's travel over their 1.204 m, and its pane, bonded 0.06 m inside each post's middle, by 0.82 / 0.70 of that. Its bead's millimetre all round lets go of `2 (1/450 + 1/700)` = 7.3 mrad; from there its glass, of
    /// 28.7 GPa in shear, bears 135 MPa for 4.7 mrad more. So it stands at 10 mm of racking, 9.7 mrad, where the door is jammed, and it dices at 15, 14.6 mrad.
    #[test]
    fn the_side_window_outlasts_the_door_and_then_dices() {
        let mut door = CarDoor::new().unwrap();
        while door.standing().pried.is_none() {
            door.frame();
        }
        let jammed = door.standing();
        assert!(jammed.window.1 && (jammed.window.0 - 0.010 / 1.204 * 0.82 / 0.70).abs() < 1e-4, "{jammed:?}");
        for _ in 0..TRY * 3 {
            door.frame();
        }
        let broken = door.standing();
        assert!(!broken.window.1 && (broken.racked - 0.015).abs() < 1e-9, "{broken:?}");
        assert!(door.world().worst_loop_gap().is_none_or(|(_, gap)| gap.value() < 1e-4));
    }
}
