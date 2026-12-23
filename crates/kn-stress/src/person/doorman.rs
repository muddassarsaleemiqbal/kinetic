//! A worker at a cab's door: standing before it, the right hand reaches the outside handle, pulls it until the latch lets go,
//! draws the door open past their side by it, swings it shut again hard enough to beat its seals, and lets go as it closes
//! (`person-motion-interaction.md` §2.2, §3.1 step 1; `kn_couple_impact::closure`). Its lock on, the handle turns, the door
//! stays shut and the hand gives up. All that moves the door is the hand's grasp of the handle's bar, within its strength.

use kn_couple_impact::Closure;
use kn_couple_impact::closure::{Fit, Lever};
use kn_couple_person::hands::Grasp;
use kn_couple_person::{Person, Posture};
use kn_impact::{Catch, Handle, Latch, Opening, Seal};
use kn_math::{DQuat, DVec3, det};
use kn_person::body::skeleton::Side;
use kn_person::body::{Build, Layout};
use kn_person::interact::reach::Grip;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Pose, Shape, World};
use kn_units::{KilogramsPerCubicMeter, Meters, Newtons, NewtonsPerMeter, Radians};

use super::walker::SiteError;

/// The door: thick, high and across, m, its mass, kg, and how high its middle stands, m.
const DOOR: (DVec3, f64, f64) = (DVec3::new(0.04, 1.0, 0.8), 25.0, 1.0);
/// Its hinge line ahead of the ankles and to their right, m: they stand beside where its edge swings.
const HINGE: (f64, f64) = (0.57, 0.88);
/// The handle's pivot from the hinge across the door, m, and out of its skin.
const PIVOT: (f64, f64) = (0.52, 0.07);
/// How far the hand opens it, rad.
const OPEN: f64 = 0.45;
/// The hand's pull on a door handle, N (`docs/decisions.md` §450).
const PULL: f64 = 150.0;
/// The most it means to pull at a handle that does not give, N: at a metre's height, 80 kg over its feet with 0.12 m to its
/// toes goes over at 94.
const TRY: f64 = 85.0;
/// What it pulls with, knowing the handle, to keep it against its stop, N: the spring there is 69 N at the fingers.
const KEEP: f64 = 75.0;
/// What it comes to push the door shut with, N.
const SHOVE: f64 = 60.0;
/// The torso's most lean after the handle, rad.
const LEAN: f64 = 0.4;
/// How near the handle the hand closes on it, m.
const CLOSES: f64 = 0.06;
/// Steps it reaches, pulls the handle, opens the door, holds it, swings it shut over, and rests between tries.
const REACH: u32 = 360;
const TAKE: u32 = 180;
const DRAW: u32 = 480;
const HOLD: u32 = 60;
const SHUT: u32 = 180;
const REST: u32 = 300;
/// The door is out of its latch once it stands this far open, rad.
const LEAVE: f64 = 0.02;

/// What the hand does with the door.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Task {
    /// Nothing, the arm hanging.
    Rest,
    /// Reaches for the handle.
    Reach,
    /// Pulls the handle.
    Pull,
    /// Draws the door open.
    Open,
    /// Holds it open.
    Hold,
    /// Swings it shut.
    Shut,
}

/// How the door stands.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Doorway {
    /// What the hand does.
    pub task: Task,
    /// How far the door stands open and the handle is turned, rad.
    pub open: [f64; 2],
    /// The hand's pull on the handle, N, and the most it has been.
    pub pull: [f64; 2],
    /// The catch on the striker.
    pub on: Catch,
    /// Whether it is locked.
    pub locked: bool,
    /// How often it has been opened, swung shut, and refused.
    pub count: [u32; 3],
}

/// A worker and their door.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Doorman {
    /// The body.
    pub person: Person,
    /// The door.
    pub closure: Closure,
    hinge: DVec3,
    task: Task,
    steps: u32,
    grasp: Option<Grasp>,
    /// The last place the arm could reach: how far open the door and turned the handle.
    reached: [f64; 2],
    most: f64,
    count: [u32; 3],
}

/// From 0 to 1 over `of` steps with no jerk at either end.
fn eased(k: u32, of: u32) -> f64 {
    let s = (f64::from(k) / f64::from(of)).min(1.0);
    s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)
}

impl Doorman {
    /// A worker standing at `at` (the ground point between the ankles, on a level floor) facing the shut door, +x, in
    /// collision group `group`, the door and its posts in `door`.
    ///
    /// # Errors
    ///
    /// A body or joint the world refuses.
    pub fn new(world: &mut World, at: DVec3, [group, door]: [u32; 2]) -> Result<Self, SiteError> {
        let person = Person::spawn(world, Layout::standing(Build::REFERENCE), Pose::at(at), DVec3::Y, group)
            .map_err(|_| SiteError)?;
        let (size, mass, high) = DOOR;
        let hinge = at + DVec3::new(HINGE.0, high, HINGE.1);
        let middle = hinge - DVec3::Z * (0.5 * size.z);
        // Two posts, a head and a sill round it.
        let (w, h) = (0.5 * size.z + 0.054, 0.5 * size.y + 0.054);
        let mut post = |size: DVec3, off: DVec3| -> Result<BodyId, SiteError> {
            let desc = BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(middle + off));
            let id = world.add_body(&desc).map_err(|_| SiteError)?;
            world.set_group(id, door);
            Ok(id)
        };
        let frame = post(DVec3::new(0.1, high + h - 0.05, 0.1), DVec3::new(0.0, 0.5 * (h - 0.05 - high), w))?;
        post(DVec3::new(0.1, high + h - 0.05, 0.1), DVec3::new(0.0, 0.5 * (h - 0.05 - high), -w))?;
        post(DVec3::new(0.1, 0.1, 2.0 * w + 0.1), DVec3::Y * h)?;
        post(DVec3::new(0.1, 0.1, 2.0 * w - 0.1), DVec3::Y * -h)?;
        let light = Material { density: KilogramsPerCubicMeter::new(mass / size.element_product()), ..Material::STEEL };
        let panel =
            world.add_body(&BodyDesc::dynamic(Shape::cuboid(size), light, Pose::at(middle))).map_err(|_| SiteError)?;
        world.set_group(panel, door);
        let limits = Some([Radians::new(0.0), Radians::new(1.2)]);
        let on_frame = world.pose(frame).ok_or(SiteError)?.inverse().transform_point(hinge);
        let desc = JointDesc::new(JointKind::Hinge { limits }, on_frame, DVec3::Z * (0.5 * size.z), DVec3::Y);
        let turns = world.add_joint(frame, panel, &desc).map_err(|_| SiteError)?;
        // As the testing machine's car door (`crate::damage`).
        let opening = Opening {
            door: [Meters::new(size.z), Meters::new(size.y)],
            gap: Meters::new(0.004),
            edge: Meters::new(0.05),
            stiffness: NewtonsPerMeter::new(1e6),
            crumple: Newtons::new(10e3),
            friction: 0.4,
        };
        let fit = Fit {
            pivot: DVec3::new(-0.5 * size.x - PIVOT.1, 0.0, 0.5 * size.z - PIVOT.0),
            along: DVec3::NEG_Z,
            out: DVec3::NEG_X,
            group,
        };
        let lever = Lever::hang(world, panel, Handle::CAR, fit).map_err(|_| SiteError)?;
        let mut closure = Closure::new((frame, DVec3::Z), turns, Latch::CAR, opening);
        (closure.lever, closure.seal) = (Some(lever), Some(Seal::CAR));
        let (task, count) = (Task::Rest, [0; 3]);
        Ok(Self { person, closure, hinge, task, steps: 0, grasp: None, reached: [0.0; 2], most: 0.0, count })
    }

    /// Locks the door, or unlocks it.
    pub fn lock(&mut self) {
        if let Some(lever) = &mut self.closure.lever {
            lever.locked = !lever.locked;
        }
    }

    /// How it stands.
    #[must_use]
    pub fn read(&self, world: &World) -> Doorway {
        let lever = self.closure.lever;
        Doorway {
            task: self.task,
            open: [self.closure.swung(world).value(), lever.map_or(0.0, |l| l.turned(world).value())],
            pull: [self.grasp.map_or(0.0, |g| g.force(world).length()), self.most],
            on: self.closure.on,
            locked: lever.is_some_and(|l| l.locked),
            count: self.count,
        }
    }

    /// Where the fingers are with the door open by `door` and the handle turned by `handle`.
    fn fingers(&self, door: f64, handle: f64) -> DVec3 {
        let grip = Handle::CAR.grip.value();
        let on_door = DVec3::new(-0.5 * DOOR.0.x - PIVOT.1, 0.0, -PIVOT.0)
            + DVec3::new(-det::sin(handle), 0.0, -det::cos(handle)) * grip;
        self.hinge + DQuat::from_rotation_y(door) * on_door
    }

    /// Goes on to `task`.
    const fn turn_to(&mut self, task: Task) {
        self.task = task;
        self.steps = 0;
    }

    /// Lets go of the handle and rests, `counted` in [`Doorway::count`].
    fn let_go(&mut self, world: &mut World, counted: usize) {
        if let Some(g) = self.grasp.take() {
            g.release(world);
        }
        if let Some(c) = self.count.get_mut(counted) {
            *c += 1;
        }
        self.turn_to(Task::Rest);
    }

    /// Before the world's step: the latch, what the hand does next, and the body's drives.
    pub fn control(&mut self, world: &mut World) {
        let _ = self.closure.prepare(world);
        let [open, turned] = self.read(world).open;
        let throw = Handle::CAR.throw.value();
        // The hand asks for a little more than the handle's stop, so that it pulls against it.
        let k = self.steps;
        let (door, handle) = match self.task {
            Task::Rest | Task::Reach => (0.0, 0.0),
            Task::Pull => (0.0, 1.3 * throw * eased(k, TAKE)),
            Task::Open => (OPEN * eased(k, DRAW), throw * (1.0 - eased(k, HOLD))),
            Task::Hold => (OPEN, 0.0),
            Task::Shut => {
                let s = f64::from(k) / f64::from(SHUT);
                (OPEN * (1.0 - s * s), 0.0)
            }
        };
        match self.task {
            Task::Rest if k >= REST => self.turn_to(Task::Reach),
            Task::Reach => self.close_on(world),
            Task::Pull if open > LEAVE => {
                self.count[0] += 1;
                self.turn_to(Task::Open);
            }
            Task::Pull if k >= 2 * TAKE && turned > 0.9 * throw => self.let_go(world, 2),
            Task::Open if k >= DRAW => self.turn_to(Task::Hold),
            Task::Hold if k >= HOLD => self.turn_to(Task::Shut),
            Task::Shut if self.closure.on == Catch::Full || k >= 2 * SHUT => self.let_go(world, 1),
            _ => {}
        }
        if let Some(g) = &self.grasp {
            self.most = self.most.max(g.force(world).length());
        }
        let mut posture = self.person.balance_posture(world, DVec3::X);
        if self.task != Task::Rest {
            // Past what the arm can do, it stays where it last could.
            if self.reach(world, [door, handle], &mut posture) {
                self.reached = [door, handle];
            } else {
                let _ = self.reach(world, self.reached, &mut posture);
            }
        }
        // The arm pulls as hard as they mean it to: harder and harder at a handle that does not give, then as it takes to keep.
        let effort = match self.task {
            Task::Rest | Task::Reach | Task::Hold => 0.0,
            Task::Shut => -SHOVE * (f64::from(k) / f64::from(SHUT)).min(1.0),
            Task::Pull => TRY * (f64::from(k) / f64::from(2 * TAKE)).min(1.0),
            Task::Open => KEEP * (1.0 - eased(k, 24)),
        };
        if let Some(at) = self.person.grip_point(world, Side::Right)
            && self.grasp.is_some()
        {
            let back = DQuat::from_rotation_y(open) * DVec3::X;
            let [_, right] = &mut posture.hands;
            *right = Some((at, back * effort));
        }
        self.person.hold(world, &posture);
        self.steps = self.steps.saturating_add(1);
    }

    /// Sets the arm in `posture` to the handle as it is with the door open by `door` and it turned by `handle`. Whether it can.
    fn reach(&mut self, world: &World, [door, handle]: [f64; 2], posture: &mut Posture) -> bool {
        let hand = DQuat::from_rotation_y(door) * DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let grip = Grip { point: self.fingers(door, handle), hand };
        let lean = Radians::new(LEAN);
        if self.grasp.is_some() {
            self.person.reach_posture(world, Side::Right, &grip, lean, posture).is_ok()
        } else {
            self.person.free_reach_posture(world, Side::Right, &grip, lean, posture).is_ok()
        }
    }

    /// Takes hold of the handle once the hand is at it.
    fn close_on(&mut self, world: &mut World) {
        let Some(lever) = self.closure.lever else { return };
        let (Some(at), Some(hand)) = (lever.grip(world), self.person.grip_point(world, Side::Right)) else { return };
        if at.distance(hand) < CLOSES
            && let Ok(grasp) = self.person.grasp(world, Side::Right, lever.bar, at, [PULL; 3])
        {
            self.grasp = Some(grasp);
            self.turn_to(Task::Pull);
        } else if self.steps >= 4 * REACH {
            self.turn_to(Task::Rest);
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_impact::Catch;
    use kn_math::DVec3;
    use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};

    use super::{Doorman, Task};

    /// The hand opens the door by its handle and shuts it on its full catch again, and again; locked, the handle turns to its
    /// stop and the door stays shut. The worker stands throughout. The handle starts at 48 N (`kn_impact::handle`) and the hand
    /// never gives more than its 150 N an axis.
    #[test]
    fn a_worker_opens_and_shuts_a_door_until_it_is_locked() {
        let mut world = World::new(Settings::default());
        let floor = Shape::cuboid(DVec3::new(6.0, 1.0, 6.0));
        world.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::Y * -0.5))).unwrap();
        let mut d = Doorman::new(&mut world, DVec3::ZERO, [1, 2]).unwrap();
        let mut widest = 0.0_f64;
        for _ in 0..240 * 12 {
            d.control(&mut world);
            world.step();
            widest = widest.max(d.read(&world).open[0]);
        }
        let now = d.read(&world);
        assert!(now.count[0] >= 2 && now.count[1] >= 1 && widest > 0.4, "{now:?} {widest}");
        assert!(now.pull[1] > 45.0, "{now:?}");
        while d.read(&world).task != Task::Rest {
            d.control(&mut world);
            world.step();
        }
        d.lock();
        let before = d.read(&world).count;
        for _ in 0..240 * 5 {
            d.control(&mut world);
            world.step();
            let now = d.read(&world);
            assert!(now.open[0] < 0.01 && now.on == Catch::Full, "{now:?} {:?}", d.person.pelvis(&world));
        }
        let now = d.read(&world);
        assert!(now.count[2] > before[2] && now.count[0] == before[0], "{now:?}");
        assert!(d.person.pelvis(&world).unwrap().y > 0.8);
    }
}
