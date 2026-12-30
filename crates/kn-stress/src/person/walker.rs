//! A worker walking a lane over and over: standing a moment, walking its run, stopping, and stepping back to the
//! lane's start (moved there whole, standing, as a fresh lap); a 20 kg crate in both hands on a carrying lane. A
//! worker who falls gets up and walks on; one who does not is replaced by a fresh one at the start. One who
//! starts in a trench climbs out first, and again if the first try drops them back in.

mod sight;

use kn_couple_person::afar::Afar;
use kn_couple_person::hands::Grasp;
use kn_couple_person::mantle::Edge;
use kn_couple_person::{Orders, Person, Posture};
use kn_math::{DQuat, DVec3};
use kn_person::balance::fall::State;
use kn_person::body::skeleton::Side;
use kn_person::body::{Build, Layout, Segment};
use kn_person::interact::carry::{Carry, foot_load};
use kn_person::interact::reach::Grip;
use kn_person::motion::gait::Ground;
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, MetersPerSecond, Radians};

use super::boots::Mire;
use super::lane::{Lane, LaneKind};

/// The crate's mass, kg (P1's 20 kg crates).
pub const CRATE: f64 = 20.0;
/// The crate's size, m.
const CRATE_SIZE: DVec3 = DVec3::new(0.3, 0.3, 0.4);
/// Where the crate is held, ahead of the pelvis and over the ground, m: PER-13 (a)'s hold.
const HELD: DVec3 = DVec3::new(0.40, 1.0, 0.0);
/// Each grasp row's cap, N: PER-13 (a)'s.
const GRASP_CAP: f64 = 550.0;
/// The pelvis below this share of its standing height over the ground counts as a fall.
const FALLEN: f64 = 0.55;
/// Steps a worker who does not get up lies before being replaced: 20 s, and a minute in water, to sink there and drown.
const LIE: u32 = 4_800;
const LIE_WET: u32 = 14_400;
/// Steps a stop may take before the worker is moved back anyway: 5 s.
const STOP: u32 = 1_200;
/// Steps a worker may take to get out of a trench: 45 s, two tries or three; off its open end, they are down at once.
const CLIMB: u32 = 10_800;
/// Steps stood at the start before walking: 1 s.
const WAIT: u32 = 240;

/// Where a worker is in a lap.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Phase {
    /// Standing at the start, this many steps to go.
    Waiting(u32),
    /// Getting out of a trench, this many steps so far.
    Climbing(u32),
    /// Out and on their feet, this many steps to go till they walk on.
    Out(u32),
    /// Walking, this many steps so far.
    Walking(u32),
    /// Coming to a stop, this many steps so far.
    Stopping(u32),
    /// Fallen, this many steps so far.
    Fallen(u32),
}

/// A carried crate: its body and the two grasps.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Carried {
    body: BodyId,
    grasps: [Option<Grasp>; 2],
}

/// A worker on a lane.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Walker {
    /// The body; none of it in the world while they are seen from afar.
    pub person: Person,
    /// Them as one body, while nobody is near.
    afar: Option<Afar>,
    /// The lane.
    pub lane: Lane,
    group: u32,
    phase: Phase,
    carried: Option<Carried>,
    /// The soft ground under them, on a lane that has it.
    mire: Option<Mire>,
    /// What the crate weighs, on a carrying lane.
    pub load: Kilograms,
    standing: f64,
    /// The laps walked to the end of the run.
    pub laps: u32,
    /// The falls.
    pub falls: u32,
    /// Whether a load holds them down, or is on its way: they are not replaced meanwhile.
    pub pinned: bool,
}

/// What a worker walks over: their lane, or its soft ground as it now is.
struct Under<'a> {
    lane: &'a Lane,
    mire: Option<&'a Mire>,
}

impl Ground for Under<'_> {
    fn height(&self, x: f64, z: f64) -> f64 {
        // They reckon with the depth their boots will come to rest at.
        self.mire.map_or_else(|| self.lane.height_at(x), |m| m.bears(x, z))
    }

    fn grip(&self, x: f64, z: f64) -> Option<f64> {
        self.lane.grip(x, z)
    }
}

/// Why a worker could not be put on the site.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SiteError;

impl Walker {
    /// A worker standing at `lane`'s start facing +x, in collision group `group`, waiting `wait` steps more than a
    /// second before setting off.
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn new(world: &mut World, lane: Lane, group: u32, wait: u32) -> Result<Self, SiteError> {
        Self::laden(world, lane, (group, wait), Kilograms::new(CRATE))
    }

    /// The same, whose crate on a carrying lane weighs `load`: they walk as fast as that lets them (`kn_person::interact::carry`).
    ///
    /// # Errors
    ///
    /// A body the world refuses.
    pub fn laden(world: &mut World, lane: Lane, (group, wait): (u32, u32), load: Kilograms) -> Result<Self, SiteError> {
        let ground = lane.height_at(lane.start);
        let at = Pose::at(DVec3::new(lane.start, ground, lane.z));
        let layout = Layout::standing(Build::REFERENCE);
        let person = Person::spawn(world, layout, at, lane.normal(), group).map_err(|_| SiteError)?;
        let pelvis = person.pelvis(world).ok_or(SiteError)?;
        let mire = Mire::new(world, &person, &lane)?;
        let mut out = Self {
            person,
            afar: None,
            lane,
            group,
            phase: Phase::Waiting(WAIT + wait),
            carried: None,
            mire,
            load,
            standing: pelvis.y - ground,
            laps: 0,
            pinned: false,
            falls: 0,
        };
        if lane.kind == LaneKind::Carrying {
            out.take_crate(world)?;
        }
        Ok(out)
    }

    /// The crate's grips, world: where the hold puts its sides.
    fn grips(&self, world: &World) -> Option<[(Side, Grip); 2]> {
        let pelvis = self.person.pelvis(world)?;
        let centre = DVec3::new(pelvis.x + HELD.x, self.lane.height_at(pelvis.x) + HELD.y, pelvis.z);
        let hand = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        Some([Side::Left, Side::Right].map(|s| {
            let z = if s == Side::Left { -0.5 } else { 0.5 } * CRATE_SIZE.z;
            (s, Grip { point: centre + DVec3::new(0.0, 0.0, z), hand })
        }))
    }

    /// Puts a crate where the hold is and grasps it with both hands.
    fn take_crate(&mut self, world: &mut World) -> Result<(), SiteError> {
        let grips = self.grips(world).ok_or(SiteError)?;
        let centre = grips.iter().fold(DVec3::ZERO, |s, (_, g)| s + 0.5 * g.point);
        let material = Material { friction: 0.6, ..Material::WOOD };
        let m = self.load.value();
        let i = |a: f64, b: f64| KilogramMetersSquared::new(m * (a * a + b * b) / 12.0);
        let s = CRATE_SIZE;
        let mass = MassProperties {
            mass: Kilograms::new(m),
            inertia: [i(s.y, s.z), i(s.x, s.z), i(s.x, s.y)],
            volume: CubicMeters::new(s.x * s.y * s.z),
        };
        let body = world
            .add_body(&BodyDesc::dynamic(Shape::cuboid(s), material, Pose::at(centre)).with_mass(mass))
            .map_err(|_| SiteError)?;
        world.set_group(body, self.group);
        let grasps = grips.map(|(side, g)| self.person.grasp(world, side, body, g.point, [GRASP_CAP; 3]).ok());
        self.person.carry(Some((body, Kilograms::new(m))));
        self.carried = Some(Carried { body, grasps });
        Ok(())
    }

    /// Whether the worker is down.
    #[must_use]
    pub fn is_down(&self) -> bool {
        matches!(self.phase, Phase::Fallen(_))
    }

    /// Whether the worker is walking.
    #[must_use]
    pub fn is_walking(&self) -> bool {
        matches!(self.phase, Phase::Walking(_))
    }

    /// The speed walked now, m/s (zero standing or down).
    #[must_use]
    pub fn speed(&self) -> f64 {
        if self.is_walking() { self.pace().value() } else { 0.0 }
    }

    /// How deep the boots sink in the lane's soil under the whole weight, m (none on hard ground).
    #[must_use]
    pub fn sinkage(&self) -> kn_units::Meters {
        kn_units::Meters::new(self.mire.as_ref().map_or(0.0, Mire::sinks))
    }

    /// The soft ground under them, on a lane that has it.
    #[must_use]
    pub const fn mire(&self) -> Option<&Mire> {
        self.mire.as_ref()
    }

    /// How fast they walk, m/s: as their lane lets them, and their load.
    fn pace(&self) -> MetersPerSecond {
        let own = MetersPerSecond::new(self.lane.kind.speed());
        if self.lane.kind == LaneKind::Carrying { Carry::of(self.load).speed(own) } else { own }
    }

    /// Sets the drives for the next step of the world.
    pub fn control(&mut self, world: &mut World) {
        self.press_down(world);
        let orders = self.look(world);
        self.act(world, orders);
    }

    /// What is soft under them takes their boots' load of the last step.
    pub(crate) fn press_down(&mut self, world: &mut World) {
        if let Some(mire) = self.mire.as_mut().filter(|_| self.afar.is_none()) {
            mire.prepare(world, &self.person);
        }
    }

    /// The posture they go for and what it sets their drives to, from the world as the last step left it: nothing in it is
    /// touched, so that everyone looks at once (decisions §1369, §1380).
    pub(crate) fn look(&mut self, world: &World) -> Orders {
        if self.afar.is_some() {
            return Posture::default().into();
        }
        let mut posture: Posture = match self.phase {
            Phase::Waiting(_) | Phase::Out(_) | Phase::Fallen(_) => self.person.balance_posture(world, DVec3::X),
            Phase::Climbing(_) => self.climbing_posture(world),
            Phase::Walking(_) => {
                let speed = self.pace();
                let under = Under { lane: &self.lane, mire: self.mire.as_ref() };
                self.person.walking_posture(world, DVec3::X, speed, &under)
            }
            Phase::Stopping(_) => {
                let under = Under { lane: &self.lane, mire: self.mire.as_ref() };
                self.person.walking_posture(world, DVec3::X, MetersPerSecond::new(0.0), &under)
            }
        };
        if let (Some(c), Some(grips), false) = (self.carried, self.grips(world), self.is_down()) {
            for (side, grip) in &grips {
                let _ = self.person.reach_posture(world, *side, grip, Radians::new(0.3), &mut posture);
            }
            let share = 0.5 * foot_load(self.load).value();
            posture.hands = c.grasps.map(|g| g.and_then(|g| g.load(world, share)));
        }
        // Water loads them first.
        if self.lane.water().is_some() { posture.into() } else { self.person.orders(world, posture) }
    }

    /// Sets the drives for `posture`, in what water their lane has.
    pub(crate) fn act(&mut self, world: &mut World, orders: Orders) {
        if self.afar.is_some() {
            return self.go_afar(world);
        }
        if let Some(water) = self.lane.water() {
            let _ = self.person.wet(world, &water);
        }
        self.person.follow(world, orders);
    }

    /// The posture of getting out of a walled pool: along to its wall, out over the edge, and up again after it.
    fn hauling_posture(&mut self, world: &World, edge: &Edge) -> Posture {
        let busy = self.person.is_hauling_out() || self.person.is_climbing_over() || !self.person.is_swimming();
        if busy || self.person.haul_out(world, edge).is_ok() {
            return self.person.balance_posture(world, DVec3::X);
        }
        self.person.walking_posture(world, DVec3::X, self.pace(), &self.lane)
    }

    /// The posture of getting out of the trench: up to its wall, the climb, and up again after it.
    fn climbing_posture(&mut self, world: &World) -> Posture {
        if let (Some(edge), Some(_)) = (self.lane.edge(), self.lane.water()) {
            return self.hauling_posture(world, &edge);
        }
        let at_foot =
            !self.person.is_climbing_over() && self.person.fall_state() == State::Standing && !self.is_out(world);
        let Some(edge) = self.lane.edge().filter(|_| at_foot) else {
            return self.person.balance_posture(world, DVec3::X);
        };
        let place = DVec3 { z: self.lane.z, ..self.person.climbing_place(world, &edge) };
        if self.person.stands_at(world, place, edge.over) && self.person.climb_over(world, &edge).is_ok() {
            return self.person.balance_posture(world, DVec3::X);
        }
        self.person.placing_posture(world, place, edge.over, &self.lane)
    }

    /// Whether the worker stands on both feet on the ground above the trench.
    fn is_out(&self, world: &World) -> bool {
        let up =
            !self.person.is_climbing_over() && self.person.fall_state() == State::Standing && self.person.is_standing();
        up && self.person.ankles(world).is_some_and(|a| a.y > self.lane.floor)
    }

    /// Moves the lap on after a step of the world: sets off, stops at the run's end, steps back to the start, and
    /// replaces a worker who has lain long enough.
    ///
    /// # Errors
    ///
    /// A replacement the world refuses.
    pub fn advance(&mut self, world: &mut World) -> Result<(), SiteError> {
        if self.afar.is_some() {
            self.advance_afar(world);
            return Ok(());
        }
        let pelvis = self.person.pelvis(world).unwrap_or(DVec3::ZERO);
        let down = pelvis.y - self.lane.height_at(pelvis.x) < FALLEN * self.standing || !pelvis.is_finite();
        // Climbing they crawl and lie, and get up by themselves; a swimmer lies in the water.
        if down && !self.person.is_swimming() && !matches!(self.phase, Phase::Fallen(_) | Phase::Climbing(_)) {
            self.falls += 1;
            self.phase = Phase::Fallen(0);
            return Ok(());
        }
        let run = self.lane.run() / self.pace().value().max(0.1);
        // In water and over ice the way takes longer than the speed asked.
        let slower =
            if self.lane.water().is_some() { 40.0 } else { 8.0 } + if self.lane.ice().is_some() { 12.0 } else { 0.0 };
        let longest = steps(run + slower);
        self.phase = match self.phase {
            Phase::Waiting(0) if self.lane.edge().is_some() => Phase::Climbing(0),
            Phase::Waiting(0) => Phase::Walking(0),
            Phase::Waiting(n) => Phase::Waiting(n - 1),
            Phase::Climbing(_) if self.is_out(world) && !down => Phase::Out(2 * WAIT),
            Phase::Out(0) => Phase::Walking(0),
            Phase::Out(n) => Phase::Out(n - 1),
            Phase::Climbing(n) if n >= CLIMB || pelvis.y < self.lane.height_at(self.lane.start) - 1.0 => {
                self.falls += 1;
                Phase::Fallen(LIE_WET)
            }
            Phase::Climbing(n) => Phase::Climbing(n + 1),
            Phase::Walking(n) => {
                let (com, _) = self.person.centre_of_mass(world);
                if com.x >= self.lane.start + self.lane.run() || n >= longest {
                    Phase::Stopping(0)
                } else {
                    Phase::Walking(n + 1)
                }
            }
            Phase::Stopping(n) => {
                if (!self.person.is_walking() && self.person.is_standing()) || n >= STOP {
                    // One whom a step was too high for has stood before it.
                    self.laps += u32::from(pelvis.x >= self.lane.start + self.lane.run() - 0.5);
                    self.back_to_start(world);
                    Phase::Waiting(WAIT)
                } else {
                    Phase::Stopping(n + 1)
                }
            }
            Phase::Fallen(_) if self.pinned => Phase::Fallen(0),
            Phase::Fallen(_) if !down && self.has_got_up() => Phase::Walking(0),
            Phase::Fallen(n) if n >= if self.lane.water().is_some() { LIE_WET } else { LIE } => {
                self.replace(world)?;
                Phase::Waiting(WAIT)
            }
            Phase::Fallen(n) => Phase::Fallen(n + 1),
        };
        Ok(())
    }

    /// Whether a worker who fell stands on both feet again.
    fn has_got_up(&self) -> bool {
        self.person.fall_state() == State::Standing && self.person.is_standing() && !self.person.is_out()
    }

    /// What a worker's breath under water has come to: how much of it is gone, how full of water the lungs are, and whether the heart has
    /// stopped; none with the breath hardly touched.
    #[must_use]
    pub fn breath(&self) -> Option<(f64, f64, bool)> {
        let a = self.person.airway();
        (a.spent() > 0.1).then(|| (a.spent(), a.flooded(), a.stopped()))
    }

    /// Moves the standing worker (and their crate) back to the lane's start, at rest.
    fn back_to_start(&mut self, world: &mut World) {
        let Some(pelvis) = self.person.body(Segment::Pelvis) else { return };
        let Some(pose) = world.pose(pelvis) else { return };
        let [start, ground] = [self.lane.start, pose.position.x].map(|x| self.lane.height_at(x));
        let shift = DVec3::new(self.lane.start - pose.position.x, start - ground, self.lane.z - pose.position.z);
        let _ = world.teleport(pelvis, Pose { position: pose.position + shift, ..pose }, DVec3::ZERO, DVec3::ZERO);
        if let Some(c) = self.carried
            && let Some(p) = world.pose(c.body)
        {
            let _ = world.teleport(c.body, Pose { position: p.position + shift, ..p }, DVec3::ZERO, DVec3::ZERO);
        }
    }

    /// Takes the fallen worker (and their crate) out and puts a fresh one at the start.
    fn replace(&mut self, world: &mut World) -> Result<(), SiteError> {
        for s in Segment::ALL {
            if let Some(b) = self.person.body(s) {
                world.remove_body(b);
            }
        }
        if let Some(c) = self.carried.take() {
            world.remove_body(c.body);
        }
        let before = self.mire.take();
        let mut fresh = Self::laden(world, self.lane, (self.group, 0), self.load)?;
        if let Some((now, before)) = fresh.mire.as_mut().zip(before) {
            now.follow(world, before);
        }
        *self = Self { laps: self.laps, falls: self.falls, ..fresh };
        Ok(())
    }
}

/// The 240 Hz steps in `seconds`, rounded up.
pub(crate) fn steps(seconds: f64) -> u32 {
    let n = crate::weather::scenario::whole((seconds / crate::DT_COUPLED).ceil());
    u32::try_from(n).unwrap_or(u32::MAX)
}
