//! A worker walking a lane over and over: standing a moment, walking its run, stopping, and stepping back to the
//! lane's start (moved there whole, standing, as a fresh lap); a 20 kg crate in both hands on a carrying lane. A
//! worker who falls lies (braced, the fall machine's) for a few seconds and is replaced by a fresh one at the start.

use kn_couple_person::hands::Grasp;
use kn_couple_person::{Person, Posture};
use kn_math::{DQuat, DVec3};
use kn_person::body::skeleton::Side;
use kn_person::body::{Build, Layout, Segment};
use kn_person::interact::carry::foot_load;
use kn_person::interact::reach::Grip;
use kn_physics::{BodyDesc, BodyId, MassProperties, Material, Pose, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, MetersPerSecond, Radians};

use super::lane::{Lane, LaneKind, RUN};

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
/// Steps a fallen worker lies before being replaced: 5 s.
const LIE: u32 = 1_200;
/// Steps a stop may take before the worker is moved back anyway: 5 s.
const STOP: u32 = 1_200;
/// Steps stood at the start before walking: 1 s.
const WAIT: u32 = 240;

/// Where a worker is in a lap.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Phase {
    /// Standing at the start, this many steps to go.
    Waiting(u32),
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
    /// The body.
    pub person: Person,
    /// The lane.
    pub lane: Lane,
    group: u32,
    phase: Phase,
    carried: Option<Carried>,
    standing: f64,
    /// The laps walked to the end of the run.
    pub laps: u32,
    /// The falls.
    pub falls: u32,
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
        let at = Pose::at(DVec3::new(lane.start, lane.floor, lane.z));
        let layout = Layout::standing(Build::REFERENCE);
        let person = Person::spawn(world, layout, at, lane.normal(), group).map_err(|_| SiteError)?;
        let pelvis = person.pelvis(world).ok_or(SiteError)?;
        let mut out = Self {
            person,
            lane,
            group,
            phase: Phase::Waiting(WAIT + wait),
            carried: None,
            standing: pelvis.y - lane.floor,
            laps: 0,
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
        let m = CRATE;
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
        if self.is_walking() { self.lane.kind.speed() } else { 0.0 }
    }

    /// How deep the boots sink in the lane's soil under the whole weight, m (none on hard ground).
    #[must_use]
    pub fn sinkage(&self) -> kn_units::Meters {
        let sole = kn_person::balance::sole::BootSole::of(self.person.layout());
        let weight = self.person.layout().build.mass().value() * kn_person::balance::lipm::G;
        self.lane
            .kind
            .soil()
            .map_or(kn_units::Meters::new(0.0), |s| kn_couple_person::ground::sinkage_in(&sole, &s, weight))
    }

    /// The soil's drag on the walk at the lane's speed, N: each footprint's compaction work over the step
    /// (`kn_couple_person::ground::walking_drag`; none on hard ground).
    #[must_use]
    pub fn drag(&self) -> f64 {
        let sole = kn_person::balance::sole::BootSole::of(self.person.layout());
        let weight = self.person.layout().build.mass().value() * kn_person::balance::lipm::G;
        let cadence = kn_person::motion::Cadence::at(
            MetersPerSecond::new(self.lane.kind.speed()),
            self.person.layout().build.stature(),
        );
        self.lane.kind.soil().map_or(0.0, |s| {
            kn_couple_person::ground::walking_drag(
                &sole,
                kn_couple_person::ground::Underfoot::Soil(&s),
                weight,
                cadence.length,
            )
            .value()
        })
    }

    /// Sets the drives for the next step of the world.
    pub fn control(&mut self, world: &mut World) {
        let mut posture: Posture = match self.phase {
            Phase::Waiting(_) | Phase::Fallen(_) => self.person.balance_posture(world, DVec3::X),
            Phase::Walking(_) => {
                let speed = MetersPerSecond::new(self.lane.kind.speed());
                self.person.walking_posture(world, DVec3::X, speed, &self.lane)
            }
            Phase::Stopping(_) => self.person.walking_posture(world, DVec3::X, MetersPerSecond::new(0.0), &self.lane),
        };
        if let Some(water) = self.person.pelvis(world).and_then(|p| self.lane.water_at(p.x)) {
            let _ = self.person.wet(world, &water);
        }
        if let Some(soil) = self.lane.kind.soil() {
            let _ = self.person.drag_underfoot(world, kn_couple_person::ground::Underfoot::Soil(&soil), DVec3::X);
        }
        if let (Some(c), Some(grips), false) = (self.carried, self.grips(world), self.is_down()) {
            for (side, grip) in &grips {
                let _ = self.person.reach_posture(world, *side, grip, Radians::new(0.3), &mut posture);
            }
            let share = 0.5 * foot_load(Kilograms::new(CRATE)).value();
            posture.hands = c.grasps.map(|g| g.and_then(|g| g.load(world, share)));
        }
        self.person.hold(world, &posture);
    }

    /// Moves the lap on after a step of the world: sets off, stops at the run's end, steps back to the start, and
    /// replaces a worker who has lain long enough.
    ///
    /// # Errors
    ///
    /// A replacement the world refuses.
    pub fn advance(&mut self, world: &mut World) -> Result<(), SiteError> {
        let pelvis = self.person.pelvis(world).unwrap_or(DVec3::ZERO);
        let down = pelvis.y - self.lane.height_at(pelvis.x) < FALLEN * self.standing || !pelvis.is_finite();
        if down && !self.is_down() {
            self.falls += 1;
            self.phase = Phase::Fallen(0);
            return Ok(());
        }
        let run = RUN / self.lane.kind.speed();
        let longest = steps(run + 8.0);
        self.phase = match self.phase {
            Phase::Waiting(0) => Phase::Walking(0),
            Phase::Waiting(n) => Phase::Waiting(n - 1),
            Phase::Walking(n) => {
                let (com, _) = self.person.centre_of_mass(world);
                if com.x >= self.lane.start + RUN || n >= longest { Phase::Stopping(0) } else { Phase::Walking(n + 1) }
            }
            Phase::Stopping(n) => {
                if (!self.person.is_walking() && self.person.is_standing()) || n >= STOP {
                    self.laps += 1;
                    self.back_to_start(world);
                    Phase::Waiting(WAIT)
                } else {
                    Phase::Stopping(n + 1)
                }
            }
            Phase::Fallen(n) if n >= LIE => {
                self.replace(world)?;
                Phase::Waiting(WAIT)
            }
            Phase::Fallen(n) => Phase::Fallen(n + 1),
        };
        Ok(())
    }

    /// Moves the standing worker (and their crate) back to the lane's start, at rest.
    fn back_to_start(&mut self, world: &mut World) {
        let Some(pelvis) = self.person.body(Segment::Pelvis) else { return };
        let Some(pose) = world.pose(pelvis) else { return };
        let ground = self.lane.height_at(pose.position.x);
        let shift =
            DVec3::new(self.lane.start - pose.position.x, self.lane.floor - ground, self.lane.z - pose.position.z);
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
        let fresh = Self::new(world, self.lane, self.group, 0)?;
        *self = Self { laps: self.laps, falls: self.falls, ..fresh };
        Ok(())
    }
}

/// The 240 Hz steps in `seconds`, rounded up.
pub(crate) fn steps(seconds: f64) -> u32 {
    let n = crate::weather::scenario::whole((seconds / crate::DT_COUPLED).ceil());
    u32::try_from(n).unwrap_or(u32::MAX)
}
