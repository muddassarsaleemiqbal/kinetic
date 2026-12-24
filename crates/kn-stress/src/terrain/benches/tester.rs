//! Bench 2 (`terrain.md` §9.2): a tractor's driven tyre and a crawler's two tracks, each on a carriage of its own that
//! runs them over a strip of each of five grounds at one speed, under a load, a tyre pressure and a slip that a person
//! sets while they run. Each goes four times over the same ruts, there and back, then lifts and moves over to fresh
//! ground, so that how each soil hardens under one pass after another shows pass by pass. Off dry ground they raise dust,
//! which a light breeze carries off.
//!
//! The grounds lie in strips 16 m wide across z: sand, loam, heavy clay at 40 % moisture (Wong 2008, Table 2.3, the
//! mud of T2, `mud::MUD`, whatever the bench's wetness), peat over clay and snow over loam, the others as wet as the
//! bench is set: between the two moistures Wong's table gives sandy loam at (`build`, `damp`), since past the wetter one it is a
//! slurry that buries any wheel.
//!
//! The carriage holds its speed, its line and its level, and leaves its wheel to sink under its load, as a soil bin's
//! single-wheel tester does (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §2.4 and ch. 4). What it pulls back with to
//! hold its speed is the wheel's drawbar pull; that pull's work over the wheel's own is its tractive efficiency.

mod build;
mod setting;
#[cfg(test)]
mod tests;

pub(super) use build::bench;
pub use setting::{Dials, Setting};

use kn_couple_dust::{Dirt, Wheel};
use kn_couple_traction::GroundTyre;
use kn_math::DVec3;
use kn_physics::{BodyId, Drive, ExternalKind, ExternalRowId, JointId, JointMotion, RowSide, World};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{GRAVITY, World as Ground};
use kn_units::{Kilograms, MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, Pascals};

use super::super::Machine;
use crate::Hasher;
use crate::save::part;
use crate::seen::Moving;
use crate::traction::crawler::Undercarriage;
use crate::traction::excavator::machine::SPEC;

/// Where along a strip the runs start and how long they are, m.
const RUN: [f64; 2] = [4.0, 12.0];
/// The speed, m/s: 5 km/h, a field's and a tractor test's; how fast it is reached and lost, m/s²; and the passes over
/// one rut.
const SPEED: f64 = 5.0 / 3.6;
const HASTE: f64 = 1.0;
const PASSES: u32 = 4;
/// What of a run is read, from its middle out: its ends are where it pulls away and stops.
const READ: f64 = 0.6;
/// How far it is lifted to move over, m, and how fast it is lifted and moved, m/s.
const LIFT: f64 = 0.4;
const SHIFT: f64 = 0.6;
/// How many times the tyre's load the tracks carry.
const HEAVIER: f64 = 5.0;
/// The draw's and the lift's hold: far above any load. The hubs' drives' stiffness, N m s/rad.
const HOLD: f64 = 1e8;
const MOTOR: f64 = 2e6;
/// The rig's own give across, N/m, and in roll, yaw and pitch, N m/rad, a steel frame's, estimates; and how far they are
/// damped, s, about critical at the crawler's mass.
const STIFF: [f64; 2] = [4e6, 1e7];
const DAMPED: f64 = 0.06;

/// What it runs on.
#[derive(serde::Serialize, serde::Deserialize)]
enum Foot {
    /// A driven tyre: its hub and its free radius, m.
    Tyre(Box<GroundTyre>, JointId, f64),
    /// A crawler's two tracks.
    Tracks(Box<Undercarriage>),
}

/// What a pass read on the mean: the sinkage, m, the pull over the load, and the tractive efficiency.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pass {
    /// The sinkage under the ground as it lay, m.
    pub sunk: f64,
    /// The drawbar pull over the load.
    pub pull: f64,
    /// The pull's work over the wheel's.
    pub efficiency: f64,
    /// The steps it is the mean of.
    steps: f64,
}

/// What it is doing.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Stage {
    /// Over the ruts.
    Run,
    /// Up, over to the next lane, and down.
    Lift,
    Over,
    Lower,
}

/// A tester at work on its strip.
#[derive(serde::Serialize, serde::Deserialize)]
struct Tester {
    name: String,
    carriage: BodyId,
    foot: Foot,
    /// The load, the draw along x, and the guides: across, and about x, y and z.
    rows: [ExternalRowId; 6],
    setting: Setting,
    /// Its strip's edge along z, its lanes, its carriage's height as built and its weight, N.
    strip: f64,
    lanes: (f64, f64, u32),
    height: f64,
    weight: f64,
    stage: Stage,
    /// The lane it is in, counted on for ever, and the pass there; its speed along x and how long it has stood, s.
    lane: u32,
    pass: u32,
    speed: f64,
    time: f64,
    /// The passes read in this lane, and what is read now.
    read: Vec<Pass>,
    now: Pass,
    /// The plate over its carriage, 2 m long and 1 wide, and what has come down on it.
    dirt: Dirt,
    #[serde(skip)]
    dials: Option<Dials>,
}

impl Tester {
    /// How many times the tyre's load it carries.
    const fn heavier(&self) -> f64 {
        if matches!(self.foot, Foot::Tracks(_)) { HEAVIER } else { 1.0 }
    }

    /// The load it carries, N.
    fn load(&self) -> f64 {
        1e3 * self.setting.load * self.heavier()
    }

    /// Lane `n`'s middle, z.
    fn middle(&self, n: u32) -> f64 {
        let (first, step, lanes) = self.lanes;
        self.strip + first + step * f64::from(n % lanes.max(1))
    }

    /// Which way this pass goes along x.
    const fn way(&self) -> f64 {
        if self.pass.is_multiple_of(2) { 1.0 } else { -1.0 }
    }

    /// The speed for the coming step at `x`: along its pass, easing off to stop at its end.
    fn drive(&mut self, x: f64, h: f64) {
        let [from, long] = RUN;
        let end = if self.way() > 0.0 { from + long } else { from };
        let left = (end - x) * self.way();
        let want = if self.stage == Stage::Run { SPEED.min(libm::sqrt(2.0 * HASTE * left.max(0.0))) } else { 0.0 };
        self.speed += (want * self.way() - self.speed).clamp(-HASTE * h, HASTE * h);
        if self.stage == Stage::Run && left < 5e-3 {
            self.read.push(self.now);
            self.now = Pass::default();
            self.speed = 0.0;
            self.pass += 1;
            if self.pass >= PASSES {
                self.stage = Stage::Lift;
            }
        }
    }

    /// The rates along y and z and the vertical force for the coming step, its carriage at `at`.
    fn stand(&mut self, at: DVec3) -> (f64, f64, f64) {
        let across = self.middle(self.lane) - at.z;
        let press = self.load() - self.weight;
        // A row pushes toward its rate for all it may, so one it cannot reach is a force: down on the foot, or up where
        // the carriage alone is over the load.
        let loaded = (if press > 0.0 { -1.0 } else { 1.0 }, press.abs());
        let up = self.height + LIFT;
        let (rate, cap) = match self.stage {
            Stage::Run => loaded,
            Stage::Lift => {
                if at.y > up - 0.01 {
                    self.stage = Stage::Over;
                    (self.lane, self.pass) = (self.lane + 1, 0);
                    self.read.clear();
                }
                (SHIFT, HOLD)
            }
            Stage::Over => {
                if across.abs() < 5e-3 {
                    self.stage = Stage::Lower;
                }
                ((up - at.y).clamp(-SHIFT, SHIFT), HOLD)
            }
            Stage::Lower => {
                if at.y < self.height + 0.02 {
                    self.stage = Stage::Run;
                }
                (-0.5 * SHIFT, HOLD)
            }
        };
        // Moving over, the line leads it by what the rig's damper asks at that speed.
        let sideways = if self.stage == Stage::Over { across.clamp(-DAMPED * SHIFT, DAMPED * SHIFT) } else { across };
        (rate, cap, sideways)
    }

    /// Its hubs' rates for the slip, and its tyre's air.
    fn turn(&mut self, world: &mut World) {
        let rim = self.speed / (1.0 - self.setting.slip);
        match &self.foot {
            Foot::Tyre(_, hub, radius) => {
                let (torque, damping) = (MOTOR * -rim / radius, MOTOR);
                let drive = Drive::Torque {
                    torque: NewtonMeters::new(torque),
                    damping: NewtonMeterSecondsPerRadian::new(damping),
                };
                world.set_joint_drive(*hub, drive);
            }
            Foot::Tracks(tracks) => tracks.steer(world, rim, 0.0),
        }
    }

    /// The power its hubs put in, W, the pull over the load and the sinkage, m, over the last step.
    fn reading(&self, world: &World) -> [f64; 3] {
        let rate = |joint: JointId| match world.joint_motion(joint) {
            Some(JointMotion::Turning { rate, .. }) => rate.value(),
            _ => 0.0,
        };
        let rim = self.speed / (1.0 - self.setting.slip);
        let power = |joint: JointId, radius: f64, stiff: f64| {
            let turns = rate(joint);
            stiff * (-rim / radius - turns) * turns
        };
        // How far down it stands: a foot's own reading starts again from each layer it breaks through.
        let (put, sunk) = match &self.foot {
            Foot::Tyre(tyre, hub, radius) => (power(*hub, *radius, MOTOR), tyre.floor().map_or(0.0, |y| -y.value())),
            Foot::Tracks(tracks) => {
                let down = world.pose(self.carriage).map_or(0.0, |p| self.height - p.position.y);
                (tracks.hubs().iter().map(|h| power(*h, SPEC.radius, SPEC.motor)).sum(), down)
            }
        };
        let held = self.rows.get(1).and_then(|r| world.external_row_force(*r)).unwrap_or(0.0);
        [put, -held * self.way() / self.load(), sunk]
    }
}

impl Machine for Tester {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let h = world.settings().step.value();
        self.time += h;
        let set = self.dials.as_ref().map_or(self.setting, Dials::read);
        if let Foot::Tyre(tyre, ..) = &mut self.foot
            && set.bar.to_bits() != self.setting.bar.to_bits()
            && let Some(life) = tyre.tyre_mut().life_mut()
        {
            life.mend(Pascals::new(1e5 * set.bar));
        }
        self.setting = set;
        let Some(pose) = world.pose(self.carriage) else { return };
        let (rate, cap, across) = self.stand(pose.position);
        self.drive(pose.position.x, h);
        let (none, turned) = (DVec3::ZERO, pose.rotation.to_scaled_axis());
        let at = |rate: f64, cap: f64| ExternalKind::Bounded { cap, slope: 0.0, rate };
        // The rig gives: held rigid in what the shoes hold too, the two would fight over every step.
        let gives = |k: f64, position: f64| ExternalKind::Compliant {
            stiffness: k,
            damping: DAMPED * k,
            position,
            least: -HOLD,
            most: HOLD,
        };
        let [line, turn] = STIFF;
        let rows = [
            (DVec3::Y, none, at(rate, cap)),
            (DVec3::X, none, at(self.speed, HOLD)),
            (DVec3::Z, none, gives(line, -across)),
            (none, DVec3::X, gives(turn, turned.x)),
            (none, DVec3::Y, gives(turn, turned.y)),
            (none, DVec3::Z, gives(turn, turned.z)),
        ];
        for (row, (force, moment, kind)) in self.rows.iter().zip(rows) {
            let side = [RowSide::Body { body: self.carriage, force, point: pose.position, moment }];
            let _ = world.set_external_row_sides(*row, &side) && world.set_external_row(*row, kind);
        }
        self.turn(world);
        match &mut self.foot {
            Foot::Tyre(tyre, ..) => {
                let _ = tyre.prepare(world, ground);
            }
            Foot::Tracks(tracks) => tracks.prepare(world, ground),
        }
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        match &mut self.foot {
            Foot::Tyre(tyre, ..) => {
                tyre.finish(world);
                out.extend(tyre.commits(world, ground));
            }
            Foot::Tracks(tracks) => tracks.commits(world, ground, out),
        }
        let [from, long] = RUN;
        let x = world.pose(self.carriage).map_or(0.0, |p| p.position.x);
        if self.stage == Stage::Run && (x - from - 0.5 * long).abs() < 0.5 * READ * long {
            let [put, pull, sunk] = self.reading(world);
            let n = &mut self.now;
            n.steps += 1.0;
            let efficiency =
                if put > 1.0 && pull > 0.0 { pull * self.setting.load * 1e3 * self.speed.abs() / put } else { 0.0 };
            let scale = if matches!(self.foot, Foot::Tracks(_)) { HEAVIER } else { 1.0 };
            n.sunk += (sunk - n.sunk) / n.steps;
            n.pull += (pull - n.pull) / n.steps;
            n.efficiency += (efficiency * scale - n.efficiency) / n.steps;
        }
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn rolling(&self, world: &World) -> Vec<Wheel> {
        let (Stage::Run, Some(pose)) = (self.stage, world.pose(self.carriage)) else { return Vec::new() };
        let (aside, width) = match &self.foot {
            Foot::Tyre(tyre, ..) => (vec![0.0], tyre.tyre().size().tread),
            Foot::Tracks(_) => (vec![-SPEC.gauge, SPEC.gauge], SPEC.plate.width),
        };
        let at = pose.position - DVec3::Y * self.height;
        let vehicle = (Kilograms::new(self.load() / GRAVITY), if aside.len() > 1 { 0.5 } else { 1.0 });
        let speed = MetersPerSecond::new(self.speed);
        aside.into_iter().map(|z| Wheel { at: at + DVec3::Z * z, speed, vehicle, width }).collect()
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn describe(&self) -> String {
        let now = (self.now.steps > 0.0).then_some(self.now);
        let read: Vec<Pass> = self.read.iter().copied().chain(now).collect();
        let each =
            |of: &dyn Fn(&Pass) -> f64| read.iter().map(|p| format!("{:.0}", of(p))).collect::<Vec<_>>().join(", ");
        let to = match self.stage {
            Stage::Run => format!("pass {}", self.pass + 1),
            Stage::Lift | Stage::Over | Stage::Lower => "moving to fresh ground".to_owned(),
        };
        if read.is_empty() {
            return format!("{}, {to}", self.name);
        }
        format!(
            "{}, {to}: sinks {} mm, pulls {} % of its load at {} % efficiency",
            self.name,
            each(&|p| 1e3 * p.sunk),
            each(&|p| 100.0 * p.pull),
            each(&|p| 100.0 * p.efficiency)
        )
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(self, "a wheel tester")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let dials = self.dials.take();
        *self = part::read(bytes, "a wheel tester")?;
        self.dials = dials;
        Ok(())
    }

    fn show(&self, world: &World, out: &mut Moving) {
        if let Foot::Tracks(tracks) = &self.foot {
            out.tracks.push(tracks.seen(world));
        }
        if let Some(body) = world.pose(self.carriage) {
            out.guarded(&body, &self.dirt);
        }
    }

    fn outside(&mut self) -> Option<(BodyId, &mut Dirt)> {
        Some((self.carriage, &mut self.dirt))
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.time);
        h.f64(self.speed);
        h.u64(u64::from(self.lane));
        h.u64(u64::from(self.pass));
        h.f64(self.now.sunk);
    }
}
