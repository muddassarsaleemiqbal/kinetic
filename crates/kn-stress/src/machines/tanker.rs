//! ST-06 on rails (bench 5's tank wagon and scene M5, plan 1.19): ST-06's barrel half full of diesel, bare or with
//! baffles, in a four-axle wagon rolling on plan 1.14's rails, its emergency brake applied through 1.14's air brake
//! and block rigging ([`crate::traction::train`]), the slosh's force on the barrel acting on the carbody each step.
//!
//! The wagon is C3's (`traction::train::vehicle`: two bogies, rigid wheelsets on `kn_rail`'s flanged wheel and
//! crowned rail), its carbody carrying the tank wagon's tare of 25 t (bench 5's estimate, as in
//! [`crate::machines::wagon`]) less its bogies, plus the liquid as a rigid payload; the barrel's slosh modes
//! (`kn_storage::tank`, Abramson's) add their force on top. Each wagon runs on its own straight, level lane, 5 m from
//! the next, so wagons never meet; each has its own brake pipe, vented by its own emergency valve.
//!
//! Each step: the brake's rigging sets its wheelsets' brakes from its cylinder, the slosh's last force is applied at
//! its point on the carbody, the world steps, and the barrel sloshes under the specific force the carbody felt over
//! the step (its velocity's change less gravity, in its own frame).

use std::time::Instant;

use kn_align::{Piece, Plan, Pose};
use kn_couple_traction::{Rails, Wheelset};
use kn_math::DVec3;
use kn_physics::{BodyId, Settings, World};
use kn_rail::creep::{Adhesion, Railhead};
use kn_rail::table::ContactTable;
use kn_rail_network::{Edge, EdgeId, Network};
use kn_storage::tank::{Shape, Tank, TankSpec};
use kn_terrain_world::least;
use kn_units::{CubicMeters, Meters, Radians};
use rayon::prelude::*;

use crate::save::part;
use crate::traction::train::brake::{self, Air};
use crate::traction::train::profile::table;
use crate::traction::train::vehicle::{Design, Laid, WAGON, add};

/// The tank wagon's tare, kg (bench 5's estimate for a four-axle tank wagon, [`crate::machines::wagon`]).
const TARE: f64 = 25_000.0;
/// The lanes' length, m, and where a wagon starts along its lane.
const LANE: f64 = 400.0;
const START: f64 = 20.0;
/// The lanes' spacing, m.
const SPACING: f64 = 5.0;
/// Standard gauge, m.
const GAUGE: f64 = 1.435;
/// About how long one wagon takes after the world's step, µs: four wheelsets read, its brake and its barrel.
const WAGON_AFTER: usize = 15;
/// Gravity, m/s².
const G: f64 = 9.81;

/// ST-06's barrel: 14 × 2.6 × 2.6 m of diesel, half full, with `baffles`.
fn barrel(baffles: u16) -> Tank {
    let spec = TankSpec {
        shape: Shape::Box,
        walls: 0,
        size: DVec3::new(14.0, 2.6, 2.6),
        density: 840.0,
        baffles,
        pickup: DVec3::new(0.0, -1.28, 0.0),
    };
    let mut tank = Tank::new(spec, CubicMeters::new(0.5 * 14.0 * 2.6 * 2.6));
    tank.settle(DVec3::new(0.0, G, 0.0));
    tank
}

/// One tank wagon on its lane.
pub struct Tanker {
    body: BodyId,
    sets: Vec<Wheelset>,
    tank: Tank,
    air: Air,
    /// The carbody's velocity at the last step's end, world.
    velocity: DVec3,
    /// The slosh's force on the barrel and its point, the barrel's frame.
    push: (DVec3, DVec3),
    /// When its brake was applied, s.
    braked: Option<f64>,
    /// Its acceleration along its lane over the last step, m/s².
    acceleration: f64,
    /// The largest forward push of its slosh from its brake going on until it stopped, N.
    surge: f64,
    /// The largest push either way from 2 s after it stopped, N.
    held: f64,
    /// When it stopped, s.
    stopped: Option<f64>,
    /// Its carbody's position along its lane when the brake went on, m.
    from: f64,
}

/// A wagon's state.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct TankerReading {
    /// Its speed along its lane, m/s.
    pub speed: f64,
    /// Its deceleration over the last step, m/s².
    pub deceleration: f64,
    /// The slosh's push on it along its lane, N, forward positive.
    pub push: f64,
    /// The largest forward push from its brake going on until it stopped, N: the braking surge.
    pub surge: f64,
    /// The largest push either way from 2 s after it stopped, N: its liquid rocking the held wagon.
    pub held: f64,
    /// How far it has run since its brake went on, m.
    pub run: f64,
    /// When it stopped, s from the start.
    pub stopped: Option<f64>,
    /// Its brake cylinder's pressure, Pa over the atmosphere.
    pub cylinder: f64,
}

/// A tank wagon's save as read back: its wheelsets and barrel, its brake, its motion and the push
/// on it, its brake's times and its readings.
type Kept = (Vec<Wheelset>, Tank, brake::Kept, (DVec3, (DVec3, DVec3)), [Option<f64>; 2], [f64; 4]);

impl Tanker {
    /// What follows the world's step to `time`, `dt` long: its wheelsets read, its brake and its barrel stepped. False where it is lost, and how
    /// long its brake and all of it took, s.
    fn after(&mut self, world: &World, (time, dt): (f64, f64)) -> (bool, [f64; 2]) {
        let start = Instant::now();
        for s in &mut self.sets {
            s.finish(world);
        }
        let mark = Instant::now();
        let fine = self.air.step(&[]);
        let took = mark.elapsed().as_secs_f64();
        let (Some(pose), Some((velocity, _))) = (world.pose(self.body), world.velocity(self.body)) else {
            return (false, [took, start.elapsed().as_secs_f64()]);
        };
        let acceleration = (velocity - self.velocity) / dt;
        self.velocity = velocity;
        self.acceleration = acceleration.x;
        let felt = pose.rotation.inverse() * (acceleration + DVec3::new(0.0, G, 0.0));
        let [along, _] = self.tank.advance(felt, dt).push;
        self.push = along;
        if self.stopped.is_none() && self.braked.is_some() && velocity.x <= 0.0 {
            self.stopped = Some(time);
        }
        match (self.braked, self.stopped) {
            (Some(_), None) => self.surge = self.surge.max(along.0.x),
            (_, Some(t)) if time >= t + 2.0 => self.held = self.held.max(along.0.x.abs()),
            _ => {}
        }
        (fine, [took, start.elapsed().as_secs_f64()])
    }

    fn save(&self) -> Result<Vec<u8>, String> {
        // Every field, so one added later cannot be left out of the save unseen; the body is the world's to keep.
        let Self { body: _, sets, tank, air, velocity, push, braked, acceleration, surge, held, stopped, from } = self;
        let motion = (velocity, push);
        part::write(
            &(sets, tank, air.save()?, motion, [braked, stopped], [acceleration, surge, held, from]),
            "a tank wagon",
        )
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (sets, tank, air, (velocity, push), [braked, stopped], [acceleration, surge, held, from]): Kept =
            part::read(bytes, "a tank wagon")?;
        self.air.load(air)?;
        (self.sets, self.tank, self.velocity, self.push) = (sets, tank, velocity, push);
        (self.braked, self.stopped) = (braked, stopped);
        (self.acceleration, self.surge, self.held, self.from) = (acceleration, surge, held, from);
        Ok(())
    }
}

/// Tank wagons on parallel lanes.
pub struct Siding {
    world: World,
    network: Network,
    table: ContactTable,
    head: Adhesion,
    flange: Adhesion,
    wagons: Vec<Tanker>,
    time: f64,
    dt: f64,
    fault: bool,
}

/// The tank wagon's design: C3's wagon with the tank wagon's tare and the liquid in its carbody.
fn design(liquid: f64) -> Design {
    Design { body: TARE - 2.0 * WAGON.frame - 4.0 * WAGON.set + liquid, ..WAGON }
}

impl Siding {
    /// One wagon a lane, each with its barrel's `baffles`, rolling at `speed` (m/s). `None` if a part cannot be built.
    #[must_use]
    pub fn new(baffles: &[u16], speed: f64) -> Option<Self> {
        let mut world = World::new(Settings::default());
        // Each machine on the solver that fits it (decision §1467).
        world.set_machine_solver(true);
        let dt = world.settings().step.value();
        let table = table()?;
        let lift = table.at(Meters::new(0.0)).lift.value();
        let mut network = Network::new();
        let mut lanes: Vec<EdgeId> = Vec::new();
        for z in (0..baffles.len()).map(|k| SPACING * f64::from(u32::try_from(k).unwrap_or(u32::MAX))) {
            let pose = Pose { x: Meters::new(0.0), z: Meters::new(z), heading: Radians::new(0.0) };
            let plan = Plan::new(pose, &[Piece::Line { length: Meters::new(LANE) }])?;
            lanes.push(network.add(Edge::level(plan, Meters::new(0.0), 0.0, Meters::new(GAUGE))?));
        }
        let mut wagons = Vec::new();
        for (&b, &edge) in baffles.iter().zip(&lanes) {
            let tank = barrel(b);
            let d = design(tank.payload().0.value());
            let laid = Laid { network: &network, edge, mid: START, speed, lift };
            let v = add(&mut world, &d, &laid)?;
            let air = Air::new(&[d], dt)?;
            let velocity = DVec3::X * speed;
            let push = (DVec3::ZERO, DVec3::ZERO);
            let (braked, stopped, from) = (None, None, START);
            let (acceleration, surge, held) = (0.0, 0.0, 0.0);
            let (body, sets) = (v.body, v.sets);
            wagons.push(Tanker {
                body,
                sets,
                tank,
                air,
                velocity,
                push,
                braked,
                acceleration,
                surge,
                held,
                stopped,
                from,
            });
        }
        let (head, flange) = (Railhead::Dry.adhesion(), Railhead::FlangeDry.adhesion());
        Some(Self { world, network, table, head, flange, wagons, time: 0.0, dt, fault: false })
    }

    /// Applies every wagon's emergency brake.
    pub fn brake(&mut self) {
        for k in 0..self.wagons.len() {
            self.brake_one(k);
        }
    }

    /// Applies wagon `k`'s emergency brake.
    pub fn brake_one(&mut self, k: usize) {
        let Some(w) = self.wagons.get_mut(k) else { return };
        if w.braked.is_none() {
            w.air.emergency();
            w.braked = Some(self.time);
            w.from = self.world.pose(w.body).map_or(0.0, |p| p.position.x);
        }
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        self.step_timed();
    }

    /// One 240 Hz step, timed: the machines' own share (the brakes' rigging, the wheelsets' rows and the barrels'
    /// slosh) and the whole step with the world's and the brake networks', s.
    pub fn step_timed(&mut self) -> (f64, f64) {
        let start = Instant::now();
        let rails = Rails { network: &self.network, table: &self.table, head: self.head, flange: self.flange };
        for w in &mut self.wagons {
            w.air.apply(0, &mut w.sets);
        }
        let mut sets: Vec<&mut Wheelset> = self.wagons.iter_mut().flat_map(|w| &mut w.sets).collect();
        let mut fine = Wheelset::prepare_all(&mut self.world, &mut sets, &rails);
        for w in &self.wagons {
            if let Some(pose) = self.world.pose(w.body) {
                let (force, point) = w.push;
                self.world.apply_force(w.body, pose.rotation * force, pose.position + pose.rotation * point);
            }
        }
        let prepared = start.elapsed().as_secs_f64();
        self.world.step();
        let stepped = start.elapsed().as_secs_f64();
        self.time += self.dt;
        let (world, time, dt) = (&self.world, self.time, self.dt);
        // Each wagon reads the world and steps its own brake and barrel.
        let few = least(self.wagons.len(), WAGON_AFTER);
        let after = |w: &mut Tanker| w.after(world, (time, dt));
        let ends: Vec<(bool, [f64; 2])> = self.wagons.par_iter_mut().with_min_len(few).map(after).collect();
        fine &= ends.iter().all(|e| e.0);
        // The brakes' networks are no part of the machines' time: their share of what the wagons took, side by side.
        let [networks, all] = ends.iter().fold([0.0, 0.0], |[n, a], (_, [its, whole])| [n + its, a + whole]);
        let own = if all > 0.0 { 1.0 - networks / all } else { 1.0 };
        self.fault |= !fine;
        let total = start.elapsed().as_secs_f64();
        (prepared + (total - stepped) * own, total)
    }

    /// Wagon `k`'s state.
    #[must_use]
    pub fn reading(&self, k: usize) -> Option<TankerReading> {
        let w = self.wagons.get(k)?;
        let speed = self.world.velocity(w.body)?.0.x;
        let run = self.world.pose(w.body)?.position.x - w.from;
        let cylinder = w.air.pressures(0).map_or(0.0, |p| p.1);
        Some(TankerReading {
            speed,
            deceleration: -w.acceleration,
            push: w.push.0.x,
            surge: w.surge,
            held: w.held,
            run: if w.braked.is_some() { run } else { 0.0 },
            stopped: w.stopped,
            cylinder,
        })
    }

    /// The wagons.
    #[must_use]
    pub fn len(&self) -> usize {
        self.wagons.len()
    }

    /// Whether it has none.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.wagons.is_empty()
    }

    /// Time, s.
    #[must_use]
    pub const fn time(&self) -> f64 {
        self.time
    }

    /// Whether a row could not be set or a brake network failed to solve.
    #[must_use]
    pub const fn fault(&self) -> bool {
        self.fault
    }

    /// How fast wagon `k`'s first axle turns as it rolls, rad/s.
    #[must_use]
    pub fn axle(&self, k: usize) -> Option<f64> {
        let set = self.wagons.get(k)?.sets.first()?;
        self.world.velocity(set.axle().body).map(|(_, spin)| -spin.z)
    }

    /// Wagon `k`'s barrel, to read.
    #[must_use]
    pub fn tank(&self, k: usize) -> Option<&Tank> {
        self.wagons.get(k).map(|w| &w.tank)
    }

    /// Its save: its world's, each wagon's and its time; its lanes, its wheels' contact table and its rails' heads are
    /// its design's.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let world = self.world.save().map_err(|e| format!("saving the siding's world: {e}"))?;
        let wagons = self.wagons.iter().map(Tanker::save).collect::<Result<Vec<_>, _>>()?;
        part::write(&(world, wagons, self.time, self.fault), "the siding")
    }

    /// Reads [`Self::save`]'s bytes back into a siding of the same wagons.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (world, wagons, time, fault): (Vec<u8>, Vec<Vec<u8>>, f64, bool) = part::read(bytes, "the siding")?;
        part::same("the wagons", wagons.len(), self.wagons.len())?;
        self.world = World::restore(&world).map_err(|e| format!("reading the siding's world: {e}"))?;
        for (wagon, bytes) in self.wagons.iter_mut().zip(&wagons) {
            wagon.load(bytes)?;
        }
        (self.time, self.fault) = (time, fault);
        Ok(())
    }
}

#[cfg(test)]
mod tests;
