//! One tractor: its frame, its four wheels on their tyres, its steered knuckles and its plough, and its work as a
//! machine on the terrain's site.

use std::sync::Arc;
use std::time::Instant;

use kn_couple_terrain::{Boulders, Teeth, Tine};
use kn_couple_traction::GroundTyre;
use kn_math::{DQuat, DVec3};
use kn_net::fluid::DIESEL;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointDesc, JointId, JointKind, Pose, RowSide, World};
use kn_storage::tank::{Shape, TankSpec};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::{CELL, World as Ground};
use kn_tyre::size::{Designation, Generated};
use kn_units::{Meters, Pascals, SquareMeters};
use kn_wear::Edge;

use super::drive::Wheel;
use super::hitch::{CENTRE, Hitch, PLOUGH};
use super::scene::{Asks, Fitted, GangReading, Gauge, LegReading, Reading};
use crate::Hasher;
use crate::machines::field::FINAL;
use crate::machines::powertrain::{Gears, Motor, Powertrain, loaded, saved};
use crate::save::part;
use crate::terrain::Machine;
use crate::terrain::drawn;
use crate::terrain::tillage::{LOCK, Path, WORKED};
use crate::traction::crawler::{body, box_inertia};

/// The whole tractor's mass, kg: T4's 10 t tractor, now with its wheels, their ballast and its plough part of it.
pub(super) const MASS: f64 = 10_000.0;
/// The frame's size, m: T4's tractor's.
const FRAME: DVec3 = DVec3::new(4.4, 1.6, 2.4);
/// Where the axles stand along the frame, m, and how far either side of its middle the wheels stand.
pub(super) const AXLES: [f64; 2] = [-1.0, 1.6];
pub(super) const GAUGE: f64 = 0.95;

/// The half width of the innermost lap its driver ploughs about, m: the circle the front axle follows with three
/// quarters of the lock on, the last quarter left to the steering rule's terms. Steered at `δ` on a wheelbase `L`,
/// the front axle runs on a circle of radius `L / sin δ` (Gillespie, "Fundamentals of Vehicle Dynamics", SAE 1992,
/// ch. 6); T4's tighter laps are for its machines on drive rows, which no lock bounds.
pub(super) fn inner() -> f64 {
    (AXLES[1] - AXLES[0]) / libm::sin(0.75 * LOCK.to_radians())
}
/// The rear axle's height in the frame: at its bottom, as T4's.
const REAR_AXLE: f64 = -0.8;
/// The tyres: a 4WD tractor of about 150 kW's, rear and front (manufacturers' tables for the class).
const SIZES: [&str; 2] = ["650/65R38 157D", "540/65R28 142D"];
/// Each wheel's dry mass (rim, centre and tyre) and its ballast, kg: three quarters of the tyre's liquid capacity
/// (about 615 L rear and 320 L front for these sizes) of calcium chloride solution at 1.3 kg/L, the fill tyre makers
/// give for traction work. The liquid lies at the bottom of the turning tyre, so it adds mass but no spin.
const WHEELS: [(f64, f64); 2] = [(350.0, 600.0), (200.0, 310.0)];
/// The front weight, kg, its block's size, m, and its centre in the frame, m: hung on the frame's nose 3.5 m ahead
/// of the rear axle, so that with the plough raised its front axle carries 20 % of the whole tractor's mass, the least
/// a steered axle may carry (Regulation (EU) 2015/208, Annex XV, on tractors' steering; tractor makers' ballasting
/// rules ask the same). By moments about the rear axle (wheelbase 2.6 m): the frame's 5.6 t 1.0 m ahead less the
/// weight, the front wheels' 1.14 t 2.6 m ahead and the plough's 1.5 t 4.0 m behind leave 2.54 t·m, and each tonne
/// moved from the frame to the nose adds 2.5 t·m; 1.1 t brings it to 5.29 t·m, 2.04 t on the front axle.
const BALLAST: f64 = 1100.0;
const WEIGHT: DVec3 = DVec3::new(0.6, 0.6, 1.0);
const NOSE: DVec3 = DVec3::new(2.5, 0.0, 0.0);
/// A steered knuckle's mass, kg.
const KNUCKLE: f64 = 60.0;
/// The steering's torque at the knuckle, N·m: past any the tyres put back on a knuckle at rest.
pub(super) const STEER: f64 = 3.0e4;

/// How wide a share cuts, m.
const SHARE: f64 = 0.35;

/// A plough's share, 0.35 m wide with an edge 10 mm thick, of steel at 500 HBW that quartz takes two thousandths of its rubbed volume from
/// (`kn_wear::Edge`; `docs/decisions.md` §909).
pub(super) fn share() -> Teeth {
    let (sharp, blunt) = (Meters::new(1.0e-3), Meters::new(5.0e-3));
    let edge = Edge::new(SquareMeters::new(SHARE * 0.01), Edge::brinell(500.0), 2.0e-3, (sharp, blunt));
    Teeth::new(edge, Meters::new(SHARE))
}

/// A tractor.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Tractor {
    pub(super) path: Path,
    pub(super) frame: BodyId,
    /// Rear left, rear right, front left, front right.
    pub(super) tyres: Vec<GroundTyre>,
    pub(super) wheels: Vec<Wheel>,
    /// The knuckles' hinges and their steering rows, left then right.
    pub(super) knuckles: [(JointId, ExternalRowId); 2],
    pub(super) tines: Vec<Tine>,
    /// Its hitch and the plough on it.
    pub(super) hitch: Hitch,
    /// The crane that holds it while it is let down.
    pub(super) crane: ExternalRowId,
    /// Where the whole tractor's mass centre stands in its frame as built, m: where the crane lifts it, so that it
    /// lets it down level.
    pub(super) balance: DVec3,
    /// Its lap and how far into it it should be, m, and the time since it set off, s.
    pub(super) lap: u32,
    pub(super) s: f64,
    pub(super) time: f64,
    /// Whether it is on a straight with its plough in, and the plough's draft over the last step, N.
    pub(super) working: bool,
    pub(super) draft: f64,
    /// Its engine and driveline, saved on their own; where it has none, a stiff motor in each hub drives it.
    #[serde(skip)]
    pub(super) power: Option<Powertrain>,
    #[serde(skip)]
    pub(super) gauge: Arc<Gauge>,
}

/// A tyre's generated size.
fn size(text: &str) -> Option<Generated> {
    Generated::from(&Designation::parse(text)?, None)
}

/// A wheel's body at `place` in the frame `pose`, of `(dry, ballast)` mass and `radius` and `width`: the dry mass's
/// turn as a hoop's at 0.8 of the radius about the axle.
fn wheel(
    world: &mut World,
    pose: Pose,
    place: DVec3,
    (dry, ballast): (f64, f64),
    tyre: &Generated,
    id: u32,
) -> Option<BodyId> {
    let (r, w) = (tyre.free.value(), tyre.width.value());
    let spin = dry * (0.8 * r) * (0.8 * r);
    let at = Pose::new(pose.transform_point(place), pose.rotation);
    body(world, (dry + ballast, DVec3::new(2.0 * r, 2.0 * r, w)), [0.5 * spin, 0.5 * spin, spin], at, id)
}

impl Tractor {
    /// The tractor numbered `id` on `path`, standing on its tyres' free radius on flat ground at height zero, its
    /// readings on `gauge`, `fitted` as it says.
    pub(super) fn new(world: &mut World, id: u32, (path, fitted): (Path, &Fitted), gauge: Arc<Gauge>) -> Option<Self> {
        let [rear, front] = [size(SIZES[0])?, size(SIZES[1])?];
        let (x, z, heading, _, _) = path.at(0, 0.0);
        let rotation = DQuat::from_rotation_y(heading);
        let pose = Pose::new(DVec3::new(x, rear.free.value() - REAR_AXLE, z), rotation);
        let wheels_mass = 2.0 * (WHEELS[0].0 + WHEELS[0].1 + WHEELS[1].0 + WHEELS[1].1 + KNUCKLE);
        let m = MASS - wheels_mass - PLOUGH - BALLAST;
        let frame = body(world, (m, FRAME), box_inertia(m, FRAME), pose, id)?;
        let nose = Pose::new(pose.transform_point(NOSE), pose.rotation);
        let weight = body(world, (BALLAST, WEIGHT), box_inertia(BALLAST, WEIGHT), nose, id)?;
        let fixed = JointDesc::new(JointKind::Fixed, NOSE, DVec3::ZERO, DVec3::X);
        world.add_joint(frame, weight, &fixed).ok()?;
        let front_axle = REAR_AXLE - (rear.free.value() - front.free.value());
        let hinge =
            |anchor: DVec3, axis: DVec3| JointDesc::new(JointKind::Hinge { limits: None }, anchor, DVec3::ZERO, axis);
        let mut tyres = Vec::new();
        let mut wheels = Vec::new();
        let mut knuckles = Vec::new();
        let ground = REAR_AXLE - rear.free.value();
        let mut moment = NOSE * BALLAST + (DVec3::Y * ground + CENTRE) * PLOUGH;
        for (n, (k, side)) in (1u32..).zip([(0usize, -GAUGE), (0, GAUGE), (1, -GAUGE), (1, GAUGE)]) {
            let (size, mass, along, height) =
                if k == 0 { (rear, WHEELS[0], AXLES[0], REAR_AXLE) } else { (front, WHEELS[1], AXLES[1], front_axle) };
            let place = DVec3::new(along, height, side);
            moment += place * (mass.0 + mass.1 + if k == 0 { 0.0 } else { KNUCKLE });
            let rim = wheel(world, pose, place, mass, &size, id)?;
            let hub = if k == 0 {
                world.add_joint(frame, rim, &hinge(place, DVec3::Z)).ok()?
            } else {
                let at = Pose::new(pose.transform_point(place), pose.rotation);
                let knuckle = body(world, (KNUCKLE, DVec3::splat(0.3)), [1.0; 3], at, id)?;
                let pivot = world.add_joint(frame, knuckle, &hinge(place, DVec3::Y)).ok()?;
                let turn = RowSide::Joint { joint: pivot, j: DVec3::X };
                let row = world
                    .add_external_row(&[turn], ExternalKind::Bounded { cap: STEER, slope: 0.0, rate: 0.0 })
                    .ok()?;
                knuckles.push((pivot, row));
                world.add_joint(knuckle, rim, &hinge(DVec3::ZERO, DVec3::Z)).ok()?
            };
            let pressure = fitted.bar.map_or(size.placard, Pascals::from_bar);
            tyres.push(GroundTyre::new(world, (rim, hub, id * 100 + n), DVec3::Z, size, pressure).ok()?);
            wheels.push(Wheel { body: rim, hub, place, radius: size.free.value() });
        }
        let (hitch, mut tines) = Hitch::new(world, (frame, pose), ground, id, (fitted.implement, fitted.guard))?;
        if fitted.guard.is_some() {
            tines.iter_mut().for_each(|t| t.set_teeth(Some(share())));
        }
        let lift = [RowSide::Body { body: frame, force: DVec3::Y, point: pose.position, moment: DVec3::ZERO }];
        let crane = world.add_external_row(&lift, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()?;
        let round = |t: &GroundTyre| {
            let size = t.tyre().size();
            (t.tyre().wheel(), [size.free.value(), size.width.value()])
        };
        gauge.name(frame, tyres.iter().map(round).collect());
        gauge.set(Reading { at: pose.position, ..Reading::default() });
        let knuckles = [*knuckles.first()?, *knuckles.get(1)?];
        Some(Self {
            path,
            frame,
            tyres,
            wheels,
            knuckles,
            tines,
            hitch,
            crane,
            balance: moment / MASS,
            lap: 0,
            s: 0.0,
            time: 0.0,
            working: false,
            draft: 0.0,
            power: None,
            gauge,
        })
    }

    /// The same tractor driven by its own engine through a converter, a powershift box, its rear axle and its
    /// mechanical front drive: at its ploughing speed in the box's fifth group and middle range, the engine at about
    /// 1,900 rpm; the front axle geared for its smaller wheels to lead the rear by 2 %, as makers gear it so that it pulls
    /// (an estimate within their 1 to 4 %).
    pub(crate) fn powered(self, world: &mut World, group: u32) -> Option<Self> {
        let hubs: Vec<JointId> = self.wheels.iter().map(|w| w.hub).collect();
        let radii = [self.wheels.first()?.radius, self.wheels.get(2)?.radius];
        let finals = [FINAL, FINAL * radii[1] / radii[0] / 1.02];
        let gears = Gears { motor: Motor::Four, gear: (4, 1), finals, radii, locked: true };
        let power =
            Powertrain::new(world, (self.frame, group), hubs.try_into().ok()?, gears, 0.0)?.plumbed(TANK, FUEL)?;
        Some(Self { power: Some(power), ..self })
    }
}

/// Its tank between its axles, and the fuel in it, L.
const TANK: TankSpec = TankSpec {
    shape: Shape::Box,
    size: DVec3::new(1.2, 0.6, 0.7),
    density: DIESEL.density.value(),
    baffles: 1,
    walls: 0,
    pickup: DVec3::new(0.05, -0.28, 0.0),
};
const FUEL: f64 = 300.0;

impl Machine for Tractor {
    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let _ = self.drive(world);
        let start = Instant::now();
        for tyre in &mut self.tyres {
            let _ = tyre.prepare(world, ground);
        }
        self.gauge.add(start);
        for asked in self.gauge.asked() {
            self.told(world, asked);
        }
        let _ = self.hitch.set(world, ground, !self.working, &self.tines);
        for gang in &mut self.hitch.gangs {
            let _ = gang.discs.prepare(world, ground);
        }
        for (tine, heel) in self.tines.iter_mut().zip(&mut self.hitch.heels) {
            let lip = tine.cutter().point(world).map_or(f64::NAN, |p| p.x);
            heel.follow(heel.place(world).and_then(|p| tine.floor(p.position)));
            let _ = if self.working && (WORKED[0]..=WORKED[1]).contains(&lip) {
                tine.prepare(world, ground) && heel.prepare(world, ground)
            } else {
                tine.raise(world) && heel.lift(world)
            };
        }
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        if let Some(p) = &mut self.power {
            p.after(world);
        }
        let ahead = world.pose(self.frame).map_or(DVec3::X, |p| p.rotation * DVec3::X);
        let gangs = self.hitch.gangs.iter().map(|g| g.discs.draft(world, ahead)[0].value());
        self.draft = self.tines.iter().map(|t| t.draft(world).value()).chain(gangs).sum();
        for gang in &mut self.hitch.gangs {
            out.extend(gang.discs.commits(world, ground));
        }
        for tine in &mut self.tines {
            out.extend(tine.commits(world, ground));
        }
        for heel in &mut self.hitch.heels {
            out.extend(heel.commits(world, ground));
        }
        let start = Instant::now();
        for tyre in &mut self.tyres {
            tyre.finish(world);
            out.extend(tyre.commits(world, ground));
        }
        self.gauge.add(start);
        let reading = self.reading(world);
        self.gauge.set(reading);
    }

    /// The stones its shares are about to meet, a cell ahead of them.
    fn breaks(&mut self, world: &mut World, stones: &mut Boulders) {
        let Some(turn) = world.pose(self.hitch.plough).map(|p| p.rotation).filter(|_| self.working) else { return };
        let ahead = turn * DVec3::X * CELL.value();
        for lip in self.tines.iter().filter_map(|t| t.cutter().point(world)) {
            for aside in [-0.5, 0.0, 0.5] {
                stones.feel(lip + ahead + turn * DVec3::Z * (aside * SHARE));
            }
        }
    }

    fn fill(&mut self, _world: &mut World, id: u32, soil: &mut Ledger) -> bool {
        self.tines.iter_mut().find(|t| t.id() == id).is_some_and(|t| t.fill(soil))
            || self.hitch.gangs.iter_mut().any(|g| g.discs.fill(id, soil))
    }

    fn carried(&self) -> Ledger {
        let mut all = Ledger::default();
        for mut held in self.tines.iter().map(|t| *t.held()).chain(self.hitch.gangs.iter().map(|g| g.discs.held())) {
            let _ = all.absorb(&mut held);
        }
        all
    }

    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        let Some(on) = world.pose(self.frame) else { return };
        let axle = |k: usize| self.wheels.get(k).map_or(DVec3::ZERO, |w| w.place.with_z(0.0));
        drawn::tractor(&on, [axle(0), axle(2)], out);
        drawn::guards(&on, axle(0), out);
        out.clad.push(self.frame);
    }

    fn describe(&self) -> String {
        let state = if self.working { "ploughing" } else { "turning" };
        format!("tractor with a plough: lap {}, {state}, {:.1} kN of draught", self.lap + 1, self.draft / 1e3)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self, saved(self.power.as_ref())?), "a tractor")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let gauge = Arc::clone(&self.gauge);
        let (kept, power): (Self, Option<Vec<u8>>) = part::read(bytes, "a tractor")?;
        *self = Self { gauge, power: loaded(self.power.take(), power)?, ..kept };
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.u64(u64::from(self.lap));
        h.f64(self.s);
        h.f64(self.time);
    }
}

impl Tractor {
    /// Does what is asked of it.
    fn told(&mut self, world: &mut World, asked: Asks) {
        match asked {
            Asks::Follow(holds) => self.hitch.follow(holds),
            Asks::Leak(share) => self.hitch.legs.iter_mut().for_each(|leg| leg.leak(share)),
            Asks::Seize => {
                let _ = self.hitch.gangs.first().is_some_and(|g| g.seize(world));
            }
            Asks::Wear(by) => {
                for tine in &mut self.tines {
                    let mut teeth = tine.teeth().copied().unwrap_or_else(share);
                    teeth.edge.lose(by);
                    tine.set_teeth(Some(teeth));
                }
            }
        }
    }

    /// What it shows after a step.
    fn reading(&self, world: &World) -> Reading {
        let pose = world.pose(self.frame).unwrap_or(Pose::IDENTITY);
        let ahead = pose.rotation * DVec3::X;
        let (v, _) = world.velocity(self.frame).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let mut r = Reading {
            at: pose.position,
            speed: v.dot(ahead),
            draft: self.draft,
            power: self.power.as_ref().map(|p| p.read(world)),
            working: self.working,
            raised: self.hitch.raised(world),
            lift: self.hitch.push(world),
            lever: self.hitch.lever(),
            depth: self.hitch.depth(),
            pull: self.hitch.pull(),
            heels: self.hitch.heels.iter().filter_map(|h| h.force(world)).map(|f| f.value()).sum(),
            drag: self.hitch.heels.iter().filter_map(|h| h.resistance(world)).map(|f| f.value().abs()).sum(),
            pitch: libm::asin(ahead.y.clamp(-1.0, 1.0)),
            plough: world.pose(self.hitch.plough).map_or(DVec3::ZERO, |p| p.position),
            legs: self
                .hitch
                .legs
                .iter()
                .map(|l| LegReading { swung: l.swung(world).value(), trips: l.trips(), snapped: l.snapped() })
                .collect(),
            gangs: self
                .hitch
                .gangs
                .iter()
                .map(|g| GangReading {
                    depth: g.discs.depth().value(),
                    turns: g.discs.turns(world).value(),
                    draft: g.discs.draft(world, ahead)[0].value(),
                })
                .collect(),
            worn: self.tines.iter().filter_map(|t| t.teeth()).map(|t| t.edge.worn().value()).fold(0.0, f64::max),
            ..Reading::default()
        };
        for (tyre, wheel) in self.tyres.iter().zip(&self.wheels) {
            let t = tyre.tyre();
            r.thrust.push(t.force()[0].value());
            r.loads.push(t.load().value());
            r.resist.push(tyre.compaction(world).map_or(0.0, |f| f.value()));
            r.sinkage.push(tyre.sinkage().value());
            r.slip.push(wheel.slip(world).unwrap_or(0.0));
        }
        r
    }
}
