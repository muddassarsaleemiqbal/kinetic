//! DW2, a hundred-vehicle pile-up (`damage-wear.md` §5.1): at ×1, four lanes of 25 cars at 25 m/s, 22 m apart. Each
//! lane's first car meets a stopped obstacle 30 m ahead; each car behind starts to brake a second after the one in
//! front of it, at 0.8 g, too late. Each car is a 1500 kg body on its lane (a slider from the road, so no ground
//! contact needs solving), with a front crush zone (an 80 × 80 × 2 mm crash box, then a 100 × 100 × 3 mm rail) and a
//! rear one (a 70 × 70 × 1.5 mm box); a laminated windscreen and four toughened side windows; a radiator and a starter
//! cable in its own coolant and electric networks; and, for the sixteen nearest the camera, a bonnet's deform cage.
//!
//! Each follower's front zone and its leader's rear zone fold in series ([`Pair`]); the first car's front zone folds
//! on the obstacle ([`Zone`] against a [`Barrier`]). As a front zone folds past 0.15 m it holes the radiator, past
//! 0.35 m it pinches the cable to earth and blows the fuse, and past 0.5 m it is into the cabin: a twentieth of each
//! further joule strikes the windscreen. A twentieth of the front's crush work dents the bonnet's cage. A rear zone
//! struck past 0.2 m dices the side windows with the jolt. The cages dent but do not yet move the collider
//! (`decisions.md` §423); every car keeps its crush rows.

use kn_couple_impact::{Barrier, Intrusion, Pair, Stage, Zone};
use kn_impact::{Cage, Character, Glazing, Kind, Panel, RateLaw, Tube};
use kn_math::DVec3;
use kn_net_core::{Domain, Network, Node, Settings};
use kn_net_dc::{Battery, Fuse, Resistor};
use kn_net_fluid::{COOLANT, Tank};
use kn_physics::{BodyDesc, BodyId, ExternalKind, ExternalRowId, JointKind, Material, Pose, RowSide, World};
use kn_units::{
    Amps, Coulombs, CubicMeters, Joules, KilogramsPerCubicMeter, Meters, Ohms, Pascals, Seconds, SquareMeters,
};

use super::crew::{Count, Crew, GRAVITY, Scene, Step};
use super::keep;
use crate::hash::Hasher;
use crate::rig::{Rig, cuboid};
use crate::save::part;

/// Cars in a lane.
const IN_LANE: u32 = 25;
/// Their speed, m/s, and the distance between them, m.
const TRAFFIC: (f64, f64) = (25.0, 22.0);
/// A car's mass, kg.
const MASS: f64 = 1500.0;
/// The braking, as a share of g.
const BRAKING: f64 = 0.8;
/// Each driver's reaction after the car ahead starts to brake, s.
const REACTION: f64 = 1.0;
/// Cars with a bonnet cage, nearest the camera.
const NEAR: usize = 16;
/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;

/// A square tube stage of side `side` and wall `wall`, mm, `length` m, flow stress 297.5 MPa.
fn stage(side: f64, wall: f64, length: f64) -> Stage {
    let tube = Tube::Box { a: Meters::new(side / 1e3), b: Meters::new(side / 1e3), wall: Meters::new(wall / 1e3) };
    Stage { tube, length: Meters::new(length), flow: Pascals::new(297.5e6) }
}

/// A 0.7 mm DC04-like bonnet skin, 0.3 m to its stiffeners.
const BONNET: Panel = Panel {
    thickness: Meters::new(0.0007),
    yield_strength: Pascals::new(210e6),
    ultimate: Pascals::new(330e6),
    ductility: 0.25,
    crease: 0.0,
    reach: Meters::new(0.3),
    character: Character::Ductile,
};

/// One car. Its networks save on their own (`PileUp::save_state`).
#[derive(serde::Serialize, serde::Deserialize)]
struct Car {
    body: BodyId,
    brake: ExternalRowId,
    /// When it starts to brake, s.
    brakes_at: f64,
    windscreen: Glazing,
    sides: [Glazing; 4],
    radiator: Intrusion,
    cable: Intrusion,
    #[serde(skip)]
    coolant: Network<f64>,
    #[serde(skip)]
    electrics: Network<f64>,
    fuse: kn_net_core::Handle<Fuse>,
    bonnet: Option<Cage>,
    /// The front's crush work already laid onto the cage and the windscreen, J.
    laid: f64,
}

impl Car {
    /// A car at `at` on a lane from `road` at `speed`, m/s, braking at `brakes_at`, with a bonnet cage when `near`.
    fn new(
        world: &mut World,
        (road, at, speed): (BodyId, DVec3, f64),
        brakes_at: f64,
        near: bool,
    ) -> Option<(Self, Zone, Zone)> {
        let size = DVec3::new(4.2, 1.6, 1.4);
        let density = KilogramsPerCubicMeter::new(MASS / (size.x * size.y * size.z));
        let mut desc =
            BodyDesc::dynamic(cuboid(size.x, size.y, size.z), Material { density, ..Material::STEEL }, Pose::at(at));
        desc.velocity = DVec3::X * speed;
        let body = world.add_body(&desc).ok()?;
        let mut rig = Rig::new(world, 2);
        let slide = rig.joint(JointKind::Slider { limits: None }, road, body, at, DVec3::X)?;
        let side = RowSide::Joint { joint: slide, j: DVec3::X };
        let brake = world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()?;
        let front =
            Zone::new(body, DVec3::X * 2.7, vec![stage(80.0, 2.0, 0.4), stage(100.0, 3.0, 0.7)], RateLaw::MILD_STEEL);
        let rear = Zone::new(body, DVec3::X * -2.4, vec![stage(70.0, 1.5, 0.3)], RateLaw::MILD_STEEL);
        let mut coolant = Network::<f64>::new(Settings::default());
        let core = coolant.node(Domain::Coolant);
        coolant.add(Tank::new(
            core,
            SquareMeters::new(0.05),
            CubicMeters::new(0.010),
            CubicMeters::new(0.008),
            COOLANT,
        ));
        let radiator = Intrusion::puncture(&mut coolant, core, COOLANT, SquareMeters::new(50e-6), 0.15);
        let mut electrics = Network::<f64>::new(Settings::default());
        let (pos, fed, cable_node) =
            (electrics.node(Domain::Electric), electrics.node(Domain::Electric), electrics.node(Domain::Electric));
        electrics.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(60.0)));
        let fuse = electrics.add(Fuse::blade(pos, fed, Amps::new(60.0)));
        electrics.add(Resistor::new(fed, cable_node, Ohms::new(0.01)));
        let cable = Intrusion::pinch(&mut electrics, cable_node, 0.35);
        let car = Self {
            body,
            brake,
            brakes_at,
            windscreen: Glazing::new(Kind::Laminated { crack: 5.0, tear: 250.0 }),
            sides: [Glazing::new(Kind::Toughened { dice: 15.0 }); 4],
            radiator,
            cable,
            coolant,
            electrics,
            fuse,
            bonnet: near.then(|| Cage::flat(1.4, 1.2, 14, 12, 0.2)),
            laid: 0.0,
        };
        Some((car, front, rear))
    }
}

/// What happened to a struck car (see [`PileUp::first`]).
pub(super) struct Struck {
    pub(super) body: BodyId,
    pub(super) crushed: f64,
    pub(super) work: f64,
    pub(super) bottomed: bool,
    pub(super) radiator: bool,
    pub(super) fuse: bool,
    pub(super) windscreen: kn_impact::Pane,
    pub(super) sides: usize,
    pub(super) dent: f64,
}

/// Where a car's front zone is.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum Front {
    /// The lane's first car, against its obstacle (an index into the heads).
    Head(usize),
    /// A follower, into the car ahead (an index into the pairs).
    Pair(usize),
}

/// DW2's crew.
pub struct PileUp {
    cars: Vec<Car>,
    /// Each car's front, and the pair it is the leader of, if any.
    places: Vec<(Front, Option<usize>)>,
    heads: Vec<(Zone, Barrier)>,
    pairs: Vec<Pair>,
}

/// A pile-up's save: its cars, their networks, their places, and the zones that fold.
type Kept = (Vec<Car>, Vec<keep::Networks>, Vec<(Front, Option<usize>)>, Vec<(Zone, Barrier)>, Vec<Pair>);

impl PileUp {
    /// `lanes` lanes of [`IN_LANE`] cars, 4 m apart, the first lane's leader at `origin`.
    #[must_use]
    pub fn new(world: &mut World, lanes: u32, origin: DVec3) -> Self {
        let mut out = Self { cars: Vec::new(), places: Vec::new(), heads: Vec::new(), pairs: Vec::new() };
        let Ok(road) =
            world.add_body(&BodyDesc::fixed(cuboid(1.0, 1.0, 1.0), Material::STEEL, Pose::at(DVec3::Y * -50.0)))
        else {
            return out;
        };
        for lane in 0..lanes {
            let z = 4.0 * f64::from(lane);
            let mut ahead: Option<(usize, Zone)> = None;
            for k in 0..IN_LANE {
                let at = origin + DVec3::new(-TRAFFIC.1 * f64::from(k), 2.0, z);
                let near = out.cars.len() < NEAR;
                let Some((car, front, rear)) = Car::new(world, (road, at, TRAFFIC.0), REACTION * f64::from(k), near)
                else {
                    continue;
                };
                let index = out.cars.len();
                out.cars.push(car);
                let place = match ahead.take() {
                    None => {
                        let barrier = Barrier { point: at + DVec3::X * (2.7 + 30.0), normal: -DVec3::X };
                        out.heads.push((front, barrier));
                        Front::Head(out.heads.len() - 1)
                    }
                    Some((leader, leader_rear)) => {
                        out.pairs.push(Pair::new(front, leader_rear, DVec3::X));
                        if let Some(p) = out.places.get_mut(leader) {
                            p.1 = Some(out.pairs.len() - 1);
                        }
                        Front::Pair(out.pairs.len() - 1)
                    }
                };
                out.places.push((place, None));
                ahead = Some((index, rear));
            }
        }
        out
    }

    /// One car with its bonnet's cage at `speed`, m/s, `gap` m short of a rigid wall, not braking: the crash rig.
    pub(super) fn single(world: &mut World, speed: f64, gap: f64) -> Self {
        let mut out = Self { cars: Vec::new(), places: Vec::new(), heads: Vec::new(), pairs: Vec::new() };
        let Ok(road) =
            world.add_body(&BodyDesc::fixed(cuboid(1.0, 1.0, 1.0), Material::STEEL, Pose::at(DVec3::Y * -50.0)))
        else {
            return out;
        };
        let at = DVec3::Y * 2.0;
        if let Some((car, front, _)) = Car::new(world, (road, at, speed), f64::INFINITY, true) {
            out.cars.push(car);
            out.heads.push((front, Barrier { point: at + DVec3::X * (2.7 + gap), normal: -DVec3::X }));
            out.places.push((Front::Head(0), None));
        }
        out
    }

    /// The first car: its body, its front zone's folded depth and crush work, J, and whether it bottomed out; its
    /// radiator holed, its fuse blown, its windscreen and side windows, and its bonnet's deepest dent, m.
    pub(super) fn first(&self) -> Option<Struck> {
        let car = self.cars.first()?;
        let (zone, _) = self.heads.first()?;
        Some(Struck {
            body: car.body,
            crushed: zone.crushed,
            work: zone.crush_work,
            bottomed: zone.stop_work > 0.0,
            radiator: car.radiator.hit,
            fuse: car.electrics.get(car.fuse).is_some_and(Fuse::blown),
            windscreen: car.windscreen.pane,
            sides: car.sides.iter().filter(|g| g.pane != kn_impact::Pane::Intact).count(),
            dent: car.bonnet.as_ref().map_or(0.0, |c| c.depths().iter().copied().fold(0.0, kn_math::det::max)),
        })
    }

    /// A car's front zone's folded depth and the crush work at its front, J.
    fn front(&self, place: Front) -> (f64, f64) {
        match place {
            Front::Head(h) => self.heads.get(h).map_or((0.0, 0.0), |(z, _)| (z.crushed, z.crush_work)),
            Front::Pair(p) => self.pairs.get(p).map_or((0.0, 0.0), |p| (p.front.crushed, p.crush_work)),
        }
    }

    /// One 60 Hz frame at `now` for every car: brakes, intrusions, glazing, cages and networks; gives the networks'
    /// time, ms.
    fn frame(&mut self, world: &mut World, now: f64) -> f64 {
        let mut networks = 0.0;
        for k in 0..self.cars.len() {
            let Some(&(front_place, rear_pair)) = self.places.get(k) else { continue };
            let (folded, work) = self.front(front_place);
            let rear = rear_pair.and_then(|p| self.pairs.get(p)).map_or(0.0, |p| p.rear.crushed);
            let Some(car) = self.cars.get_mut(k) else { continue };
            let cap = if now >= car.brakes_at { BRAKING * MASS * GRAVITY } else { 0.0 };
            world.set_external_row(car.brake, ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 });
            let fresh = (work - car.laid).max(0.0);
            car.laid = work;
            if let Some(cage) = &mut car.bonnet
                && fresh > 0.0
            {
                cage.strike(&BONNET, DVec3::ZERO, Joules::new(fresh / 20.0));
            }
            if folded > 0.5 && fresh > 0.0 {
                car.windscreen.strike(fresh / 20.0);
            }
            if rear > 0.2 && car.sides.iter().all(|g| g.pane == kn_impact::Pane::Intact) {
                for side in &mut car.sides {
                    side.strike(20.0);
                }
            }
            car.radiator.reach(folded, &mut car.coolant);
            car.cable.reach(folded, &mut car.electrics);
            let started = std::time::Instant::now();
            let _ = car.coolant.step(Seconds::new(FRAME));
            let _ = car.electrics.step(Seconds::new(FRAME));
            networks += started.elapsed().as_secs_f64() * 1e3;
        }
        networks
    }
}

impl Crew for PileUp {
    fn load(&mut self, world: &mut World, step: &Step) -> f64 {
        let networks = if step.frame() { self.frame(world, step.now.value()) } else { 0.0 };
        for (zone, barrier) in &mut self.heads {
            let _ = zone.prepare(world, barrier);
        }
        for pair in &mut self.pairs {
            let _ = pair.prepare(world);
        }
        networks
    }

    fn settle(&mut self, world: &World, _: &Step) {
        for (zone, barrier) in &mut self.heads {
            zone.account(world, barrier);
        }
        for pair in &mut self.pairs {
            pair.account(world);
        }
    }

    fn hash(&self, world: &World, h: &mut Hasher) {
        for car in &self.cars {
            h.f64(world.velocity(car.body).map_or(0.0, |(v, _)| v.x));
        }
        for (zone, _) in &self.heads {
            h.f64(zone.crushed);
            h.f64(zone.crush_work);
        }
        for pair in &self.pairs {
            h.f64(pair.front.crushed);
            h.f64(pair.rear.crushed);
            h.f64(pair.crush_work);
            h.f64(pair.stop_work);
        }
        for car in &self.cars {
            h.u64(u64::from(car.electrics.get(car.fuse).is_some_and(Fuse::blown)));
            h.f64(car.bonnet.as_ref().map_or(0.0, |c| c.depths().iter().sum()));
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        let nets = self.cars.iter().map(|c| keep::networks([&c.coolant, &c.electrics]));
        let nets = nets.collect::<Result<Vec<_>, _>>()?;
        part::write(&(&self.cars, nets, &self.places, &self.heads, &self.pairs), "the cars")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (cars, nets, places, heads, pairs): Kept = part::read(bytes, "the cars")?;
        part::same("the cars", cars.len(), self.cars.len())?;
        part::same("the cars' networks", nets.len(), self.cars.len())?;
        for ((here, mut car), nets) in self.cars.iter_mut().zip(cars).zip(&nets) {
            [car.coolant, car.electrics] = keep::reload([&mut here.coolant, &mut here.electrics], nets)?;
            *here = car;
        }
        (self.places, self.heads, self.pairs) = (places, heads, pairs);
        Ok(())
    }

    fn count(&self, _: &World, out: &mut Count) {
        for car in &self.cars {
            out.broken += usize::from(car.windscreen.pane != kn_impact::Pane::Intact);
            out.broken += car.sides.iter().filter(|g| g.pane != kn_impact::Pane::Intact).count();
            out.leaking += usize::from(car.radiator.hit);
            out.fuses += usize::from(car.electrics.get(car.fuse).is_some_and(Fuse::blown));
            out.dented += usize::from(car.bonnet.as_ref().is_some_and(|c| c.depths().iter().any(|&d| d > 0.002)));
        }
        out.crushed += self.pairs.iter().filter(|p| p.crush_work > 0.0).count();
        out.crushed += self.heads.iter().filter(|(z, _)| z.crush_work > 0.0).count();
        out.bottomed += self.pairs.iter().filter(|p| p.stop_work > 0.0).count();
        out.bottomed += self.heads.iter().filter(|(z, _)| z.stop_work > 0.0).count();
    }
}

/// DW2 at `scale`: four lanes of 25 cars a unit of scale.
#[must_use]
pub fn dw2(scale: u32) -> Scene {
    let mut scene = Scene::new();
    let pileup = PileUp::new(scene.world_mut(), 4 * scale.max(1), DVec3::ZERO);
    scene.add(Box::new(pileup));
    scene
}
