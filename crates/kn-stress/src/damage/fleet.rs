//! DW4, a hundred working vehicles wearing, leaking and faulting (`damage-wear.md` §5.1): at ×1, a hundred 2.5 t
//! vehicles on a 10 % hill road, each down it for 80 s on its brakes and back up for 120 s on its drive. Each carries
//! four organic brake pads on 8 kg discs, a clutch that slips at each start uphill, six bearings, four hydraulic
//! filters, 85 hoses on five 200 bar lines and 128 cables, each part already some way through its life.
//!
//! The brakes are the live coupling: each vehicle's descent is held at 12 m/s by a row on its slide capped at the
//! pads' friction at their discs' temperature, so a hot disc's fade lowers the cap and a fully faded vehicle runs away
//! down the hill. Each 60 Hz frame the brake power heats the discs and wears the pads, and the vehicle's hydraulic and
//! electric networks step (counted as the networks' time); each second the wear commits, each vehicle on its own frame
//! of the second so the fleet's spreads: bearings turn, filters load, hoses age and their leaks open
//! as real orifices on their lines, and cables age and their insulation's leakage is set in place on a resistor in the
//! vehicle's electrics, so no network changes its topology.

use kn_couple_damage::Leak;
use kn_math::{DVec3, det};
use kn_net_core::{Domain, Handle, Network, Node, Settings};
use kn_net_dc::{Battery, Resistor};
use kn_net_fluid::HYDRAULIC_OIL;
use kn_physics::{BodyDesc, BodyId, Drive, ExternalKind, ExternalRowId, JointKind, Material, Pose, RowSide, World};
use kn_units::{
    Coulombs, CubicMetersPerSecond, Joules, KilogramsPerCubicMeter, Meters, NewtonSecondsPerMeter, Newtons, Ohms,
    PascalSeconds, Pascals, Seconds, SquareMeters,
};
use kn_wear::{Bearing, BearingStage, Clutch, Filter, Hose, Insulation, Pad};

use super::crew::{Count, Crew, GRAVITY, Scene, Step};
use super::keep;
use super::supply::Supply;
use crate::hash::Hasher;
use crate::rig::{Rig, cuboid};
use crate::rng::Rng;
use crate::save::part;

/// The hill's grade.
const GRADE: f64 = 0.1;
/// A vehicle's mass, kg.
const MASS: f64 = 2500.0;
/// The descent held, m/s.
const DOWN: f64 = 12.0;
/// The climb's steady speed, m/s.
const UP: f64 = 8.0;
/// The descent's and the climb's lengths, s.
const LEGS: (f64, f64) = (80.0, 120.0);
/// Each pad's clamp, N.
const CLAMP: f64 = 2000.0;
/// A disc's heat capacity (8 kg of iron), J/K, and its cooling to the air, W/K.
const DISC: (f64, f64) = (3680.0, 15.0);
/// The air, K.
const AIR: f64 = 293.15;
/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// The lines' pressure, Pa.
const LINE: f64 = 200e5;
/// Hoses on each of a vehicle's five lines.
const HOSES: usize = 17;
/// Cables on a vehicle.
const CABLES: usize = 128;

/// One working vehicle. Its networks save on their own (`Fleet::save_state`).
#[derive(serde::Serialize, serde::Deserialize)]
struct Vehicle {
    body: BodyId,
    slide: kn_physics::JointId,
    brake: ExternalRowId,
    /// The hill's downhill direction.
    down: DVec3,
    /// When its leg began, s, and whether it is going down.
    leg: (f64, bool),
    pads: [Pad; 4],
    discs: [f64; 4],
    clutch: Clutch,
    bearings: [Bearing; 6],
    revolutions: f64,
    filters: [Filter; 4],
    /// Whether each filter sent some of its flow round its element at the last commit.
    bypassing: [bool; 4],
    #[serde(skip)]
    hydraulics: Network<f64>,
    lines: [Node; 5],
    leaks: Vec<Leak>,
    cables: Vec<(Insulation, f64)>,
    #[serde(skip)]
    electrics: Network<f64>,
    leakage: Handle<Resistor>,
}

/// DW4's crew.
pub struct Fleet {
    vehicles: Vec<Vehicle>,
}

/// A part's life already spent, from `rng`: most well short of its end, some near it.
fn spent(rng: &mut Rng) -> f64 {
    let u = rng.unit();
    u * u * 1.1
}

impl Vehicle {
    /// The `k`-th vehicle, from `origin`, its parts aged from `rng`.
    fn new(world: &mut World, road: BodyId, (origin, k): (DVec3, u32), rng: &mut Rng) -> Option<Self> {
        let down = DVec3::new(1.0, -GRADE, 0.0).normalize();
        let at = origin + DVec3::new(0.0, 200.0, 8.0 * f64::from(k));
        let density = MASS / 16.0;
        let material = Material { density: KilogramsPerCubicMeter::new(density), ..Material::STEEL };
        let mut rig = Rig::new(world, 1);
        let body = rig.loose(cuboid(4.0, 2.0, 2.0), material, at, kn_math::DQuat::IDENTITY)?;
        let slide = rig.joint(JointKind::Slider { limits: None }, road, body, at, down)?;
        let side = RowSide::Joint { joint: slide, j: DVec3::X };
        let brake = world.add_external_row(&[side], ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: DOWN }).ok()?;
        let pad = || Pad::organic(SquareMeters::new(0.004), Meters::new(0.010));
        let discs = core::array::from_fn(|_| AIR + rng.range(0.0, 420.0));
        let clutch = Clutch::organic(Meters::new(0.15), Meters::new(0.10), Newtons::new(8000.0));
        let bearings = core::array::from_fn(|_| {
            let mut b = Bearing::ball(Newtons::new(40e3), Newtons::new(1.5e3));
            let life = b.modified_life(Newtons::new(6e3), 1.0, 1.0);
            b.turn(spent(rng) * life, Newtons::new(6e3), 1.0, 1.0);
            b
        });
        let flow = (CubicMetersPerSecond::new(1e-3), PascalSeconds::new(0.03));
        let filters = core::array::from_fn(|_| {
            let mut f = Filter::new(
                75.0,
                kn_units::Kilograms::new(0.1),
                (Pascals::new(0.3e5), Pascals::new(2.5e5)),
                flow,
                Some(Pascals::new(3.5e5)),
            );
            let dirt = KilogramsPerCubicMeter::new(0.05);
            f.pass(flow.0, flow.1, dirt, Seconds::new(spent(rng) * 2000.0));
            f
        });
        let mut hydraulics = Network::<f64>::new(Settings::default());
        let lines: [Node; 5] = core::array::from_fn(|_| hydraulics.node(Domain::Hydraulic));
        let mut leaks = Vec::with_capacity(5 * HOSES);
        for &line in &lines {
            hydraulics.add(Supply::new(line, LINE, 1e-9));
            for _ in 0..HOSES {
                let mut hose = Hose::braided(Pascals::new(275e5), SquareMeters::new(core::f64::consts::PI * 36e-6));
                hose.heat(Seconds::new(spent(rng) * 10_000.0 * 3600.0), hose.elastomer.limit());
                leaks.push(Leak::new(&mut hydraulics, hose, line, HYDRAULIC_OIL));
            }
        }
        let cables = (0..CABLES)
            .map(|_| {
                let mut i = Insulation::class(105.0);
                let hot = AIR + rng.range(20.0, 100.0);
                let limit = kn_units::Kelvin::from_celsius(105.0).unwrap_or(kn_units::Kelvin::STANDARD_AMBIENT);
                i.age(Seconds::new(spent(rng) * 20_000.0 * 3600.0), limit);
                (i, hot)
            })
            .collect();
        let mut electrics = Network::<f64>::new(Settings::default());
        let pos = electrics.node(Domain::Electric);
        electrics.add(Battery::lead_acid(pos, Node::REFERENCE, 6, Ohms::new(0.01), Coulombs::from_amp_hours(100.0)));
        let leakage = electrics.add(Resistor::new(pos, Node::REFERENCE, Ohms::new(1e9)));
        Some(Self {
            body,
            slide,
            brake,
            down,
            leg: (-rng.range(0.0, LEGS.0), true),
            pads: core::array::from_fn(|_| pad()),
            discs,
            clutch,
            bearings,
            revolutions: 0.0,
            filters,
            bypassing: [false; 4],
            hydraulics,
            lines,
            leaks,
            cables,
            electrics,
            leakage,
        })
    }

    /// Its speed down the hill, m/s.
    fn speed(&self, world: &World) -> f64 {
        world.velocity(self.body).map_or(0.0, |(v, _)| v.dot(self.down))
    }

    /// The share of its cold brake force the pads give at their discs' temperatures.
    fn brake_share(&self) -> f64 {
        let sum: f64 = self.pads.iter().zip(&self.discs).map(|(p, &t)| p.friction_at(kelvin(t))).sum();
        sum / (4.0 * 0.40)
    }

    /// One 60 Hz frame at `now`: the leg, the brakes and the networks.
    fn frame(&mut self, world: &mut World, now: f64) {
        let (start, down) = self.leg;
        let length = if down { LEGS.0 } else { LEGS.1 };
        if now - start >= length {
            self.leg = (now, !down);
            if down {
                // Off from the foot of the hill: the clutch slips the vehicle up to speed.
                self.clutch.slip(Joules::new(0.5 * MASS * UP * UP), kelvin(AIR + 60.0));
            }
        }
        let down = self.leg.1;
        let weight = MASS * GRAVITY * GRADE / det::sqrt(1.0 + GRADE * GRADE);
        let (cap, drive, damping) = if down {
            (4.0 * CLAMP * 0.40 * self.brake_share(), 0.0, 0.0)
        } else {
            (0.0, -(weight + 300.0 * UP), 300.0)
        };
        world.set_external_row(self.brake, ExternalKind::Bounded { cap, slope: 0.0, rate: DOWN });
        world.set_joint_drive(
            self.slide,
            Drive::Force { force: Newtons::new(drive), damping: NewtonSecondsPerMeter::new(damping) },
        );
        let speed = self.speed(world);
        let force = world.external_row_force(self.brake).unwrap_or(0.0).abs();
        let per_disc = force * speed.abs() / 4.0;
        for (pad, disc) in self.pads.iter_mut().zip(&mut self.discs) {
            pad.absorb(Joules::new(per_disc * FRAME), kelvin(*disc));
            *disc += (per_disc - DISC.1 * (*disc - AIR)) * FRAME / DISC.0;
        }
        self.revolutions += speed.abs() * FRAME / (2.0 * core::f64::consts::PI * 0.4);
    }

    /// Steps its hydraulics and electrics over a frame; gives the time they took, ms.
    fn networks(&mut self) -> f64 {
        let started = std::time::Instant::now();
        let _ = self.hydraulics.step(Seconds::new(FRAME));
        let _ = self.electrics.step(Seconds::new(FRAME));
        started.elapsed().as_secs_f64() * 1e3
    }

    /// One second's wear.
    fn wear(&mut self) {
        let second = Seconds::new(1.0);
        let contamination = self.filters.iter().map(Filter::efficiency).fold(1.0, f64::min);
        for b in &mut self.bearings {
            b.turn(self.revolutions, Newtons::new(6e3), 1.0, contamination);
        }
        self.revolutions = 0.0;
        for (f, bypassing) in self.filters.iter_mut().zip(&mut self.bypassing) {
            let pass = f.pass(
                CubicMetersPerSecond::new(1e-3),
                PascalSeconds::new(0.03),
                KilogramsPerCubicMeter::new(0.05),
                second,
            );
            *bypassing = pass.bypassed > 0.0;
        }
        for leak in &mut self.leaks {
            leak.sample(&mut self.hydraulics, second, kelvin(AIR + 60.0));
        }
        let mut conductance = 0.0;
        for (insulation, hot) in &mut self.cables {
            insulation.age(second, kelvin(*hot));
            conductance += 1.0 / insulation.resistance().value().max(1e-3);
        }
        if let Some(r) = self.electrics.get_mut(self.leakage) {
            r.set_resistance(Ohms::new(1.0 / conductance.max(1e-12)));
        }
    }
}

/// A temperature in kelvin, as a `Kelvin`.
fn kelvin(t: f64) -> kn_units::Kelvin {
    kn_units::Kelvin::new(t).unwrap_or(kn_units::Kelvin::STANDARD_AMBIENT)
}

impl Fleet {
    /// `n` vehicles side by side on the hill from `origin`, their parts aged from seed `seed`.
    #[must_use]
    pub fn new(world: &mut World, (n, seed): (u32, u64), origin: DVec3) -> Self {
        let road = world.add_body(&BodyDesc::fixed(cuboid(1.0, 1.0, 1.0), Material::STEEL, Pose::at(DVec3::Y * -50.0)));
        let mut rng = Rng::new(seed);
        let vehicles = road.map_or_else(
            |_| Vec::new(),
            |road| (0..n).filter_map(|k| Vehicle::new(world, road, (origin, k), &mut rng)).collect(),
        );
        Self { vehicles }
    }
}

impl Crew for Fleet {
    fn load(&mut self, world: &mut World, step: &Step) -> f64 {
        let Some(slot) = step.frame_in_second() else { return 0.0 };
        let mut networks = 0.0;
        for (k, v) in self.vehicles.iter_mut().enumerate() {
            v.frame(world, step.now.value());
            networks += v.networks();
            // Each vehicle commits its second's wear on its own frame of the second, so the fleet's spreads.
            if u64::try_from(k).is_ok_and(|k| k % 60 == slot) {
                v.wear();
            }
        }
        networks
    }

    fn settle(&mut self, _: &World, _: &Step) {}

    fn hash(&self, world: &World, h: &mut Hasher) {
        for v in &self.vehicles {
            h.f64(v.speed(world));
            for (p, &d) in v.pads.iter().zip(&v.discs) {
                h.f64(p.worn().value());
                h.f64(d);
            }
            h.f64(v.clutch.bite_shift().value());
            for b in &v.bearings {
                h.f64(b.consumed());
            }
            for f in &v.filters {
                h.f64(f.dirt().value());
            }
            for leak in &v.leaks {
                h.f64(leak.flow(&v.hydraulics).value());
            }
            for &line in &v.lines {
                h.f64(v.hydraulics.potential(line));
            }
            h.f64(v.electrics.get(v.leakage).map_or(0.0, |r| r.current().value()));
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        let nets = self.vehicles.iter().map(|v| keep::networks([&v.hydraulics, &v.electrics]));
        part::write(&(&self.vehicles, nets.collect::<Result<Vec<_>, _>>()?), "the vehicles")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (saved, nets): (Vec<Vehicle>, Vec<keep::Networks>) = part::read(bytes, "the vehicles")?;
        part::same("the vehicles", saved.len(), self.vehicles.len())?;
        part::same("the vehicles' networks", nets.len(), self.vehicles.len())?;
        for ((here, mut v), nets) in self.vehicles.iter_mut().zip(saved).zip(&nets) {
            [v.hydraulics, v.electrics] = keep::reload([&mut here.hydraulics, &mut here.electrics], nets)?;
            *here = v;
        }
        Ok(())
    }

    fn count(&self, world: &World, out: &mut Count) {
        for v in &self.vehicles {
            out.faded += usize::from(v.brake_share() < 0.9);
            out.runaway += usize::from(v.speed(world) > DOWN + 3.0);
            out.leaking += v.leaks.iter().filter(|l| l.hose.leak().value() > 0.0).count();
            out.bypassed += v.bypassing.iter().filter(|&&b| b).count();
            out.failing += v.bearings.iter().filter(|b| b.stage() != BearingStage::Sound).count();
            out.insulation += v.cables.iter().filter(|(i, _)| i.broken_down()).count();
            out.hottest = out.hottest.max(v.discs.iter().copied().fold(0.0, f64::max) - 273.15);
        }
    }
}

/// DW4 at `scale`: a hundred vehicles a unit of scale.
#[must_use]
pub fn dw4(scale: u32) -> Scene {
    let mut scene = Scene::new();
    let fleet = Fleet::new(scene.world_mut(), (100 * scale.max(1), 0xD4), DVec3::ZERO);
    scene.add(Box::new(fleet));
    scene
}
