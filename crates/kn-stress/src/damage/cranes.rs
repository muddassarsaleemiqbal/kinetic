//! DW3, cranes and excavators fatiguing over a simulated year (`damage-wear.md` §5.1): at ×1, twenty cranes (a 20 m,
//! 6 t boom lifting 12 t in a minute's cycle) and twenty excavators (a 6 m, 2 t boom digging 3 t in twenty seconds),
//! each with 400 fatigue hot-spots along its boom, 60 bearings, ten hoses, ten filters and a painted surface by the
//! sea.
//!
//! Live, each boom luffs on a row on its root hinge, its hook load put at its tip, and each 60 Hz frame its 400
//! hot-spots read the root's bending as the world solves it (the row's moment over the root's section modulus),
//! falling along the boom as a cantilever's does (`σ(x) = σ_root (1 − x/L)`) and raised at each by its detail's stress
//! concentration (1 to 2.5, a weld toe's to a poor detail's). At each duty cycle's end each hot-spot keeps its damage
//! rate. A year is not simulated: the crew's time skip ([`Crew::skip`]) advances everything in closed form over twelve
//! monthly segments at the year's working share (inland 8 h a day, 5 days a week; on the quay three shifts, every
//! day), as §5.2 means: Miner's sum at the duty rate, bearings at their duty's revolutions, hoses ageing in their oil,
//! filters loading, the paint and steel corroding in their atmosphere (C5 on the quay for half, C4 inland for the
//! rest). A hot-spot that breaks through lets its boom go: the next frame its root is given no strength and the world
//! breaks it. Hose impulses are not extrapolated: their spikes are counted live only.

use kn_corrosion::{Class, Finish, Metal, Segment as Atmosphere, Surface};
use kn_fatigue::{Curve, Detail, HotSpot, Mean, Segment, Stage};
use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, ExternalKind, ExternalRowId, JointId, JointKind, Material, Member, Pose, RowSide, Section, World,
};
use kn_units::{
    CubicMetersPerSecond, KilogramsPerCubicMeter, Meters, Newtons, PascalSeconds, Pascals, Seconds, SquareMeters,
};
use kn_wear::{Bearing, BearingStage, Filter, Hose};

use super::crew::{Count, Crew, GRAVITY, Scene, Step};
use crate::hash::Hasher;
use crate::rig::{Rig, cuboid};
use crate::rng::Rng;
use crate::save::part;

/// Hot-spots on a boom.
const SPOTS: usize = 400;
/// Bearings on a machine.
const BEARINGS: usize = 60;
/// Hoses and filters on a machine.
const LINES: usize = 10;
/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;
/// A year, s.
pub const YEAR: f64 = 365.0 * 86_400.0;
/// The share of the year an inland machine works: 8 h a day, 5 days a week.
const WORKING: f64 = (8.0 / 24.0) * (5.0 / 7.0);
/// The share a machine on the quay works: three shifts, 18 h a day, every day.
const QUAY: f64 = 18.0 / 24.0;
/// How far a boom luffs each cycle, rad.
const LUFF: f64 = 0.3;

/// A machine's make: its boom's length, mass and root section, its hook load and its cycle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
struct Make {
    length: f64,
    mass: f64,
    root: f64,
    load: f64,
    cycle: f64,
}

/// A crane's and an excavator's.
const CRANE: Make = Make { length: 20.0, mass: 6000.0, root: 0.5, load: 12_000.0, cycle: 60.0 };
/// An excavator's.
const EXCAVATOR: Make = Make { length: 6.0, mass: 2000.0, root: 0.3, load: 3000.0, cycle: 20.0 };

/// One machine.
#[derive(serde::Serialize, serde::Deserialize)]
struct Machine {
    make: Make,
    boom: BodyId,
    hinge: JointId,
    luff: ExternalRowId,
    /// Each hot-spot, where it is along the boom (m from the root) and its stress concentration.
    spots: Vec<(HotSpot, f64, f64)>,
    bearings: Vec<Bearing>,
    hoses: Vec<Hose>,
    filters: Vec<Filter>,
    surface: Surface,
    /// Whether it stands on the quay.
    coastal: bool,
    /// Its boom's turns since the wear last committed, revolutions.
    turned: f64,
    /// How far into its cycle it is, s.
    into: f64,
    /// Whether its boom has broken off at a fractured hot-spot.
    broken: bool,
}

/// The duty at `t` into a cycle of `length`: the luff rate, rad/s, and whether the hook is loaded.
fn duty(t: f64, length: f64) -> (f64, bool) {
    let rate = LUFF / (length / 4.0);
    match ((t / length) * 4.0).clamp(0.0, 3.999) {
        p if p < 1.0 => (rate, true),
        p if p < 2.0 => (0.0, true),
        p if p < 3.0 => (-rate, true),
        _ => (0.0, false),
    }
}

impl Machine {
    /// A machine of `make` at `at`, its details drawn from `rng`.
    fn new(world: &mut World, make: Make, at: DVec3, rng: &mut Rng) -> Option<Self> {
        let base = world.add_body(&BodyDesc::fixed(cuboid(1.0, 1.0, 1.0), Material::STEEL, Pose::at(at))).ok()?;
        let size = DVec3::new(make.length, make.root, make.root);
        let density = make.mass / (size.x * size.y * size.z);
        let material = Material { density: KilogramsPerCubicMeter::new(density), ..Material::STEEL };
        let turn = DQuat::from_rotation_z(0.5);
        let pivot = at + DVec3::Y * 0.6;
        let mut rig = Rig::new(world, 1);
        let boom =
            rig.part(cuboid(size.x, size.y, size.z), material, pivot + turn * DVec3::X * (size.x / 2.0), turn)?;
        let desc = rig.desc(JointKind::Hinge { limits: None }, base, boom, pivot, DVec3::Z)?;
        let root = Section::Rectangle { y: Meters::new(make.root), z: Meters::new(make.root) };
        let hinge = rig.add(base, boom, &desc.with_member(Member { section: root, material: Material::STEEL }))?;
        let side = RowSide::Joint { joint: hinge, j: DVec3::X };
        let luff = world.add_external_row(&[side], ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate: 0.0 }).ok()?;
        let categories = [71e6, 80e6, 90e6, 112e6];
        let spots = (0..SPOTS)
            .map(|i| {
                let category = categories.get(rng.below(categories.len())).copied().unwrap_or(71e6);
                let detail = Detail { curve: Curve::steel(Pascals::new(category)), mean: Mean::Welded };
                let x = make.length * f64::from(u32::try_from(i).unwrap_or(0))
                    / f64::from(u32::try_from(SPOTS).unwrap_or(1));
                (HotSpot::new(detail), x, rng.range(1.0, 2.5))
            })
            .collect();
        let flow = (CubicMetersPerSecond::new(1e-3), PascalSeconds::new(0.03));
        let filter = || {
            Filter::new(
                75.0,
                kn_units::Kilograms::new(0.1),
                (Pascals::new(0.3e5), Pascals::new(2.5e5)),
                flow,
                Some(Pascals::new(3.5e5)),
            )
        };
        let hose = || Hose::braided(Pascals::new(275e5), SquareMeters::new(core::f64::consts::PI * 64e-6));
        let mut surface = Surface::new(Metal::CarbonSteel, Finish::Painted);
        if rng.chance(0.3) {
            surface.chip();
        }
        Some(Self {
            make,
            boom,
            hinge,
            luff,
            spots,
            bearings: (0..BEARINGS).map(|_| Bearing::ball(Newtons::new(60e3), Newtons::new(2e3))).collect(),
            hoses: (0..LINES).map(|_| hose()).collect(),
            filters: (0..LINES).map(|_| filter()).collect(),
            surface,
            coastal: rng.chance(0.5),
            turned: 0.0,
            into: 0.0,
            broken: false,
        })
    }

    /// One 60 Hz frame at `now`: the duty's luff and hook, the hot-spots' samples and the cycle's end.
    fn frame(&mut self, world: &mut World, now: f64) {
        // A hot-spot broken through lets the boom go: its root is given no strength, and the world breaks it.
        if !self.broken && self.spots.iter().any(|(s, _, _)| matches!(s.stage(), Stage::Fractured)) {
            self.broken = true;
            let mut spent = Member {
                section: Section::Rectangle { y: Meters::new(self.make.root), z: Meters::new(self.make.root) },
                material: Material::STEEL,
            };
            spent.material.yield_strength = Pascals::new(1.0);
            spent.material.ultimate_strength = Pascals::new(1.0);
            world.set_joint_member(self.hinge, spent);
            world.set_external_row(self.luff, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 });
        }
        if self.broken {
            return;
        }
        let (rate, _) = duty(now % self.make.cycle, self.make.cycle);
        world.set_external_row(self.luff, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate });
        // The luff row holds the boom's moment about its root: the root's bending stress over its section modulus.
        let moment = world.external_row_force(self.luff).unwrap_or(0.0);
        let bending = moment / (self.make.root * self.make.root * self.make.root / 6.0);
        for (spot, x, scf) in &mut self.spots {
            spot.sample(Pascals::new(bending * (1.0 - *x / self.make.length) * *scf));
        }
        self.turned += rate.abs() * FRAME / core::f64::consts::TAU;
        self.into += FRAME;
        if self.into >= self.make.cycle {
            self.into -= self.make.cycle;
            for (spot, _, _) in &mut self.spots {
                spot.end_duty_cycle(Seconds::new(self.make.cycle));
            }
            for hose in &mut self.hoses {
                hose.pressure(Pascals::new(250e5));
            }
            let load = Newtons::new(self.make.load * GRAVITY / 2.0);
            for b in &mut self.bearings {
                b.turn(self.turned, load, 1.0, 1.0);
            }
            self.turned = 0.0;
        }
    }

    /// Puts its hook load at its boom's tip for the coming step.
    fn hook(&self, world: &mut World, now: f64) {
        let (_, hooked) = duty(now % self.make.cycle, self.make.cycle);
        if let (true, false, Some(pose)) = (hooked, self.broken, world.pose(self.boom)) {
            let tip = pose.position + pose.rotation * DVec3::X * (self.make.length / 2.0);
            world.apply_force(self.boom, DVec3::Y * (-self.make.load * GRAVITY), tip);
        }
    }

    /// Skips `elapsed` in closed form at the working share.
    fn skip(&mut self, elapsed: f64) {
        let share = if self.coastal { QUAY } else { WORKING };
        let months: Vec<Segment> = (0..12).map(|_| Segment { duration: Seconds::new(elapsed / 12.0), share }).collect();
        for (spot, _, _) in &mut self.spots {
            let _ = spot.advance_calendar(Seconds::new(elapsed), &months);
        }
        let working = elapsed * share;
        let turns = working / self.make.cycle * 2.0 * LUFF / core::f64::consts::TAU;
        let load = Newtons::new(self.make.load * GRAVITY / 2.0);
        for b in &mut self.bearings {
            b.turn(turns, load, 1.0, 1.0);
        }
        let oil = kn_units::Kelvin::from_celsius(70.0).unwrap_or(kn_units::Kelvin::STANDARD_AMBIENT);
        for hose in &mut self.hoses {
            hose.heat(Seconds::new(working), oil);
        }
        let (flow, viscosity) = (CubicMetersPerSecond::new(1e-3), PascalSeconds::new(0.03));
        for f in &mut self.filters {
            f.pass(flow, viscosity, KilogramsPerCubicMeter::new(0.01), Seconds::new(working));
        }
        let class = if self.coastal { Class::C5 } else { Class::C4 };
        self.surface.advance_calendar(Seconds::new(elapsed), &[Atmosphere { duration: Seconds::new(elapsed), class }]);
    }
}

/// DW3's crew.
pub struct Cranes {
    machines: Vec<Machine>,
}

impl Cranes {
    /// `n` cranes and `n` excavators in rows from `origin`, their details from seed `seed`.
    #[must_use]
    pub fn new(world: &mut World, (n, seed): (u32, u64), origin: DVec3) -> Self {
        let mut rng = Rng::new(seed);
        let mut machines = Vec::new();
        for k in 0..n {
            for (row, make) in [(0.0, CRANE), (40.0, EXCAVATOR)] {
                let at = origin + DVec3::new(row, 0.0, 30.0 * f64::from(k));
                machines.extend(Machine::new(world, make, at, &mut rng));
            }
        }
        Self { machines }
    }
}

impl Crew for Cranes {
    fn load(&mut self, world: &mut World, step: &Step) -> f64 {
        let now = step.now.value();
        for m in &mut self.machines {
            if step.frame() {
                m.frame(world, now);
            }
            m.hook(world, now);
        }
        0.0
    }

    fn settle(&mut self, _: &World, _: &Step) {}

    fn skip(&mut self, elapsed: Seconds) {
        for m in &mut self.machines {
            m.skip(elapsed.value());
        }
    }

    fn hash(&self, _: &World, h: &mut Hasher) {
        for m in &self.machines {
            for (spot, _, _) in &m.spots {
                h.f64(spot.damage());
            }
            for b in &m.bearings {
                h.f64(b.consumed());
            }
            h.f64(m.surface.loss().value());
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&self.machines, "the cranes")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        part::over(bytes, &mut self.machines, "the cranes")
    }

    fn count(&self, world: &World, out: &mut Count) {
        for m in &self.machines {
            out.broken += usize::from(world.is_broken(m.hinge));
            for (spot, _, _) in &m.spots {
                out.miner = out.miner.max(spot.damage());
                match spot.stage() {
                    Stage::Initiating { .. } => {}
                    Stage::Fractured => out.fractured += 1,
                    _ => out.cracked += 1,
                }
            }
            out.failing += m.bearings.iter().filter(|b| b.stage() != BearingStage::Sound).count();
            out.leaking += m.hoses.iter().filter(|h| h.leak().value() > 0.0).count();
            out.corroded = out.corroded.max(m.surface.loss().value() * 1e3);
        }
    }
}

/// DW3 at `scale`: twenty cranes and twenty excavators a unit of scale.
#[must_use]
pub fn dw3(scale: u32) -> Scene {
    let mut scene = Scene::new();
    let cranes = Cranes::new(scene.world_mut(), (20 * scale.max(1), 0xD3), DVec3::ZERO);
    scene.add(Box::new(cranes));
    scene
}
