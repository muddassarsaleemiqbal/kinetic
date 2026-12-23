//! DW5, an industrial fire and the steel softening over it (`damage-wear.md` §5.1): at ×1, ten burning pools each
//! under a loaded steel portal frame with a pressurised hydraulic hose run past it, and two lithium-ion battery racks
//! with a shorted cell each. A minute in, the fires are fought: foam on a third, powder on a third (for ten seconds,
//! and a frame still past the fuel's autoignition lights it again), and the enclosed ones are flooded with CO₂.
//!
//! Each frame each fire burns at its pool's rate times its room's oxygen and the bare share foam leaves; the plume's
//! gas heats each weld at its height ([`HeatedJoint`]), so the world breaks a weld the frame its load passes what the
//! steel has left; each hose ages in the gas at its height and splits once its burst pressure falls under its line's;
//! the racks run away cell by cell. The gusts of §5.1 are left out: the plume here stands upright.

use kn_couple_fire::{Agent, Fire, HeatedJoint, Plume};
use kn_fire::{Exposure, Fuel, Made, Pool, Room, Source};
use kn_math::DVec3;
use kn_physics::{BodyDesc, BodyId, JointDesc, JointKind, Material, Member, Pose, Section, Shape, World};
use kn_storage::cell::Chemistry;
use kn_storage::lithium::{cell, reactions};
use kn_storage::pack::{Pack, Thermal};
use kn_structure::Tempered;
use kn_units::{
    Amps, CubicMeters, CubicMetersPerSecond, JoulesPerKelvin, Kelvin, Meters, Pascals, Seconds, SquareMeters,
    WattsPerKelvin,
};
use kn_wear::Hose;

use super::crew::{Count, Crew, Scene, Step};
use crate::hash::Hasher;
use crate::save::part;

/// When the fires are fought, s.
const FOUGHT: f64 = 60.0;
/// How long powder is sprayed, s.
const POWDER: f64 = 10.0;
/// The hydraulic lines' pressure, Pa.
const LINE: f64 = 200e5;
/// A frame, s.
const FRAME: f64 = 1.0 / 60.0;

/// One site: a portal frame over a pool.
#[derive(serde::Serialize, serde::Deserialize)]
pub(super) struct Site {
    /// The fire.
    pub(super) fire: Fire,
    /// The pool's centre, world.
    pub(super) pool: DVec3,
    /// Its room, if it is enclosed.
    pub(super) room: Option<Room>,
    /// How it is fought.
    pub(super) agent: Option<Agent>,
    /// Its welds and their heights over the pool, m.
    pub(super) welds: Vec<(HeatedJoint, f64)>,
    /// Its hose and its height, m.
    pub(super) hose: (Hose, f64),
    /// The heat its fire released over the last frame, W.
    pub(super) heat: f64,
}

/// DW5's crew.
pub struct Fires {
    sites: Vec<Site>,
    racks: Vec<Pack>,
}

/// A joint's member: a square of side `side`, m, in structural steel, or as strong a one cold of 6082-T6 (its heat-softened seams made up for by thicker ends).
fn weld(side: f64, made: Made) -> Member {
    let (side, material) = match made {
        Made::Steel => (side, Material::STEEL),
        Made::Aluminium => {
            let metal = Tempered::AL_6082_T6.of(Material::ALUMINIUM, 0.0);
            (side * libm::cbrt(Material::STEEL.yield_strength.value() / metal.yield_strength.value()), metal)
        }
    };
    Member { section: Section::Rectangle { y: Meters::new(side), z: Meters::new(side) }, material }
}

/// The k-th site's portal frame at `at` in `world`: a footing, two 3 m columns 4 m apart welded to it, a 4.4 m beam
/// welded across their tops and a 2 t steel block welded on the beam's middle. The welds are sized to carry the
/// frame cold at about a third to two fifths of their strength, so they give way once the steel keeps less than that,
/// past about 620 °C. One of aluminium is as strong cold. Gives its welds with their heights, and the block.
pub(super) fn portal(world: &mut World, at: DVec3, made: Made) -> Option<(Vec<(HeatedJoint, f64)>, BodyId)> {
    let metal = match made {
        Made::Steel => Material::STEEL,
        Made::Aluminium => Material::ALUMINIUM,
    };
    let fixed =
        |size: DVec3, centre: DVec3| BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at + centre));
    let free = |size: DVec3, centre: DVec3| BodyDesc::dynamic(Shape::cuboid(size), metal, Pose::at(at + centre));
    let footing = world.add_body(&fixed(DVec3::new(5.0, 0.2, 0.6), DVec3::Y * -0.1)).ok()?;
    let column = DVec3::new(0.2, 3.0, 0.2);
    let left = world.add_body(&free(column, DVec3::new(-2.0, 1.501, 0.0))).ok()?;
    let right = world.add_body(&free(column, DVec3::new(2.0, 1.501, 0.0))).ok()?;
    let beam = world.add_body(&free(DVec3::new(4.4, 0.3, 0.15), DVec3::new(0.0, 3.152, 0.0))).ok()?;
    let block = Shape::cuboid(DVec3::new(0.8, 0.4, 0.8));
    let block = BodyDesc::dynamic(block, Material::STEEL, Pose::at(at + DVec3::new(0.0, 3.503, 0.0)));
    let load = world.add_body(&block).ok()?;
    let mut welds = Vec::new();
    let mut join = |a: BodyId, b: BodyId, (pa, pb): (DVec3, DVec3), member: Member, height: f64| -> Option<()> {
        let desc = JointDesc::new(JointKind::Fixed, pa, pb, DVec3::Y).with_member(member);
        let joint = world.add_joint(a, b, &desc).ok()?;
        welds.push((HeatedJoint { joint, cold: member, metal: kn_fire::Member::new(made, 200.0) }, height));
        Some(())
    };
    let base = (DVec3::new(-2.0, 0.0, 0.0), DVec3::Y * -1.501);
    join(footing, left, (base.0 + DVec3::Y * 0.1, base.1), weld(0.13, made), 0.0)?;
    join(footing, right, (-base.0 + DVec3::Y * 0.1, base.1), weld(0.13, made), 0.0)?;
    join(left, beam, (DVec3::Y * 1.5, DVec3::new(-2.0, -0.151, 0.0)), weld(0.14, made), 3.0)?;
    join(right, beam, (DVec3::Y * 1.5, DVec3::new(2.0, -0.151, 0.0)), weld(0.14, made), 3.0)?;
    join(beam, load, (DVec3::Y * 0.15, DVec3::Y * -0.2), weld(0.05, made), 3.3)?;
    Some((welds, load))
}

/// A battery rack: twelve 50 Ah NMC cells in a row, its first shorted (an internal fault).
fn rack() -> Pack {
    let thermal = Thermal {
        heat_capacity: JoulesPerKelvin::new(900.0),
        adjacent: WattsPerKelvin::new(1.0),
        cooling: WattsPerKelvin::new(0.5),
        coolant: Kelvin::from_celsius(25.0).unwrap_or(Kelvin::STANDARD_AMBIENT),
    };
    let mut pack = Pack::new(cell(Chemistry::Nmc, 50.0), 12, thermal);
    if let Some(first) = pack.cells_mut().first_mut() {
        first.set_short(0.005);
    }
    pack
}

impl Fires {
    /// Each fire: its pool's centre, the heat it released over the last frame (W) and whether it burns.
    pub fn fires(&self) -> impl Iterator<Item = (DVec3, f64, bool)> + '_ {
        self.sites.iter().map(|s| (s.pool, s.heat, s.fire.burning))
    }

    /// `sites` fires and `racks` racks, laid out on a 12 m grid from `origin`.
    #[must_use]
    pub fn new(world: &mut World, (sites, racks): (usize, usize), origin: DVec3) -> Self {
        let mut out = Vec::with_capacity(sites);
        for k in 0..sites {
            let n = u32::try_from(k).unwrap_or(0);
            let at = origin + DVec3::new(f64::from(n % 10) * 12.0, 0.0, f64::from(n / 10) * 12.0);
            let Some((welds, _)) = portal(world, at, Made::Steel) else { continue };
            let fuel = if k.is_multiple_of(2) { Fuel::DIESEL } else { Fuel::PETROL };
            let area = 0.5 + 0.25 * f64::from(n % 4);
            let mut fire = Fire::unlit(Pool { fuel, area: SquareMeters::new(area) });
            let room = k.is_multiple_of(5).then(|| Room::alight(CubicMeters::new(120.0)));
            fire.offer(Source::Surface(Kelvin::from_celsius(400.0).unwrap_or(Kelvin::STANDARD_AMBIENT)), 0.2095);
            let agent = match k % 3 {
                1 => Some(Agent::Foam { cover: 1.0 }),
                2 => Some(Agent::Powder),
                _ => None,
            };
            let hose = Hose::braided(Pascals::new(275e5), SquareMeters::new(core::f64::consts::PI * 0.006 * 0.006));
            out.push(Site { fire, pool: at, room, agent, welds, hose: (hose, 1.5), heat: 0.0 });
        }
        Self { sites: out, racks: (0..racks).map(|_| rack()).collect() }
    }
}

impl Site {
    /// One 60 Hz frame at `now`, fought with `agent` and its room, if any, flooded with CO₂ or not.
    pub(super) fn frame(&mut self, world: &mut World, now: f64, (agent, flood): (Option<Agent>, bool)) {
        let hottest = self.welds.iter().map(|(w, _)| w.metal.temperature.value()).fold(293.15, f64::max);
        let surface = Kelvin::new(hottest).unwrap_or(Kelvin::STANDARD_AMBIENT);
        let (oxygen, factor) = self.room.map_or((0.2095, 1.0), |r| (r.oxygen, r.oxygen_factor()));
        let heat = self.fire.step(agent, surface, oxygen, factor);
        if let Some(room) = &mut self.room {
            // CO₂ at the rate that leaves two thirds air after a minute, about 34 % CO₂ (dilution, §413).
            let flood = if flood { -room.volume.value() * libm::log(0.66) / 60.0 } else { 0.0 };
            room.step(&self.fire.pool, CubicMetersPerSecond::new(flood), Seconds::new(FRAME));
            if !room.burning {
                self.fire.burning = false;
            }
        }
        self.heat = heat.value();
        let diameter = libm::sqrt(4.0 * self.fire.pool.area.value() / core::f64::consts::PI);
        let plume = Plume { heat, diameter };
        for (joint, height) in &mut self.welds {
            if !world.is_broken(joint.joint) {
                joint.heat(world, Exposure::Gas(plume.gas(*height)), Seconds::new(now), Seconds::new(FRAME));
            }
        }
        let (hose, height) = &mut self.hose;
        hose.heat(Seconds::new(FRAME), plume.gas(*height));
        hose.check(Pascals::new(LINE));
    }
}

impl Crew for Fires {
    fn load(&mut self, world: &mut World, step: &Step) -> f64 {
        if !step.frame() {
            return 0.0;
        }
        let now = step.now.value();
        for site in &mut self.sites {
            let powder_done = matches!(site.agent, Some(Agent::Powder)) && now >= FOUGHT + POWDER;
            let agent = if now < FOUGHT || powder_done { None } else { site.agent };
            site.frame(world, now, (agent, now >= FOUGHT));
        }
        for rack in &mut self.racks {
            rack.advance(Amps::ZERO, Seconds::new(FRAME));
        }
        0.0
    }

    fn settle(&mut self, _: &World, _: &Step) {}

    fn hash(&self, world: &World, h: &mut Hasher) {
        for site in &self.sites {
            h.u64(u64::from(site.fire.burning));
            h.f64(site.heat);
            for (joint, _) in &site.welds {
                h.f64(joint.metal.temperature.value());
                h.u64(u64::from(world.is_broken(joint.joint)));
            }
            h.f64(site.hose.0.burst_pressure().value());
            h.f64(site.room.map_or(0.0, |r| r.oxygen));
        }
        for rack in &self.racks {
            for &t in rack.temperatures() {
                h.f64(t);
            }
        }
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(&self.sites, &self.racks), "the fires")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (sites, racks): (Vec<Site>, Vec<Pack>) = part::read(bytes, "the fires")?;
        part::same("the fires", sites.len(), self.sites.len())?;
        part::same("the racks", racks.len(), self.racks.len())?;
        (self.sites, self.racks) = (sites, racks);
        Ok(())
    }

    fn count(&self, world: &World, out: &mut Count) {
        for site in &self.sites {
            out.burning += usize::from(site.fire.burning);
            for (joint, _) in &site.welds {
                out.broken += usize::from(world.is_broken(joint.joint));
                out.hottest = out.hottest.max(joint.metal.temperature.to_celsius());
            }
            out.leaking += usize::from(site.hose.0.leak().value() > 0.0);
        }
        for rack in &self.racks {
            let burning = reactions(rack.spec().chemistry);
            out.runaway += rack.reactants().iter().filter(|r| r.spent(burning) > 0.9).count();
        }
    }
}

/// DW5 at `scale`: ten fires and two racks a unit of scale.
#[must_use]
pub fn dw5(scale: u32) -> Scene {
    let mut scene = Scene::new();
    let n = usize::try_from(scale).unwrap_or(1);
    let fires = Fires::new(scene.world_mut(), (10 * n, 2 * n), DVec3::ZERO);
    scene.add(Box::new(fires));
    scene
}
