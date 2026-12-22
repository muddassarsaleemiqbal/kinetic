//! The fatigue and corrosion rig (`damage-wear.md` §8.2, bench 3): an excavator boom's weld toe cycled at a hundred
//! times its duty's pace, and three steel plates ageing side by side on the coast.
//!
//! - **The weld toe:** an EN 1993-1-9 category-71 detail (a transverse fillet's toe) at the foot of a boom bolted to its
//!   stand and pulled down at its end in twenty-second digging cycles, its stress swinging through 100 MPa each. The rig
//!   runs a cycle in a fifth of a second, a hundred times the duty's pace; the weld's stress follows from the loads the
//!   world has on the boom ([`WeldFatigue`]) and is counted by rainflow into Miner's sum. Each cycle closes as a
//!   twenty-second duty cycle, so its damage rate is the real duty's. By hand, `N = 2 × 10⁶ (71 / 100)³` ≈ 716,000
//!   cycles to break through, about 40 hours at the rig's pace: a time skip takes it on in closed form, a year at a
//!   time at the duty's working share (8 h a day, 5 days a week), and the crack shows past `D = 0.75`.
//! - **The plates:** carbon steel painted, painted and chipped through, and hot-dip galvanised with 85 µm of zinc (EN
//!   ISO 1461's mean for steel over 6 mm), aged by the same skips in ISO 9223's C5 air ([`Surface`]).

use kn_corrosion::{Class, Finish, Metal, Segment as Air, Surface};
use kn_couple_damage::{Hold, Port, WeldFatigue, WeldedFrame};
use kn_fatigue::{Curve, Detail, HotSpot, Mean, Segment, Stage};
use kn_math::{DVec3, det};
use kn_physics::{
    BodyDesc, BodyId, BodyLoad, JointDesc, JointKind, MassProperties, Material, Member, Pose, Section, Settings, Shape,
    World,
};
use kn_structure::{Beam, Node, Toe};
use kn_units::{Meters, Pascals, Seconds};

use super::cranes::YEAR;

/// The weld's stress range from the pull, Pa.
const RANGE: f64 = 100e6;
/// The boom: a square steel bar's side and length, m, in this many nodes. Stiff enough (28 Hz) that the rig's 5 Hz pace
/// does not shake it: one twice as long swings at 7 Hz, and the same pull tires its weld seven times as fast.
const SIDE: f64 = 0.3;
const LENGTH: f64 = 3.0;
const NODES: u32 = 24;
/// The duty's cycle, s; the rig runs it in [`SAMPLES`] frames of four steps, a hundred times faster.
const CYCLE: f64 = 20.0;
/// The share of the year the boom works: 8 h a day, 5 days a week.
const WORKING: f64 = (8.0 / 24.0) * (5.0 / 7.0);
/// Samples a rig cycle: a 60 fps frame's each, a fifth of a second.
const SAMPLES: u32 = 12;

/// What the rig reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wearing {
    /// The weld toe's Miner sum.
    pub damage: f64,
    /// Its crack.
    pub stage: Stage,
    /// Duty cycles run live.
    pub cycles: u64,
    /// Calendar years skipped.
    pub years: u32,
    /// The plates' steel lost, µm: painted, chipped, galvanised.
    pub loss: [f64; 3],
    /// The galvanised plate's zinc left, µm.
    pub zinc: f64,
}

/// The fatigue and corrosion rig.
pub struct FatigueRig {
    world: World,
    boom: Boom,
    plates: [Surface; 3],
    /// The sample within the cycle.
    sample: u32,
    cycles: u64,
    years: u32,
}

impl FatigueRig {
    /// The rig with its weld toe sound and its plates new; `None` only if the world would not take its boom.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut world = World::new(Settings::default());
        let fixed = |size: DVec3, at: DVec3| BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at));
        // The boom on its stand, and the three plates on their rack.
        let stand = world.add_body(&fixed(DVec3::new(0.6, 1.5, 0.6), DVec3::new(-0.6, 0.75, 0.0))).ok()?;
        let boom = Boom::on(&mut world, stand)?;
        for z in [-0.8, 0.0, 0.8] {
            let _ = world.add_body(&fixed(DVec3::new(0.02, 0.6, 0.6), DVec3::new(-2.5, 0.5, 2.0 + z)));
        }
        let galvanised = Finish::Galvanised(Meters::new(85e-6));
        let mut chipped = Surface::new(Metal::CarbonSteel, Finish::Painted);
        chipped.chip();
        let plates =
            [Surface::new(Metal::CarbonSteel, Finish::Painted), chipped, Surface::new(Metal::CarbonSteel, galvanised)];
        Some(Self { world, boom, plates, sample: 0, cycles: 0, years: 0 })
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 60 fps frame: the boom pulled on through its cycle and its weld's stress counted, and a duty cycle closed at
    /// each cycle's end.
    pub fn frame(&mut self) {
        if matches!(self.stage(), Stage::Fractured) {
            return;
        }
        for quarter in 0..4 {
            let phase = f64::from(4 * self.sample + quarter) / f64::from(4 * SAMPLES);
            let share = 0.5 * (1.0 - det::cos(core::f64::consts::TAU * phase));
            self.boom.pull(&mut self.world, share);
        }
        self.sample += 1;
        if self.sample >= SAMPLES {
            self.sample = 0;
            self.cycles += 1;
            for spot in &mut self.boom.fatigue.spots {
                spot.end_duty_cycle(Seconds::new(CYCLE));
            }
        }
    }

    /// Where the weld's crack stands.
    fn stage(&self) -> Stage {
        self.boom.fatigue.spots.first().map_or(Stage::at(0.0), HotSpot::stage)
    }

    /// Skips a calendar year: the weld toe at its duty's rate and working share, the plates in C5 air.
    pub fn skip_year(&mut self) {
        let months: Vec<Segment> =
            (0..12).map(|_| Segment { duration: Seconds::new(YEAR / 12.0), share: WORKING }).collect();
        for spot in &mut self.boom.fatigue.spots {
            let _ = spot.advance_calendar(Seconds::new(YEAR), &months);
        }
        for plate in &mut self.plates {
            plate.advance_calendar(Seconds::new(YEAR), &[Air { duration: Seconds::new(YEAR), class: Class::C5 }]);
        }
        self.years += 1;
    }

    /// What the rig reads.
    #[must_use]
    pub fn reading(&self) -> Wearing {
        let [a, b, c] = &self.plates;
        Wearing {
            damage: self.boom.fatigue.spots.first().map_or(0.0, HotSpot::damage),
            stage: self.stage(),
            cycles: self.cycles,
            years: self.years,
            loss: [a, b, c].map(|p| p.loss().value() * 1e6),
            zinc: c.zinc_left().value() * 1e6,
        }
    }
}

/// The boom, its frame and its foot's weld.
struct Boom {
    body: BodyId,
    welded: WeldedFrame,
    fatigue: WeldFatigue,
    /// The pull at its end that swings the weld through [`RANGE`], N.
    most: f64,
}

impl Boom {
    /// A steel bar bolted by its foot to the side of `stand`, 1.35 m up.
    fn on(world: &mut World, stand: BodyId) -> Option<Self> {
        let half = LENGTH / 2.0;
        let pitch = LENGTH / f64::from(NODES);
        let shape = Shape::cuboid(DVec3::new(LENGTH, SIDE, SIDE));
        let body = BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(half - 0.3, 1.35, 0.0)));
        let body = world.add_body(&body).ok()?;
        let bolted = JointDesc::new(JointKind::Fixed, DVec3::new(0.3, 0.6, 0.0), DVec3::X * -half, DVec3::X);
        world.add_joint(stand, body, &bolted).ok()?;
        // Each node a slice of the bar.
        let slice = MassProperties::of(&Shape::cuboid(DVec3::new(pitch, SIDE, SIDE)), &Material::STEEL);
        let at = |k: u32| DVec3::X * (pitch * (f64::from(k) + 0.5) - half);
        let nodes = (0..NODES).map(|k| Node { at: at(k), mass: slice.mass, inertia: slice.inertia }).collect();
        let side = Meters::new(SIDE);
        let member = Member { section: Section::Rectangle { y: side, z: side }, material: Material::STEEL };
        let beams: Vec<Beam> = (1..usize::try_from(NODES).ok()?).map(|k| Beam { a: k - 1, b: k, member }).collect();
        let foot = Port { at: DVec3::X * -half, hold: Hold::Firm };
        let end = Port { at: DVec3::X * half, hold: Hold::Loose };
        let welded = WeldedFrame::new(nodes, &beams, &[foot, end]).ok()?;
        let toe = Toe { beam: 0, along: Meters::new(-pitch / 2.0), fibre: [side * 0.5, Meters::new(0.0)] };
        let detail = Detail { curve: Curve::steel(Pascals::new(71e6)), mean: Mean::Welded };
        let fatigue = WeldFatigue::new(body, &welded, &[(toe, detail)])?;
        // `σ = 6 F (L − ½ pitch) / a³` at the toe.
        let most = RANGE * SIDE * SIDE * SIDE / (6.0 * (LENGTH - pitch / 2.0));
        Some(Self { body, welded, fatigue, most })
    }

    /// A step of `world` with `share` of the pull on its end.
    fn pull(&mut self, world: &mut World, share: f64) {
        let Some(pose) = world.pose(self.body) else { return };
        let at = pose.transform_point(DVec3::X * (LENGTH / 2.0));
        let hook = BodyLoad { at, force: DVec3::Y * (-self.most * share), moment: DVec3::ZERO };
        world.apply_force(self.body, hook.force, hook.at);
        world.step();
        self.fatigue.sample(world, &self.welded, &[hook]);
    }
}

#[cfg(test)]
mod tests {
    use kn_fatigue::Curve;
    use kn_units::Pascals;

    use super::{FatigueRig, LENGTH, RANGE, SAMPLES, SIDE};

    /// A hundred of the rig's cycles tire the weld as `N = 2 × 10⁶ (71 / Δσ)³` has it, within 3 %, `Δσ` being 100 MPa times
    /// `1 / (1 − r²)` for a pull at `r` of the boom's first frequency (Clough and Penzien, eq. 3-21), a cantilever's
    /// `1.875² √(E a² / (12 ρ L⁴))`.
    #[test]
    fn the_rigs_cycles_tire_the_weld_as_by_hand() {
        let mut rig = FatigueRig::new().unwrap();
        for _ in 0..101 * SAMPLES {
            rig.frame();
        }
        let steel = kn_physics::Material::STEEL;
        let stiff = steel.youngs_modulus.value() * SIDE * SIDE / (12.0 * steel.density.value() * LENGTH.powi(4));
        let r = 5.0 * core::f64::consts::TAU / (1.875_1_f64.powi(2) * stiff.sqrt());
        let range = RANGE / (1.0 - r * r);
        let by_hand = 100.0 * Curve::steel(Pascals::new(71e6)).damage(Pascals::new(range));
        let got = rig.boom.fatigue.spots[0].damage_with_residue();
        assert!((got / by_hand - 1.0).abs() < 0.03, "{got} against {by_hand}");
    }
}
