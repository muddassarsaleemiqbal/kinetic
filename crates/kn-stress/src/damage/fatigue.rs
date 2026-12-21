//! The fatigue and corrosion rig (`damage-wear.md` §8.2, bench 3): an excavator boom's weld toe cycled at a hundred
//! times its duty's pace, and three steel plates ageing side by side on the coast.
//!
//! - **The weld toe:** an EN 1993-1-9 category-71 detail (a transverse fillet's toe) on a boom digging in twenty-second
//!   cycles, its hot-spot stress swinging through 100 MPa each cycle. The rig runs a cycle in a fifth of a second, a
//!   hundred times the duty's pace, and counts its stress by rainflow into Miner's sum ([`HotSpot`]); each cycle closes
//!   as a twenty-second duty cycle, so its damage rate is the real duty's. By hand, `N = 2 × 10⁶ (71 / 100)³` ≈ 716,000
//!   cycles to break through, about 40 hours at the rig's pace: a time skip takes it on in closed form, a year at a
//!   time at the duty's working share (8 h a day, 5 days a week), and the crack shows past `D = 0.75`.
//! - **The plates:** carbon steel painted, painted and chipped through, and hot-dip galvanised with 85 µm of zinc (EN
//!   ISO 1461's mean for steel over 6 mm), aged by the same skips in ISO 9223's C5 air ([`Surface`]).

use kn_corrosion::{Class, Finish, Metal, Segment as Air, Surface};
use kn_fatigue::{Curve, Detail, HotSpot, Mean, Segment, Stage};
use kn_math::DVec3;
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};
use kn_units::{Meters, Pascals, Seconds};

use super::cranes::YEAR;

/// The hot-spot's stress range, Pa, and its mean, Pa.
const RANGE: f64 = 100e6;
const MEAN: f64 = 60e6;
/// The duty's cycle, s; the rig runs it in [`SAMPLES`] frames, a hundred times faster.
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
    spot: HotSpot,
    plates: [Surface; 3],
    /// The sample within the cycle.
    sample: u32,
    cycles: u64,
    years: u32,
}

impl Default for FatigueRig {
    fn default() -> Self {
        Self::new()
    }
}

impl FatigueRig {
    /// The rig with its weld toe sound and its plates new.
    #[must_use]
    pub fn new() -> Self {
        let mut world = World::new(Settings::default());
        let fixed = |size: DVec3, at: DVec3| BodyDesc::fixed(Shape::cuboid(size), Material::STEEL, Pose::at(at));
        // The boom on its stand, and the three plates on their rack.
        let _ = world.add_body(&fixed(DVec3::new(0.6, 1.2, 0.6), DVec3::Y * 0.6));
        let _ = world.add_body(&fixed(DVec3::new(6.0, 0.3, 0.3), DVec3::new(2.7, 1.35, 0.0)));
        for z in [-0.8, 0.0, 0.8] {
            let _ = world.add_body(&fixed(DVec3::new(0.02, 0.6, 0.6), DVec3::new(-2.5, 0.5, 2.0 + z)));
        }
        let detail = Detail { curve: Curve::steel(Pascals::new(71e6)), mean: Mean::Welded };
        let galvanised = Finish::Galvanised(Meters::new(85e-6));
        let mut chipped = Surface::new(Metal::CarbonSteel, Finish::Painted);
        chipped.chip();
        let plates =
            [Surface::new(Metal::CarbonSteel, Finish::Painted), chipped, Surface::new(Metal::CarbonSteel, galvanised)];
        Self { world, spot: HotSpot::new(detail), plates, sample: 0, cycles: 0, years: 0 }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// One 60 fps frame: the next sample of the weld toe's stress, and a duty cycle closed at each cycle's end.
    pub fn frame(&mut self) {
        if matches!(self.spot.stage(), Stage::Fractured) {
            return;
        }
        let phase = core::f64::consts::TAU * f64::from(self.sample) / f64::from(SAMPLES);
        self.spot.sample(Pascals::new(MEAN + RANGE / 2.0 * kn_math::det::sin(phase)));
        self.sample += 1;
        if self.sample >= SAMPLES {
            self.sample = 0;
            self.cycles += 1;
            self.spot.end_duty_cycle(Seconds::new(CYCLE));
        }
    }

    /// Skips a calendar year: the weld toe at its duty's rate and working share, the plates in C5 air.
    pub fn skip_year(&mut self) {
        let months: Vec<Segment> =
            (0..12).map(|_| Segment { duration: Seconds::new(YEAR / 12.0), share: WORKING }).collect();
        let _ = self.spot.advance_calendar(Seconds::new(YEAR), &months);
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
            damage: self.spot.damage(),
            stage: self.spot.stage(),
            cycles: self.cycles,
            years: self.years,
            loss: [a, b, c].map(|p| p.loss().value() * 1e6),
            zinc: c.zinc_left().value() * 1e6,
        }
    }
}
