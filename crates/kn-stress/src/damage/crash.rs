//! The crash rig (`damage-wear.md` §8.2, bench 2): one of DW2's cars, 1500 kg with its crush zones, glass, radiator,
//! starter cable and bonnet cage, driven unbraked into a rigid wall at a chosen speed, 15 to 90 km/h. Its front zone
//! folds against the wall as in DW2 (a crash box, then a rail, then the stop); past 0.15 m the radiator is holed, past
//! 0.35 m the cable is pinched to earth and its fuse blows, past 0.5 m a twentieth of each further joule strikes the
//! laminated windscreen; a twentieth of the crush work dents the bonnet. The design's offset bollard is left for a
//! barrier of finite width.

use kn_impact::Pane;
use kn_math::DVec3;
use kn_physics::{Pose, Settings, World};
use kn_units::Seconds;

use super::crew::{Crew, GRAVITY, PER_FRAME, STEPS, Step};
use super::pileup::PileUp;

/// The gap between the car's nose and the wall when the rig starts, m.
const GAP: f64 = 2.0;
/// How far its nose is ahead of its middle, m.
const NOSE: f64 = 2.7;

/// What the rig's readouts show.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Impact {
    /// The car's speed now, km/h.
    pub speed: f64,
    /// How far its front has folded, m.
    pub crushed: f64,
    /// The work its front's tubes took folding, kJ.
    pub work: f64,
    /// Whether the front folded to its stop.
    pub bottomed: bool,
    /// Whether the radiator is holed.
    pub radiator: bool,
    /// Whether the starter cable's fuse has blown.
    pub fuse: bool,
    /// The laminated windscreen.
    pub windscreen: Pane,
    /// Side windows diced.
    pub sides: usize,
    /// The bonnet's deepest dent, mm.
    pub dent: f64,
}

/// The crash rig.
pub struct CrashRig {
    world: World,
    car: PileUp,
    steps: u64,
    /// The speed it was driven in at, km/h.
    pub speed: f64,
}

impl CrashRig {
    /// The car `GAP` short of the wall at `speed`, km/h.
    #[must_use]
    pub fn new(speed: f64) -> Self {
        let mut world = World::new(Settings { gravity: DVec3::Y * -GRAVITY, ..Settings::default() });
        let car = PileUp::single(&mut world, speed / 3.6, GAP);
        Self { world, car, steps: 0, speed }
    }

    /// The world, to draw.
    #[must_use]
    pub const fn world(&self) -> &World {
        &self.world
    }

    /// Where the car is; `None` if it could not be built.
    #[must_use]
    pub fn car(&self) -> Option<Pose> {
        self.world.pose(self.car.first()?.body)
    }

    /// How far along the car's way the wall's face stands, m.
    #[must_use]
    pub const fn wall(&self) -> f64 {
        NOSE + GAP
    }

    /// One 60 fps frame: its four steps.
    pub fn frame(&mut self) {
        for _ in 0..PER_FRAME {
            let now = Seconds::new(crate::time_of(self.steps, 1.0 / f64::from(STEPS)));
            let step = Step { number: self.steps, now };
            let _ = self.car.load(&mut self.world, &step);
            self.world.step();
            self.car.settle(&self.world, &step);
            self.steps += 1;
        }
    }

    /// What the readouts show; `None` if the car could not be built.
    #[must_use]
    pub fn impact(&self) -> Option<Impact> {
        let s = self.car.first()?;
        let speed = self.world.velocity(s.body).map_or(0.0, |(v, _)| v.x * 3.6);
        Some(Impact {
            speed,
            crushed: s.crushed,
            work: s.work / 1e3,
            bottomed: s.bottomed,
            radiator: s.radiator,
            fuse: s.fuse,
            windscreen: s.windscreen,
            sides: s.sides,
            dent: s.dent * 1e3,
        })
    }
}
