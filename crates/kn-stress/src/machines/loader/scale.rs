//! The loader's payload weigher (decision §1128): what is in its bucket, by the oil under its arms as they come up through the middle of their way
//! ([`Weigher`]).
//!
//! It weighs on the way to the truck, and there the machine rocks on its tyres and leans, by which its load is heavier or lighter to lift by a
//! third at times. So it has what such scales have, an accelerometer on the arms' end.
//!
//! It is set up by work alone, as the one who fits it would by lifting it empty and then with a known load: over the band the rams' force along their
//! rods puts in what the arms, the Z-bar, the bucket and its load gain in height.

use kn_couple_machines::{Weigher, WeigherSpec};
use kn_math::DVec3;
use kn_physics::World;
use kn_terrain_world::GRAVITY;
use kn_units::{Kilograms, Meters, MetersPerSecond, Newtons, Pascals, Seconds};

use super::build::{ARMS, BELL, BUCKET_MASS, BUCKET_PIN, Bodies, LIFT, ROD, SHUT, TILT};
use super::geometry::{ARM, LIFT_RAM, bars, lift_ram};
use crate::machines::digger::geometry::{plus, turned};
use crate::scenes::machine::{pinned_mass, seal_friction};

/// The arms' angles it weighs between, rad, and the rods' speeds, m/s.
const BAND: [f64; 2] = [-0.25, 0.15];
const SPEEDS: [f64; 2] = [0.01, 0.40];
/// The tilt ram's length with a full bucket carried rolled back, m (as the driver leaves it, `driver.rs`).
const CARRIED: f64 = 1.80;
/// What the greased pins of its arms, its Z-bar and its bucket take of the rods' force, as its fitter finds it by lifting a load he knows.
const RUB: f64 = 0.006;

/// Its scale.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub(super) struct Scale {
    weigher: Weigher,
    /// How fast the arms' end went when it last looked, m/s.
    was: Option<DVec3>,
}

/// The weigher, set up. `None` for arms that do not go through its band.
fn weigher() -> Option<Weigher> {
    let lifts = 2.0 * pinned_mass(LIFT.0, LIFT.1, lift_ram(0.0));
    let tilts = pinned_mass(TILT.0, TILT.1, SHUT[1]);
    let raised = |arm: f64| {
        let b = bars(arm, CARRIED)?;
        let bucket = plus(b.pin, turned([-BUCKET_PIN.x, -BUCKET_PIN.y], b.tilt))[1];
        let [_, upper, lower] = b.crank.map(|p| p[1]);
        // Half of a ram rides on its rod's eye.
        let own = ARMS.0 * 0.5 * ARM * libm::sin(arm)
            + BELL.0 * 0.5 * (upper + lower)
            + ROD.0 * 0.5 * (lower + b.ear[1])
            + 0.5 * lifts * turned(LIFT_RAM[1], arm)[1]
            + 0.5 * tilts * upper
            + BUCKET_MASS * bucket;
        // The load lies about the bucket's middle.
        Some((own, bucket))
    };
    let ((low, under), (high, over)) = (raised(BAND[0])?, raised(BAND[1])?);
    let [from, to] = BAND.map(lift_ram);
    let per = GRAVITY / (to - from);
    Some(Weigher::new(WeigherSpec {
        bore: Meters::new(LIFT.0),
        rod: Meters::new(LIFT.1),
        rams: 2.0,
        empty: Newtons::new(per * (high - low)),
        friction: Newtons::new(2.0 * seal_friction(LIFT.0).force.value()),
        rub: RUB,
        band: (MetersPerSecond::new(SPEEDS[0]), MetersPerSecond::new(SPEEDS[1])),
        over: (Meters::new(from), Meters::new(to)),
        lever: per * (over - under),
    }))
}

impl Scale {
    /// A scale that has weighed nothing yet.
    pub(super) fn new() -> Option<Self> {
        Some(Self { weigher: weigher()?, was: None })
    }

    /// What it made of the load when the arms last came up, kg.
    pub(super) fn raised(&self) -> Option<f64> {
        self.weigher.raised().map(Kilograms::value)
    }

    /// Shows it the rams' `pressures`, cap end first, with the arms at `arm` going at `rate`, rad and rad/s, for `h` seconds.
    pub(super) fn watch(
        &mut self,
        world: &World,
        b: &Bodies,
        pressures: [Pascals; 2],
        (arm, rate): (f64, f64),
        h: f64,
    ) {
        let speed = (lift_ram(arm + 1e-4) - lift_ram(arm - 1e-4)) / 2e-4 * rate;
        let heft = self.heft(world, b, arm, h).unwrap_or(1.0);
        self.weigher.watch_felt(
            pressures,
            Meters::new(lift_ram(arm)),
            MetersPerSecond::new(speed),
            heft,
            Seconds::new(h),
        );
    }

    /// How heavy things are at the arms' end across the arms, the way they go, for one at rest on the level. `None` for the first look.
    fn heft(&mut self, world: &World, b: &Bodies, arm: f64, h: f64) -> Option<f64> {
        let (front, (v, w)) = (world.pose(b.front)?, world.velocity(b.arms)?);
        let [along, across] = [[1.0, 0.0], [0.0, 1.0]].map(|p| {
            let [x, y] = turned(p, arm);
            front.rotation * DVec3::new(x, y, 0.0)
        });
        let now = v + w.cross(along) * (0.5 * ARM);
        let was = self.was.replace(now)?;
        Some(((now - was) / h + DVec3::Y * GRAVITY).dot(across) / (GRAVITY * libm::cos(arm)))
    }
}
