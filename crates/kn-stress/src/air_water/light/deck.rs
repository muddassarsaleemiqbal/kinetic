//! A barge lying in a swell for the helicopter to come down on (`air-water.md` §5.1, AW6: craft that cross from one domain into
//! another): 40 m by 10 m and 820 t, afloat on its own shell, its deck 2 m over the water and the spot in the middle of it. The swell
//! is one long wave train off its bow, 1.5 m high and 90 m long, so its deck heaves, pitches and rolls as a hull does in it.

use kn_couple_air_water::{HullBody, Swell};
use kn_hydro::HydroMesh;
use kn_math::{DVec3, det};
use kn_physics::{BodyDesc, BodyId, Material, Pose, Shape, World};
use kn_units::{CubicMeters, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared};

use crate::air_water::boat::{GRAVITY, SEA, water};

/// The barge, m, and how deep it floats, m.
const BARGE: DVec3 = DVec3::new(40.0, 4.0, 10.0);
const DRAUGHT: f64 = 2.0;
/// The swell's height and length, m, and the way it runs, rad off the barge's bow.
const WAVES: (f64, f64) = (1.5, 90.0);
const OFF: f64 = 0.5;

/// The barge in its swell.
#[derive(Clone, Debug)]
pub struct Deck {
    hull: HullBody,
    /// Seconds since it was put there.
    clock: f64,
}

/// The swell's phase at `(x, z)` at `now`, its wavenumber and its frequency.
fn phase(at: DVec3, now: f64) -> (f64, f64, f64) {
    let k = core::f64::consts::TAU / WAVES.1;
    let omega = det::sqrt(GRAVITY * k);
    (k * (at.x * det::cos(OFF) + at.z * det::sin(OFF)) + omega * now, k, omega)
}

/// The sea's height at `at`, m.
fn level(at: DVec3, now: f64) -> f64 {
    0.5 * WAVES.0 * det::sin(phase(at, now).0)
}

/// How the water moves at the surface there: its upward acceleration, m/s², and its velocity.
fn moves(at: DVec3, now: f64) -> (f64, DVec3) {
    let (phase, _, omega) = phase(at, now);
    let (rise, fall) = (0.5 * WAVES.0 * det::sin(phase), 0.5 * WAVES.0 * det::cos(phase));
    let level = -omega * rise;
    (-omega * omega * rise, DVec3::new(level * det::cos(OFF), omega * fall, level * det::sin(OFF)))
}

impl Deck {
    /// The barge afloat in `world`, its spot over the origin; `None` only if the world refuses it.
    pub(super) fn launch(world: &mut World) -> Option<Self> {
        let floating = CubicMeters::new(BARGE.x * BARGE.z * DRAUGHT);
        let density = KilogramsPerCubicMeter::new(SEA * DRAUGHT / BARGE.y);
        let at = Pose::at(DVec3::Y * (0.5 * BARGE.y - DRAUGHT));
        let desc = BodyDesc::dynamic(Shape::cuboid(BARGE), Material { density, ..Material::STEEL }, at);
        let body = world.add_body(&desc).ok()?;
        let fluid = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY));
        let hull = HullBody::estimated(body, HydroMesh::cuboid(BARGE), floating, fluid).dragged(water().viscosity);
        Some(Self { hull, clock: 0.0 })
    }

    /// Its body.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.hull.body
    }

    /// The sea's height at `at`, m.
    #[must_use]
    pub fn sea(&self, at: DVec3) -> f64 {
        level(at, self.clock)
    }

    /// The water's forces on it for the coming step.
    pub(super) fn float(&mut self, world: &mut World) {
        let now = self.clock;
        let wavenumber = phase(DVec3::ZERO, now).1;
        let swell = Swell::under(&self.hull, world, wavenumber, |p| moves(p, now));
        let _ = self.hull.load_in(world, KilogramsPerCubicMeter::new(SEA), &|p| Meters::new(level(p, now)), swell);
        self.clock += world.settings().step.value();
    }

    /// The middle of its deck and how that moves, world axes.
    pub(super) fn spot(&self, world: &World) -> Option<(DVec3, DVec3)> {
        let (pose, (v, w)) = (world.pose(self.body())?, world.velocity(self.body())?);
        let up = pose.rotation * (DVec3::Y * (0.5 * BARGE.y));
        Some((pose.position + up, v + w.cross(up)))
    }

    /// The height of what is under `at` and how fast that rises: its deck, or the sea past its edge.
    pub(super) fn beneath(&self, world: &World, at: DVec3) -> Option<(f64, f64)> {
        let (pose, (v, w)) = (world.pose(self.body())?, world.velocity(self.body())?);
        let up = pose.rotation * DVec3::Y;
        let top = pose.position + up * (0.5 * BARGE.y);
        // Straight down from `at` to the deck's plane.
        let on = at - DVec3::Y * ((at - top).dot(up) / up.y);
        let inside = pose.rotation.inverse() * (on - pose.position);
        if inside.x.abs() > 0.5 * BARGE.x || inside.z.abs() > 0.5 * BARGE.z {
            return Some((self.sea(at), moves(at, self.clock).1.y));
        }
        Some((on.y, (v + w.cross(on - pose.position)).y))
    }
}
