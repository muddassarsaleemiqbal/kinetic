//! Raising the dust and carrying it off.

use kn_atmo::wake::DownwashEmitter;
use kn_dust::{Cloud, Puff, Skin, over_ground, under_a_jet, wheels};
use kn_math::{DVec3, det};
use kn_terrain_world::{CELL, CellPos, PATCH_CELLS, World};
use kn_units::{Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, Seconds};

use crate::bed;

/// How often a rotor's wash and the wind are let lift, s.
const JETS: f64 = 0.25;
const WINDS: f64 = 1.0;
/// The rings of ground looked at under a rotor, in its radii, and the points on each.
const RINGS: [f64; 7] = [0.7, 1.0, 1.4, 2.0, 2.8, 4.0, 5.6];
const POINTS: u32 = 12;
/// A wall jet is fastest at 0.15 of its half thickness, 0.08 of its way out (Verhoff's profile, `kn_atmo::wake`).
const FASTEST: f64 = 0.15 * 0.08;
/// How much harder than its mean the jet blows over the ground as the blades' tip vortices sweep out along it, taken as
/// steady: with it three helicopters' dust comes within a factor of two of what was measured (tests; Cowherd, *Sandblaster 2*,
/// 2007).
const SWEPT: f64 = 1.5;
/// How high a wheel throws its dust, m: a wake as high as the wheel itself (AP-42 sets no height; an estimate).
const THROWN: f64 = 0.7;
/// The wind's profile over open ground, `(z / 10)^(1/7)`.
const PROFILE: f64 = 1.0 / 7.0;

/// What blows over the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Blows<'a> {
    /// The wind 10 m up, in the terrain's axes.
    pub wind: DVec3,
    /// The air's density.
    pub density: KilogramsPerCubicMeter,
    /// The rain through it: nothing rises off ground it falls on, and it washes the air.
    pub rain: MetersPerSecond,
    /// The rotors over it.
    pub rotors: &'a [DownwashEmitter],
}

/// A wheel, or a track, rolling on the ground.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Wheel {
    /// Where it touches down.
    pub at: DVec3,
    /// How fast it goes over the ground.
    pub speed: MetersPerSecond,
    /// The mass of the whole vehicle, and this wheel's share of its load.
    pub vehicle: (Kilograms, f64),
    /// How wide it is.
    pub width: Meters,
}

/// The dust over a piece of terrain.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dust {
    cloud: Cloud,
    /// How long since a rotor's wash, and the wind, were last let lift, s.
    since: [f64; 2],
}

impl Dust {
    /// The cloud itself, to draw.
    #[must_use]
    pub const fn cloud(&self) -> &Cloud {
        &self.cloud
    }

    /// The dust in the air at `point` over `world`: what an engine's intake or a person's lungs draw in.
    #[must_use]
    pub fn at(&self, world: &World, point: DVec3) -> KilogramsPerCubicMeter {
        self.cloud.at(point, ground(world, point))
    }

    /// How much of the light from `from` comes through to `to`.
    #[must_use]
    pub fn lets_through(&self, from: DVec3, to: DVec3) -> f64 {
        self.cloud.lets_through(from, to)
    }

    /// `dt` passes over `world` while `blows` blows and `rolling` roll on it.
    pub fn step(&mut self, world: &World, blows: &Blows, rolling: &[Wheel], dt: Seconds) {
        if blows.rain.value() > 0.0 {
            self.cloud.washed(blows.rain, dt);
            self.since = [0.0; 2];
        } else {
            self.lift(world, blows, rolling, dt);
        }
        self.cloud.step(dt, |at| over(blows, at, ground(world, at)), |at| ground(world, at));
    }

    /// What `rolling` and `blows` lift in `dt`.
    fn lift(&mut self, world: &World, blows: &Blows, rolling: &[Wheel], dt: Seconds) {
        for w in rolling {
            self.roll(world, w, dt);
        }
        let due = [JETS, WINDS];
        for (k, every) in due.into_iter().enumerate() {
            let Some(since) = self.since.get_mut(k) else { continue };
            *since += dt.value();
            if *since < every {
                continue;
            }
            let over = Seconds::new(core::mem::take(since));
            if k == 0 {
                blows.rotors.iter().for_each(|r| self.wash(world, (r, blows.density), over));
            } else {
                self.sweep(world, blows, over);
            }
        }
    }

    /// What `w` throws up in `dt`.
    fn roll(&mut self, world: &World, w: &Wheel, dt: Seconds) {
        let Some(bed) = bed(world, under(w.at)) else { return };
        let (mass, share) = w.vehicle;
        let metres = w.speed.value().abs() * dt.value();
        let raised = wheels(&bed, mass, w.speed).value() * share * metres;
        self.cloud.raise(Puff {
            at: w.at + DVec3::Y * (0.5 * THROWN),
            wide: [Meters::new(0.5 * w.width.value() + 0.5 * THROWN), Meters::new(0.5 * THROWN)],
            mass: Kilograms::new(raised),
            goes: DVec3::ZERO,
        });
    }

    /// What the wash of `rotor` lifts off the ground round its foot in `dt`.
    fn wash(&mut self, world: &World, (rotor, density): (&DownwashEmitter, KilogramsPerCubicMeter), dt: Seconds) {
        let lifts = |at: DVec3, star: MetersPerSecond| bed(world, under(at)).map(|b| b.lifts(star, density).value());
        ring(&mut self.cloud, rotor, |at| ground(world, at), lifts, dt);
    }

    /// What the wind lifts off the made ground in `dt`, patch by patch.
    fn sweep(&mut self, world: &World, blows: &Blows, dt: Seconds) {
        let star = over_ground(MetersPerSecond::new(det::hypot(blows.wind.x, blows.wind.z)));
        let side = CELL.value() * cells(PATCH_CELLS);
        for key in world.patch_keys() {
            let o = key.origin();
            let middle = CellPos::new(o.x + PATCH_CELLS / 2, o.z + PATCH_CELLS / 2);
            let Some(bed) = bed(world, middle) else { continue };
            let lifted = bed.lifts(star, blows.density).value() * side * side * dt.value();
            if lifted <= 0.0 {
                continue;
            }
            let [x, z] = [middle.x, middle.z].map(|c| cells(c) * CELL.value());
            self.cloud.raise(Puff {
                at: DVec3::new(x, world.surface(middle) + 0.5, z),
                wide: [Meters::new(0.5 * side), Meters::new(0.5)],
                mass: Kilograms::new(lifted),
                goes: DVec3::ZERO,
            });
        }
    }
}

/// What the wash of `rotor` lifts in `dt` into `cloud` off the ground round its foot, as high as `ground` has it, where a square metre gives what `lifts` says at a friction velocity, kg/(m² s).
fn ring(
    cloud: &mut Cloud,
    rotor: &DownwashEmitter,
    ground: impl Fn(DVec3) -> Meters,
    lifts: impl Fn(DVec3, MetersPerSecond) -> Option<f64>,
    dt: Seconds,
) {
    let r = rotor.radius.value();
    let drop = rotor.hub.y - ground(rotor.hub).value();
    if r <= 0.0 || rotor.wake.y >= 0.0 {
        return;
    }
    let foot = rotor.hub + rotor.wake * (drop / -rotor.wake.y);
    for ring in RINGS {
        let out = ring * r;
        // A ring reaches half way to its neighbours, which stand 1.4 times as far out.
        let deep = out * (1.18 - 0.84);
        let area = core::f64::consts::TAU * out * deep / f64::from(POINTS);
        for k in 0..POINTS {
            let turn = core::f64::consts::TAU * (f64::from(k) + 0.5) / f64::from(POINTS);
            let at = foot + DVec3::new(det::cos(turn), 0.0, det::sin(turn)) * out;
            let floor = ground(at);
            let up = Meters::new(FASTEST * out);
            let blows = rotor.velocity_at(at.with_y(floor.value() + up.value()), floor);
            let peak = MetersPerSecond::new(SWEPT * det::hypot(blows.x, blows.z));
            let Some(lifted) = lifts(at, under_a_jet(peak, up)) else { continue };
            let lifted = lifted * area * dt.value();
            let thick = Meters::new((0.08 * out).max(0.3));
            cloud.raise(Puff {
                at: at.with_y(floor.value() + thick.value()),
                wide: [Meters::new(0.5 * deep), thick],
                mass: Kilograms::new(lifted),
                goes: DVec3::ZERO,
            });
        }
    }
}

/// What rotors raise off level snow or water, and the wind carries off: a [`Dust`] with no terrain under it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Skim {
    cloud: Cloud,
    skin: Skin,
    level: Meters,
    since: f64,
}

impl Skim {
    /// Clear air over `skin` at `level`.
    #[must_use]
    pub const fn new(skin: Skin, level: Meters) -> Self {
        Self { cloud: Cloud::of(skin.grain()), skin, level, since: 0.0 }
    }

    /// The cloud, to draw.
    #[must_use]
    pub const fn cloud(&self) -> &Cloud {
        &self.cloud
    }

    /// What hangs in the air at `point`.
    #[must_use]
    pub fn at(&self, point: DVec3) -> KilogramsPerCubicMeter {
        self.cloud.at(point, self.level)
    }

    /// How much of the light from `from` comes through to `to`.
    #[must_use]
    pub fn lets_through(&self, from: DVec3, to: DVec3) -> f64 {
        self.cloud.lets_through(from, to)
    }

    /// `dt` passes while `blows` blows.
    pub fn step(&mut self, blows: &Blows, dt: Seconds) {
        let level = self.level;
        self.since += dt.value();
        if self.since >= JETS {
            let over = Seconds::new(core::mem::take(&mut self.since));
            for rotor in blows.rotors {
                let lifts = |_: DVec3, star| Some(self.skin.lifts(star, blows.density).value());
                ring(&mut self.cloud, rotor, |_| level, lifts, over);
            }
        }
        if blows.rain.value() > 0.0 {
            self.cloud.washed(blows.rain, dt);
        }
        self.cloud.step(dt, |at| over(blows, at, level), |_| level);
    }
}

/// The air at `at` over ground `floor` high.
fn over(blows: &Blows, at: DVec3, floor: Meters) -> DVec3 {
    let up = (at.y - floor.value()).max(0.1);
    let washed: DVec3 = blows.rotors.iter().map(|r| r.velocity_at(at, floor)).sum();
    blows.wind * det::pow(up / 10.0, PROFILE) + washed
}

/// The cell under `at`.
fn under(at: DVec3) -> CellPos {
    CellPos::under(Meters::new(at.x), Meters::new(at.z))
}

/// The ground's height under `at`.
fn ground(world: &World, at: DVec3) -> Meters {
    Meters::new(world.surface(under(at)))
}

/// A count of cells as a number.
fn cells(n: i64) -> f64 {
    f64::from(i32::try_from(n).unwrap_or(0))
}

#[cfg(test)]
mod tests;
