//! Random hulls: of any size, weight and trim, afloat, dropped, thrown or run at the sea, still or in waves, pushed about, some
//! with rooms that flood.
//!
//! Whatever is done to them their motion always has numbers and is never flung, their rooms hold no more than they can, and
//! on still water, left alone, a hull never gains energy: what it moves with, its height, and the water it has lifted.

use kn_couple_air_water::{Hold, HullBody, Swell};
use kn_flood::{Compartment, Flooding, Opening, Room};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, MassProperties, Material, Pose, Settings, Shape, World};
use kn_units::{CubicMeters, KilogramMetersSquared, Kilograms, KilogramsPerCubicMeter, Meters, PascalSeconds};

use super::Trial;
use crate::air_water::shell::{compartments_at, shell_cut, vee, weighed};
use crate::hash::Hasher;
use crate::rng::Rng;

/// Steps of the world to one of the case's, and how many of those what is done to it lasts.
const BEATS: u32 = 10;
const HOLDS: u32 = 18;
/// Water at 15 °C (ITTC 2011): fresh and salt, kg/m³, and how thick it is, Pa·s.
const WATERS: [f64; 2] = [999.1, 1025.0];
const VISCOSITY: f64 = 1.188_3e-3;
/// The steepest waves drawn, their height over their length: past a seventh they break.
const STEEPEST: f64 = 0.1;
/// The share of its energy's scale a hull left alone on still water may gain.
const GAIN: f64 = 0.05;

/// Waves of one length going one way.
#[derive(Clone, Copy, Debug)]
struct Sea {
    /// Half their height, m, their wavenumber, rad/m, and the way they go.
    half: f64,
    wavenumber: f64,
    way: DVec3,
}

impl Sea {
    /// The surface's height at `p` after `time` s, how fast the water there gathers speed upward, and its velocity.
    fn at(&self, p: DVec3, time: f64, gravity: f64) -> (f64, f64, DVec3) {
        let omega = det::sqrt(gravity * self.wavenumber);
        let phase = self.wavenumber * self.way.dot(p) - omega * time;
        let (rise, along) = (self.half * det::cos(phase), self.half * det::sin(phase));
        (rise, -omega * omega * rise, self.way * (omega * rise) + DVec3::Y * (omega * along))
    }
}

/// A hull, the water under it and what goes on.
pub(super) struct Afloat {
    world: World,
    hull: HullBody,
    hold: Option<Hold>,
    density: KilogramsPerCubicMeter,
    sea: Sea,
    rng: Rng,
    /// The push on it, where, body axes, and how many steps of the world it lasts still.
    push: (DVec3, DVec3, u32),
    /// World steps gone.
    clock: u32,
    /// Its mass, kg, how fast it may go, m/s, and the energy it has been given and the scale of it, J.
    mass: f64,
    fastest: f64,
    energy: [f64; 2],
    made: String,
}

/// A random hull in a random sea.
pub(super) fn afloat(rng: &mut Rng) -> Result<Afloat, String> {
    let length = rng.log_range(1.0, 120.0);
    let beam = length / rng.range(1.5, 8.0);
    let size = DVec3::new(length, beam * rng.range(0.3, 1.2), beam);
    let density = rng.one(WATERS[0], &[WATERS[1]]);
    // Its weight's middle from its box's.
    let off = size * DVec3::new(rng.range(-0.1, 0.1), rng.range(-0.3, 0.15), rng.range(-0.04, 0.04));
    let deadrise = rng.chance(0.4).then(|| rng.range(0.1, 0.5));
    let shell = deadrise.map_or_else(
        || shell_cut(size, [7, 2, 2], -off),
        |rise| vee(size, rise, 10, 0.5 * DVec3::new(size.x, size.y, 0.0) + off),
    );
    let mass = rng.range(0.08, 0.85) * density * shell.volume().value();
    let square = size * size;
    let spread = rng.range(0.5, 1.4) * mass / 12.0;
    let inertia =
        [square.y + square.z, square.x + square.z, square.x + square.y].map(|s| KilogramMetersSquared::new(spread * s));

    let mut world = World::new(Settings::default());
    let any = DVec3::new(rng.range(-1.0, 1.0), rng.range(-1.0, 1.0), rng.range(-1.0, 1.0));
    let tips = rng.one(0.0, &[0.2, 1.0, 3.0]);
    let up = sometimes(rng, 0.4, [-1.0, 3.0]) * size.y;
    let pose = Pose::new(DVec3::Y * up, DQuat::from_scaled_axis(any * tips));
    let velocity = way(rng) * sometimes(rng, 0.5, [0.0, 25.0]) + DVec3::Y * sometimes(rng, 0.5, [-10.0, 5.0]);
    let spins = any * sometimes(rng, 0.5, [0.0, 2.0]);
    let own = MassProperties { mass: Kilograms::new(mass), inertia, volume: CubicMeters::new(mass / density) };
    let desc = BodyDesc::dynamic(Shape::cuboid(size), Material::WOOD, pose).with_mass(own);
    let body = world
        .add_body(&BodyDesc { velocity, angular_velocity: spins, ..desc })
        .map_err(|e| format!("built a body the core refuses: {e}"))?;
    if let Some(made) = weighed((size, -off), Kilograms::new(mass), DVec3::ZERO, inertia) {
        let _ = world.reshape(body, &made);
    }

    let gravity = world.settings().g();
    let density = KilogramsPerCubicMeter::new(density);
    let hull = HullBody::estimated(body, shell, CubicMeters::new(mass / density.value()), (density, gravity));
    let runs = rng.below(3);
    let hull = match (runs, deadrise) {
        (0, _) => hull.dragged(PascalSeconds::new(VISCOSITY)),
        (2, Some(_)) => hull.planing(PascalSeconds::new(VISCOSITY)),
        _ => hull.keeled(PascalSeconds::new(VISCOSITY)),
    };
    let still = rng.chance(0.5);
    let high = if still { 0.0 } else { rng.log_range(0.05, 8.0) };
    let long = high / STEEPEST * rng.log_range(1.0, 10.0);
    let sea =
        Sea { half: 0.5 * high, wavenumber: if still { 0.0 } else { core::f64::consts::TAU / long }, way: way(rng) };
    let hold = rng.chance(0.4).then(|| rooms(rng, size, -off));
    let made = format!(
        "{size:.2} m, weight {off:.2} off, {mass:.4e} kg in {density:?}, vee {deadrise:?}, runs {runs}, {sea:?}, {} rooms, \
         at {pose:?} going {velocity:.2} turning {spins:.2}",
        hold.as_ref().map_or(0, |h| h.flooding.compartments().len()),
    );
    let mut it = Afloat {
        world,
        hull,
        hold,
        density,
        sea,
        rng: Rng::new(rng.next_u64()),
        push: (DVec3::ZERO, DVec3::ZERO, 0),
        clock: 0,
        mass,
        fastest: 0.0,
        energy: [0.0; 2],
        made,
    };
    let g = gravity.value();
    let falls = up.abs() + size.length() + high;
    it.fastest = 2.0 * (velocity.length() + spins.length() * length + det::sqrt(2.0 * g * falls) + wave(&sea, g)) + 2.0;
    it.energy = [it.weigh(), it.world.kinetic_energy().value() + mass * g * (up.abs() + size.y)];
    Ok(it)
}

/// The fastest the water goes in `sea`, m/s.
fn wave(sea: &Sea, gravity: f64) -> f64 {
    sea.half * det::sqrt(gravity * sea.wavenumber)
}

/// A number between two, with probability `p`, and else nothing.
fn sometimes(rng: &mut Rng, p: f64, [low, high]: [f64; 2]) -> f64 {
    let drawn = rng.range(low, high);
    if rng.chance(p) { drawn } else { 0.0 }
}

/// A level way.
fn way(rng: &mut Rng) -> DVec3 {
    let a = rng.range(0.0, core::f64::consts::TAU);
    DVec3::new(det::cos(a), 0.0, det::sin(a))
}

/// Rooms along a box of `size` at `at`, some with water in them, and holes to the sea and between them.
fn rooms(rng: &mut Rng, size: DVec3, at: DVec3) -> Hold {
    let count = 1 + rng.below(6);
    let rooms: Vec<Compartment> = compartments_at(size, u32::try_from(count).unwrap_or(1), at)
        .into_iter()
        .map(|s| {
            let share = sometimes(rng, 0.4, [0.0, 1.0]);
            let whole = Compartment::new(s.clone(), CubicMeters::new(0.0)).capacity();
            Compartment::new(s, whole * share)
        })
        .collect();
    let openings = (0..rng.below(4))
        .map(|_| {
            let room = rng.below(count);
            let step = size.x / f64::from(u32::try_from(count).unwrap_or(1));
            let aft = -0.5 * size.x + step * f64::from(u32::try_from(room).unwrap_or(0));
            let up = rng.range(-0.45, 0.45) * size.y;
            let wide = Meters::new(rng.log_range(0.01, 0.4) * size.y);
            if room > 0 && rng.chance(0.4) {
                let between = [Room::Compartment(room - 1), Room::Compartment(room)];
                return Opening::round(at + DVec3::new(aft, up, 0.0), wide, between);
            }
            let side = rng.one(0.5, &[-0.5]) * size.z;
            let hole = at + DVec3::new(aft + step * rng.range(0.2, 0.8), up, side);
            Opening::round(hole, wide, [Room::Sea, Room::Compartment(room)])
        })
        .collect();
    Hold::new(Flooding::new(rooms, openings))
}

impl Afloat {
    /// Its energy, J: its motion's, its height's, and that of the water it has pushed up out of its place.
    fn weigh(&self) -> f64 {
        let Some(pose) = self.world.pose(self.hull.body) else { return 0.0 };
        let g = self.world.settings().g();
        let placed = (pose.position, pose.rotation);
        let wet = kn_hydro::wet(&self.hull.shell, placed, (self.density, g), &|_| Meters::new(0.0), DVec3::ZERO);
        let lifted = self.density.value() * wet.volume.value() * -wet.centre.y;
        self.world.kinetic_energy().value() + g.value() * (self.mass * pose.position.y + lifted)
    }

    /// Whether nothing but still water and its weight is at it.
    fn alone(&self) -> bool {
        self.sea.half <= 0.0 && self.hold.is_none()
    }

    /// Something new that happens to it.
    fn next(&mut self) {
        let r = &mut self.rng;
        if r.chance(0.6) {
            return;
        }
        let share = r.log_range(0.02, 5.0);
        let steps = 3 + r.below(100);
        let push = (way(r) + DVec3::Y * r.range(-1.0, 1.0)) * share;
        let (low, high) = self
            .hull
            .shell
            .vertices()
            .iter()
            .fold((DVec3::INFINITY, DVec3::NEG_INFINITY), |(a, b), v| (a.min(*v), b.max(*v)));
        let at = DVec3::new(r.range(low.x, high.x), r.range(low.y, high.y), r.range(low.z, high.z)) * 0.7;
        let g = self.world.settings().g().value();
        let lasts = u32::try_from(steps).unwrap_or(3);
        self.push = (push * (self.mass * g), at, lasts);
        // What it is given, at the arm it is given it.
        self.fastest += 4.0 * share * g * f64::from(lasts) * self.world.settings().step.value();
    }

    /// One step of the world.
    fn beat(&mut self) {
        let Self { world, hull, hold, sea, density, clock, .. } = self;
        let step = world.settings().step;
        let (g, time) = (world.settings().g().value(), f64::from(*clock) * step.value());
        let surface = |p: DVec3| Meters::new(sea.at(p, time, g).0);
        let swell = if sea.half > 0.0 {
            Swell::under(hull, world, sea.wavenumber, |p| {
                let (_, lift, orbit) = sea.at(p, time, g);
                (lift, orbit)
            })
        } else {
            Swell::CALM
        };
        let _ = hull.load_in(world, *density, &surface, swell);
        let pose = world.pose(hull.body).unwrap_or(Pose::IDENTITY);
        if let Some(hold) = hold {
            let _ = hold.load(world, hull.body, (*density, surface(pose.position)), step);
        }
        if self.push.2 > 0 {
            self.push.2 -= 1;
            let (force, at) = (self.push.0, pose.transform_point(self.push.1));
            let arm = at - pose.position;
            let moves = |world: &World| world.velocity(hull.body).map_or(DVec3::ZERO, |(v, w)| v + w.cross(arm));
            world.apply_force(hull.body, force, at);
            let before = moves(world);
            world.step();
            let work = force.dot(0.5 * (before + moves(world))) * step.value();
            self.energy = [self.energy[0] + work, self.energy[1] + work.abs()];
        } else {
            world.step();
        }
        self.clock += 1;
    }

    /// Its motion has numbers and is not flung, its rooms are no fuller than they can be, and alone it has gained nothing.
    fn sound(&mut self) -> Result<(), String> {
        let body = self.hull.body;
        let (Some(p), Some((v, w))) = (self.world.pose(body), self.world.velocity(body)) else {
            return Err("it is gone".into());
        };
        if !(p.position.is_finite() && p.rotation.is_finite() && v.is_finite() && w.is_finite()) {
            return Err(format!("not finite: {p:?} {v} {w}"));
        }
        if self.world.faults() > 0 {
            return Err(format!("{} tree faults", self.world.faults()));
        }
        // Going down it falls as far as it will: against drag it goes no faster for it, but one with none does.
        let sunk = det::sqrt(2.0 * self.world.settings().g().value() * (-p.position.y).max(0.0));
        if v.length() > self.fastest + 2.0 * sunk {
            return Err(format!("at {:.1} m/s, past {:.1}: {p:?} {v:.2} {w:.2}", v.length(), self.fastest));
        }
        for (k, room) in self.hold.iter().flat_map(|h| h.flooding.compartments()).enumerate() {
            let (has, most) = (room.water().value(), room.capacity().value());
            if !(has >= 0.0 && has <= most * (1.0 + 1e-9)) {
                return Err(format!("room {k} holds {has} of {most} m³"));
            }
        }
        if self.alone() {
            let now = self.weigh();
            // Put down afloat it has the water it carries going with it from its first step on.
            if self.clock <= 1 {
                self.energy = [now, self.energy[1] + now.abs()];
            }
            let [given, scale] = self.energy;
            if now > given + GAIN * scale {
                return Err(format!("gained {:.3e} J of a scale {scale:.3e} J: {p:?} {v:.3} {w:.3}", now - given));
            }
        }
        Ok(())
    }
}

impl Trial for Afloat {
    fn step(&mut self, step: u32) -> Result<(), String> {
        if step.is_multiple_of(HOLDS) && step > 0 {
            self.next();
        }
        for _ in 0..BEATS {
            self.beat();
            self.sound().map_err(|e| format!("{e}; {}", self.made))?;
        }
        if std::env::var_os("KN_FZ_SAY").is_some() {
            let b = self.hull.body;
            let gained = (self.weigh() - self.energy[0]) / self.energy[1];
            println!("{step} {:.3?} {:.3?} gained {gained:.4}", self.world.pose(b), self.world.velocity(b));
        }
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.world(&self.world);
    }
}
