//! One puts out a burning pan with a powder extinguisher: the bottle in the left hand, the hose's end in the right, aimed at the foot of the flames.

use kn_couple_fire::{Agent, Fire};
use kn_couple_person::Person;
use kn_couple_person::stoop::AtWork;
use kn_fire::{Extinguisher, Fuel, Pool, Source};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDesc, Material, Pose, Shape, World};
use kn_units::{Kelvin, Kilograms, SquareMeters, Watts};

use super::drawn::{self, ToolPart, flames, jet, slung};
use super::glide::Carried;
use super::{fixed, person, rest};
use crate::person::walker::SiteError;
use crate::rig::cylinder;

/// The bottle, a 6 kg one: how tall and how thick, m, and its weight empty, kg.
const TALL: f64 = 0.45;
const ROUND: f64 = 0.075;
const EMPTY: f64 = 3.6;
const POWDER: f64 = 6.0;
/// The hose's end: how long and how thick, m, and where the palm is along it.
const LONG: f64 = 0.25;
const THICK: f64 = 0.015;
const PALM: f64 = -0.08;
/// Where the bottle's middle stands from the ankles' middle on its stand, where it is carried, and where the hose's end is kept and held, m.
const STANDS: DVec3 = DVec3::new(0.30, 0.72, -0.30);
const HANGS: DVec3 = DVec3::new(0.05, 0.70, -0.42);
const KEPT: DVec3 = DVec3::new(0.42, 1.02, 0.30);
const HELD: DVec3 = DVec3::new(0.45, 1.05, 0.12);
/// How far off the pan's middle is, m, and how large it is, m².
const FIRE: f64 = 3.0;
const PAN: f64 = 1.0;
/// How fast the powder leaves the hose, m/s (an estimate: it carries some 5 m from a hand 1 m up, against the air).
const LEAVES: f64 = 20.0;
/// How far round the aim it sweeps the pan, m, and how often, Hz.
const SWEEPS: (f64, f64) = (0.25, 0.8);
/// How long the powder has to go over the pan before all of its flames are down, s, one sweep there and back: until then what still burns lights the rest again.
const DOWN: f64 = 1.25;
/// What of a pool fire's heat goes out as rays (an estimate: 0.3 to 0.4 of a metre's pan of diesel).
const RADIATES: f64 = 0.35;

/// What the one at the fire has done.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Doused {
    /// Whether the pan burns, and what it gives, MW.
    pub burning: bool,
    /// See `burning`.
    pub heat: f64,
    /// What of that falls on the one who fights it, kW/m².
    pub flux: f64,
    /// The powder left, kg, and the gauge, bar.
    pub powder: f64,
    /// See `powder`.
    pub gauge: f64,
    /// What the hose pushes back with, N.
    pub recoil: f64,
}

/// The one at the fire.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Douser {
    /// The body.
    pub person: Person,
    fire: Fire,
    pan: DVec3,
    bottle: Extinguisher,
    /// The bottle in the left hand, the hose's end in the right.
    hands: [Carried; 2],
    /// Where each goes.
    to: [Pose; 2],
    recoil: f64,
    heat: f64,
    /// How long its powder has gone over the burning pan, s.
    swept: f64,
    time: f64,
}

impl Douser {
    /// The one at `at`, facing +x, the pan burning before them.
    pub(super) fn new(world: &mut World, at: DVec3, group: u32) -> Result<Self, SiteError> {
        let person = person(world, at, group)?;
        let from = DVec3::new(person.ankles(world).ok_or(SiteError)?.x, at.y, at.z);
        let upright = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        let stands = Pose::new(from + STANDS, upright);
        let mass = (EMPTY + POWDER) / (core::f64::consts::PI * ROUND * ROUND * TALL);
        let made = Material { density: kn_units::KilogramsPerCubicMeter::new(mass), ..Material::STEEL };
        let bottle = world.add_body(&BodyDesc::dynamic(cylinder(ROUND, TALL), made, stands)).map_err(|_| SiteError)?;
        world.set_group(bottle, group);
        let under = STANDS.y - 0.5 * TALL;
        fixed(world, DVec3::new(0.2, under, 0.2), from + STANDS.with_y(0.5 * under), 0)?;
        let kept = Pose::at(from + KEPT);
        let hose = world.add_body(&BodyDesc::dynamic(cylinder(THICK, LONG), Material::RUBBER, kept));
        let hose = hose.map_err(|_| SiteError)?;
        world.set_group(hose, group);
        rest(world, kept.position + DVec3::X * 0.035, THICK)?;
        let pan = from + DVec3::X * FIRE;
        fixed(world, DVec3::new(1.0, 0.06, 1.0), pan + DVec3::Y * 0.03, 0)?;
        let mut fire = Fire::unlit(Pool { fuel: Fuel::DIESEL, area: SquareMeters::new(PAN) });
        fire.offer(Source::Surface(Kelvin::from_celsius(900.0).unwrap_or(Kelvin::STANDARD_AMBIENT)), AIR);
        let forward = DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2);
        // The bottle by its handle on top, the arm hanging; the hose's end as a torch is held.
        let hands = [
            Carried::new(bottle, (DVec3::X * (0.5 * TALL + 0.03), DQuat::IDENTITY), false),
            Carried::new(hose, (DVec3::X * PALM, forward), true),
        ];
        let to = [Pose::new(from + HANGS, upright), Pose::at(from + HELD)];
        let bottle = Extinguisher::of(Kilograms::new(POWDER));
        Ok(Self { person, fire, pan, bottle, hands, to, recoil: 0.0, heat: 0.0, swept: 0.0, time: 0.0 })
    }

    /// Lights the pan again, with a full bottle.
    pub fn light(&mut self) {
        self.fire.offer(Source::Surface(Kelvin::from_celsius(900.0).unwrap_or(Kelvin::STANDARD_AMBIENT)), AIR);
        self.bottle = Extinguisher::of(Kilograms::new(POWDER));
    }

    /// The hose, the flames and the powder.
    pub(super) fn parts(&self, world: &World) -> Vec<(ToolPart, Shape, Pose)> {
        let [bottle, hose] = self.hands.map(|h| h.tool);
        let mut out = flames(
            self.pan + DVec3::Y * 0.06,
            kn_math::det::sqrt(4.0 * PAN / core::f64::consts::PI),
            Watts::new(self.heat),
            self.time,
        );
        if let (Some(top), Some(end)) = (drawn::on(world, bottle, 0.5 * TALL), drawn::on(world, hose, -0.5 * LONG)) {
            out.extend(slung(ToolPart::Hose, [top, end], DVec3::new(-0.05, -0.12, 0.0), 0.009));
        }
        if let Some(pose) = world.pose(hose).filter(|_| self.recoil > 0.0) {
            let tip = pose.transform_point(DVec3::X * (0.5 * LONG));
            out.extend(jet((tip, pose.rotation * DVec3::X), self.pan.y + 0.06));
        }
        out
    }

    /// What there is to read.
    #[must_use]
    pub fn read(&self, world: &World) -> Doused {
        let far = self.person.pelvis(world).map_or(f64::INFINITY, |p| (p - self.pan).length());
        Doused {
            burning: self.fire.burning,
            heat: 1e-6 * self.heat,
            flux: 1e-3 * RADIATES * self.heat / (4.0 * core::f64::consts::PI * far * far),
            powder: self.bottle.left().value(),
            gauge: 1e-5 * self.bottle.gauge().value(),
            recoil: self.recoil,
        }
    }

    pub(super) fn control(&mut self, world: &mut World) {
        let h = world.settings().step;
        self.time += h.value();
        let mut posture = self.person.balance_posture(world, DVec3::X);
        let mut hands = AtWork::default();
        let (mut aimed, mut both) = (false, true);
        if self.time >= super::STARTS {
            for (k, (hand, to)) in self.hands.iter_mut().zip(self.to).enumerate() {
                if !hand.take(world, &self.person, &mut hands) {
                    // The bottle first, then its hose.
                    both = false;
                    break;
                }
                let mut to = to;
                let mut load = DVec3::ZERO;
                if k == 1 {
                    let (wide, often) = SWEEPS;
                    let side = wide * det::sin(core::f64::consts::TAU * often * self.time);
                    let foot = self.pan + DVec3::new(-0.15, 0.06, side);
                    let along = (foot - to.position).normalize_or(DVec3::X);
                    to.rotation = DQuat::from_rotation_arc(DVec3::X, along);
                    load = -along * self.recoil;
                }
                aimed = hand.carry(world, (to, load), &mut hands) || (k == 1 && self.recoil > 0.0);
            }
        }
        self.person.work(world, &hands, &mut posture);
        let powder = self.spray(world, both && aimed).filter(|&a| a >= self.fire.pool.area.value());
        self.swept = if powder.is_some() { self.swept + h.value() } else { 0.0 };
        let agent = (self.swept >= DOWN).then_some(Agent::Powder);
        self.heat = self.fire.step(agent, Kelvin::STANDARD_AMBIENT, AIR, 1.0).value();
        self.person.hold(world, &posture);
    }

    /// Sprays while the pan burns and the hose's end is `aimed`; how large a fire that puts out, m², where the powder falls on the pan.
    fn spray(&mut self, world: &mut World, aimed: bool) -> Option<f64> {
        self.recoil = 0.0;
        let hose = self.hands[1].tool;
        let pose = world.pose(hose).filter(|_| aimed && self.fire.burning)?;
        let h = world.settings().step;
        let before = self.bottle.left().value();
        let area = self.bottle.spray(h).value();
        self.recoil = LEAVES * (before - self.bottle.left().value()) / h.value();
        let (tip, along) = (pose.transform_point(DVec3::X * (0.5 * LONG)), pose.rotation * DVec3::X);
        world.apply_force(hose, -along * self.recoil, tip);
        // Where its middle comes down on the pan's level.
        let falls = (along.y < 0.0).then(|| tip + along * ((self.pan.y + 0.06 - tip.y) / along.y))?;
        ((falls - self.pan).with_y(0.0).length() < 0.6).then_some(area)
    }
}

/// The oxygen in air.
const AIR: f64 = 0.2095;

#[cfg(test)]
mod tests {
    use super::super::tests::{alone, stands};
    use super::*;

    /// They take the bottle and its hose, and have the pan out within a few seconds with less than a kilogram; the hose pushes back with some ten newtons, and the fire's rays on them are over what bare
    /// skin bears for long, 2.5 kW/m² (ISO 13571's tenability). With half a bottle left, a second fire is out as well.
    #[test]
    fn a_pan_of_diesel_is_put_out() {
        let (mut world, mut douser) = alone(Douser::new);
        for left in [5.0, 4.0] {
            let (mut out, mut recoil, mut flux) = (None, 0.0_f64, 0.0_f64);
            for k in 0..240 * 10_u32 {
                douser.control(&mut world);
                world.step();
                let r = douser.read(&world);
                (recoil, flux) = (recoil.max(r.recoil), flux.max(r.flux));
                out = out.or((!r.burning).then_some(f64::from(k) / 240.0));
                assert!(stands(&douser.person, &world));
            }
            let r = douser.read(&world);
            println!("out at {out:?}: {r:?}, {recoil} N, {flux} kW/m2");
            assert!(out.is_some_and(|t| t < 6.0) && r.powder > left && !r.burning, "{r:?}");
            assert!((5.0..15.0).contains(&recoil) && (2.5..6.0).contains(&flux));
            douser.fire.offer(Source::Surface(Kelvin::from_celsius(900.0).unwrap()), AIR);
            assert!(douser.fire.burning);
        }
    }
}
