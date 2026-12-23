//! Snow on what drives and stands in it (`weather-precip.md` §2.3): a cab's roof, a bonnet, a truck's box, a shed's roof.
//!
//! [`Laden`] is one flat sheet of a body, with a [`Blanket`] of snow on it. The snow is a payload the body carries, so a roof's weight is on its springs and its walls. It rides along while its
//! underside holds it against what pulls it along the sheet: the slope, the brakes, a bend. Past that it slides, dragging on the sheet by its friction alone, until its middle is over an edge. Then it
//! comes off whole ([`Shed`]), at its own speed, for the caller to let fall as a body: onto a windscreen, a road or whoever stands under the eaves.
//!
//! Left out: snow that breaks up as it slides, and what is left of it on the sheet behind it.

use kn_math::{DMat3, DQuat, DVec3};
use kn_physics::{BodyId, Payload, Pose, World};
use kn_units::{Kelvin, Kilograms, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds};
use kn_weather_surface::drift::{LOOSE, carried};
use kn_weather_surface::lying::Blanket;

/// The least change of its mass, as a share, for which the body is told of it: a payload that changes costs the solver its tree.
const TOLD: f64 = 0.01;
/// The snow that counts as some, kg/m².
const LEAST: f64 = 0.05;
/// Ice melts at this, K.
const FREEZING: f64 = 273.15;

/// A flat sheet on a body, its upper side along the body's own `y`.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Pad {
    /// Its middle, from the body's centre of mass.
    pub centre: DVec3,
    /// How it is turned on the body: its own `y` is out of it.
    pub turn: DQuat,
    /// Its length along its own `x` and its width along its `z`.
    pub size: [Meters; 2],
}

/// Snow that has come off a sheet.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shed {
    /// Its mass and density.
    pub mass: Kilograms,
    /// Its density.
    pub density: KilogramsPerCubicMeter,
    /// Its size along the sheet, up from it and across it, m.
    pub size: DVec3,
    /// Where its middle is and how it is turned.
    pub pose: Pose,
    /// How fast that moves, m/s.
    pub velocity: DVec3,
}

/// A sheet and the snow on it.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Laden {
    body: BodyId,
    pad: Pad,
    /// The snow, to fall on it, warm it and read.
    pub snow: Blanket,
    /// Along the sheet, in its own frame: how far, m, and how fast, m/s.
    slid: DVec3,
    runs: DVec3,
    was: Option<DVec3>,
    told: f64,
}

impl Laden {
    /// A bare `pad` on `body`.
    #[must_use]
    pub fn new(body: BodyId, pad: Pad) -> Self {
        let (slid, runs) = (DVec3::ZERO, DVec3::ZERO);
        Self { body, pad, snow: Blanket::default(), slid, runs, was: None, told: 0.0 }
    }

    /// The body it is a sheet of.
    #[must_use]
    pub const fn body(&self) -> BodyId {
        self.body
    }

    /// What lies on it.
    #[must_use]
    pub fn mass(&self) -> Kilograms {
        let [long, wide] = self.pad.size.map(Meters::value);
        Kilograms::new(self.snow.pack.water.value() * long * wide)
    }

    /// How far it has slid in the sheet's own frame, m.
    #[must_use]
    pub const fn slid(&self) -> DVec3 {
        self.slid
    }

    /// Where its snow is and how big, to draw; none where it is bare.
    #[must_use]
    pub fn lies(&self, world: &World) -> Option<(DVec3, Pose)> {
        let deep = self.snow.pack.depth().value();
        if self.snow.pack.water.value() < LEAST {
            return None;
        }
        let [long, wide] = self.pad.size.map(Meters::value);
        let pose = world.pose(self.body)?;
        let place = Pose::new(pose.transform_point(self.middle(deep)), pose.rotation * self.pad.turn);
        Some((DVec3::new(long, deep, wide), place))
    }

    /// Its middle in the body's frame, m.
    fn middle(&self, deep: f64) -> DVec3 {
        self.pad.centre + self.pad.turn * (self.slid + DVec3::Y * (0.5 * deep))
    }

    /// Air at `air` streams past it at `past` for `dt`: dry snow that has not settled hard blows off its far edge, as wind takes snow along the ground (estimate).
    pub fn blows(&mut self, past: MetersPerSecond, air: Kelvin, density: KilogramsPerCubicMeter, dt: Seconds) {
        let pack = &mut self.snow.pack;
        if pack.density.value() > LOOSE.value() || pack.temperature.value() >= FREEZING {
            return;
        }
        let gone = carried(past, air, density, dt).value() / self.pad.size[0].value();
        pack.water = KilogramsPerSquareMeter::new((pack.water.value() - gone).max(0.0));
    }

    /// Before a step of `world`: its snow weighs on the body, and slides on it where its underside does not hold it. What comes off is handed over.
    pub fn ride(&mut self, world: &mut World) -> Option<Shed> {
        let (pose, (v, w)) = (world.pose(self.body)?, world.velocity(self.body)?);
        // What is fixed carries it without a payload.
        let moving = world.mass(self.body).is_some();
        let h = world.settings().step.value();
        let water = self.snow.pack.water.value();
        let deep = self.snow.pack.depth().value();
        let middle = self.middle(deep);
        let arm = pose.rotation * middle;
        let velocity = v + w.cross(arm);
        let gains = self.was.map_or(DVec3::ZERO, |was| (velocity - was) / h);
        self.was = Some(velocity);
        if water < LEAST {
            if self.told > 0.0 && moving {
                let _ = world.set_body_payload(self.body, Payload::NONE, velocity);
                self.told = 0.0;
            }
            (self.slid, self.runs) = (DVec3::ZERO, DVec3::ZERO);
            return None;
        }
        let turn = pose.rotation * self.pad.turn;
        // What each kilogram feels in the sheet's own frame, m/s².
        let feels = turn.inverse() * (world.settings().gravity - gains);
        let along = DVec3::new(feels.x, 0.0, feels.z);
        let (sticks, rubs) = self.snow.grips();
        let slides = self.runs != DVec3::ZERO;
        let holds = rubs * (-feels.y).max(0.0) + if slides { 0.0 } else { sticks.value() / water };
        let mass = self.mass().value();
        let moved = if slides || along.length() > holds {
            // Torn off, it is held by friction alone.
            self.snow.frozen = false;
            let holds = rubs * (-feels.y).max(0.0);
            let way = if slides { self.runs } else { along }.normalize_or_zero();
            let next = self.runs + (along - way * holds) * h;
            // Friction stops it and turns nothing round.
            self.runs = if slides && next.dot(way) <= 0.0 { DVec3::ZERO } else { next };
            self.slid += self.runs * h;
            // A payload is carried whole; the sheet feels no more of this one than its friction.
            let less = way * holds - along;
            if moving {
                world.apply_force(self.body, turn * less * mass, pose.position + arm);
            }
            true
        } else {
            false
        };
        let half = self.pad.size.map(|s| 0.5 * s.value());
        if self.slid.x.abs() > half[0] || self.slid.z.abs() > half[1] {
            let shed = Shed {
                mass: Kilograms::new(mass),
                density: self.snow.pack.density,
                size: DVec3::new(2.0 * half[0], deep, 2.0 * half[1]),
                pose: Pose::new(pose.transform_point(self.middle(deep)), turn),
                velocity: velocity + turn * self.runs,
            };
            if moving {
                let _ = world.set_body_payload(self.body, Payload::NONE, velocity);
            }
            *self = Self::new(self.body, self.pad);
            return Some(shed);
        }
        if moving && (moved || (mass - self.told).abs() > TOLD * mass) {
            self.told = mass;
            let _ = world.set_body_payload(self.body, self.carried(mass, deep), velocity);
        }
        None
    }

    /// Its snow as a payload: a box's inertia, turned as the sheet is.
    fn carried(&self, mass: f64, deep: f64) -> Payload {
        let [long, wide] = self.pad.size.map(Meters::value);
        let square = |a: f64, b: f64| mass * (a * a + b * b) / 12.0;
        let own = DMat3::from_diagonal(DVec3::new(square(deep, wide), square(long, wide), square(long, deep)));
        let turn = DMat3::from_quat(self.pad.turn);
        let inertia = turn * own * turn.transpose();
        // Rounding leaves no skew in it.
        let inertia = (inertia + inertia.transpose()) * 0.5;
        Payload { mass: Kilograms::new(mass), centre: self.middle(deep), inertia }
    }
}

#[cfg(test)]
mod tests;
