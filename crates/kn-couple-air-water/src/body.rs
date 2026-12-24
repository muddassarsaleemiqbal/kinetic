//! A body in the air (§6.1): its built shape's panels and rods and its wings, loaded each step by the air moving past
//! it, the stiff part of that load taken implicitly.
//!
//! Each step, at the body's motion `x₀ = (v, ω)` (its own axes, about its centre of mass, which is its origin), the
//! wrench `F₀` is worked out with the shape's occlusion table and every wing's lifting line, and so is its velocity
//! Jacobian `C = −∂F/∂x`, by hand ([`Shape::slopes_in`] and `lines.rs`) and, where wings are stalled, by central differences of the
//! same model. The wings sit in each other's wash (`wash.rs`). Its symmetric positive semidefinite part `P` ([`crate::Split`]) goes to the physics as the
//! body's damping, which takes `−P x₁` at the end of the step implicitly; the explicit wrench applied is `F₀ + P x₀`,
//! so over the step the body feels `F₀ − P (x₁ − x₀)`: the whole force at `x₀`, its stiff part backward Euler, and the
//! rest of the Jacobian (the skew and negative parts that make galloping and stall flutter) explicit.

use kn_aero_surface::{Floor, Flow, Occlusion, Over, Shape, Slopes, Wing, WingLoads, Wrench};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDamping, BodyId, Burden, MassProperties, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds, Seconds};

use crate::Split;

mod bends;
mod lines;
mod stiff;
mod wash;

use bends::Bends;
use lines::{Lines, Points};
use stiff::{Stiff, air_past};
use wash::Wash;

/// The velocity step of the central differences, as a fraction of the air's speed (at least 1 mm/s).
const PROBE: f64 = 1e-4;

/// The air a body is in, at its centre.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Medium {
    /// The wind, world axes, m/s.
    pub wind: DVec3,
    /// Density.
    pub density: KilogramsPerCubicMeter,
    /// Dynamic viscosity.
    pub viscosity: PascalSeconds,
    /// The speed of sound.
    pub sound: MetersPerSecond,
}

/// A jet of faster water or air, such as a screw's slipstream, that a body's wings may sit in (`air-water-hydro.md`
/// §5.2): a cylinder from `start` along `axis` (unit, world axes) of `radius`, in which the medium moves `gain`
/// faster along the axis than around it. Only wings feel it; a wing's strip feels it where its control point is inside.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Jet {
    /// Where it starts, world axes.
    pub start: DVec3,
    /// Its direction, unit, world axes.
    pub axis: DVec3,
    /// Its radius.
    pub radius: f64,
    /// Its speed over the medium around it, m/s.
    pub gain: f64,
}

impl Jet {
    /// What it adds to the medium's velocity at `point`, both in the same axes.
    #[must_use]
    pub fn at(&self, point: DVec3) -> DVec3 {
        let along = (point - self.start).dot(self.axis);
        let across = (point - self.start - self.axis * along).length_squared();
        if along >= 0.0 && across <= self.radius * self.radius { self.axis * self.gain } else { DVec3::ZERO }
    }
}

/// A wing on a body: a point `p` of the wing's axes is `origin + turn · p` in the body's.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Mounted {
    /// The wing.
    pub wing: Wing,
    /// Its origin, body axes.
    pub origin: DVec3,
    /// Its axes' turn from the body's.
    pub turn: DQuat,
}

/// A body's aerodynamics.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct AeroBody {
    /// The body.
    pub body: BodyId,
    /// Its skin and rods, body axes.
    pub shape: Shape,
    /// Its wings.
    pub wings: Vec<Mounted>,
    occlusion: Occlusion,
    /// Its floor, and the road's distance below each of the floor's places, m, where it has one close.
    #[serde(default)]
    floor: Option<Floor>,
    #[serde(default)]
    gaps: Vec<f64>,
    length: f64,
    last: Wrench,
    /// Its wings that bend.
    #[serde(default)]
    bends: Vec<Bends>,
    /// Its damping, while it still serves.
    #[serde(default)]
    stiff: Stiff,
}

impl AeroBody {
    /// `body` with `shape` and `wings`; the occlusion table is built here (again with [`AeroBody::reshape`]).
    #[must_use]
    pub fn new(body: BodyId, shape: Shape, wings: Vec<Mounted>) -> Self {
        let mut out = Self {
            body,
            shape: Shape::default(),
            wings,
            occlusion: Occlusion::default(),
            floor: None,
            gaps: Vec::new(),
            length: 1.0,
            last: Wrench::default(),
            bends: Vec::new(),
            stiff: Stiff::default(),
        };
        out.reshape(shape);
        out
    }

    /// Changes the shape (a door opened, a panel torn off) and builds its occlusion table again. Its floor is found again by
    /// [`AeroBody::over_road`].
    pub fn reshape(&mut self, shape: Shape) {
        self.occlusion = Occlusion::build(&shape);
        let panels = shape.panels.iter().map(|p| p.centroid.length());
        let rods = shape.cylinders.iter().map(|c| c.centre.length() + c.length.value() / 2.0);
        let bars = shape.prisms.iter().map(|p| p.centre.length() + p.length.value() / 2.0);
        let booms = shape.lattices.iter().map(|l| l.centre.length() + l.length.value() / 2.0);
        let reach = panels.chain(rods).chain(bars).chain(booms).fold(0.0, f64::max);
        self.length = kn_math::det::max(reach * 2.0, 0.1);
        self.shape = shape;
        (self.floor, self.gaps, self.stiff) = (None, Vec::new(), Stiff::default());
    }

    /// Reads its floor's air as a channel over the road from now on ([`kn_aero_surface::underbody`]): it goes `ahead` and stands
    /// `up`, unit vectors in its own axes. Again after [`AeroBody::reshape`].
    pub fn over_road(&mut self, ahead: DVec3, up: DVec3) {
        self.floor = Floor::of(&self.shape, ahead, up);
        self.gaps.clear();
    }

    /// Finds the road under its floor as it stands in `world`: `road` gives the road's height, m, under a point. No road, or none
    /// under some part of it, is open air.
    pub fn above(&mut self, world: &World, road: impl Fn(DVec3) -> Option<Meters>) {
        self.gaps.clear();
        let Some((floor, pose)) = self.floor.as_ref().zip(world.pose(self.body)) else { return };
        for &p in floor.points() {
            let at = pose.transform_point(p);
            let Some(height) = road(at) else {
                self.gaps.clear();
                return;
            };
            self.gaps.push(at.y - height.value());
        }
    }

    /// The wrench applied at the last step, body axes about its centre, at the motion it started from.
    #[must_use]
    pub fn last(&self) -> Wrench {
        self.last
    }

    /// Works out the air's wrench and its damping and puts both on the body for the coming step, with the weight of the
    /// ice on its wings. Returns `false`,
    /// doing nothing, for a body the world does not move.
    pub fn load(&mut self, world: &mut impl Burden, medium: &Medium) -> bool {
        self.load_in(world, medium, &[])
    }

    /// [`AeroBody::load`] with its wings in `jets` as well: a rudder in a screw's slipstream.
    pub fn load_in(&mut self, world: &mut impl Burden, medium: &Medium, jets: &[Jet]) -> bool {
        self.load_with(world, medium, jets, &|_| DVec3::ZERO)
    }

    /// [`AeroBody::load_in`] with `field` added to the air at each wing's control points and each of the skin's panels, rods and
    /// bars: a velocity (world axes, m/s) at a point (world), such as another aircraft's trailing vortices or a rotor's
    /// wash ([`crate::wash`]). It is read once a step, at the body's
    /// pose, and held through the Jacobian's probes, which move the body's velocity and not its place.
    pub fn load_with(
        &mut self,
        world: &mut impl Burden,
        medium: &Medium,
        jets: &[Jet],
        field: &dyn Fn(DVec3) -> DVec3,
    ) -> bool {
        let (Some(pose), Some((v, w))) = (world.pose(self.body), world.velocity(self.body)) else { return false };
        let back = pose.rotation.inverse();
        let (wind, v, w) = (back * medium.wind, back * v, back * w);
        let jets: Vec<Jet> =
            jets.iter().map(|j| Jet { start: back * (j.start - pose.position), axis: back * j.axis, ..*j }).collect();
        let mut extra: Vec<Vec<DVec3>> = self
            .wings
            .iter()
            .map(|m| {
                let points = m.wing.control_points().map(|p| m.origin + m.turn * p);
                points.map(|at| back * field(pose.transform_point(at))).collect()
            })
            .collect();
        for b in &self.bends {
            b.blow(&self.wings, &mut extra);
        }
        // The shape's middles, each beside what the field adds there: it is read once.
        let skin: Vec<(DVec3, DVec3)> = self
            .shape
            .middles()
            .map(|at| (at, back * field(pose.transform_point(at))))
            .filter(|(_, v)| *v != DVec3::ZERO)
            .collect();
        let medium = &Moving { medium, jets: &jets, extra: &extra, skin: &skin };
        let mut wings = self.wings.clone();
        let heavy = world.mass(self.body).map(|own| (own, world.settings().step));
        let (applied, p) = self.feels(&mut wings, medium, (wind - v, w), heavy);
        // The solve at the body's own motion warms the wings' circulation for the next step.
        self.wings = wings;
        let moves = (pose, world.velocity(self.body).unwrap_or_default(), world.settings().gravity);
        if let Some(own) = world.mass(self.body) {
            for b in &mut self.bends {
                b.step(&mut self.wings, moves, &own, medium.medium.density, world.settings().step);
            }
        }
        let damping = BodyDamping { linear: p.block(0, 0), coupling: p.block(0, 3), angular: p.block(3, 3) };
        let (force, moment) = if world.set_body_damping(self.body, damping) {
            let (pf, pm) = p.apply(v, w);
            (applied.force + pf, applied.moment + pm)
        } else {
            world.set_body_damping(self.body, BodyDamping::NONE);
            (applied.force, applied.moment)
        };
        apply(world, self.body, pose.position, pose.rotation * force, pose.rotation * moment);
        self.weigh(world);
        self.last = applied;
        true
    }

    /// The wrench on it in air moving at `still` past its centre as it turns at `w`, `wings` solved there, and its damping for
    /// the step: the last worked out while that serves ([`stiff`]), but where a wing is stalled. `heavy` is its mass and the step.
    fn feels(
        &mut self,
        wings: &mut [Mounted],
        medium: &Moving<'_>,
        (still, w): (DVec3, DVec3),
        heavy: Option<(MassProperties, Seconds)>,
    ) -> (Wrench, Split) {
        let air = air_past(medium, &medium.still(wings, still, w), (still, w), self.length);
        if let Some(damping) = self.stiff.serve(&air) {
            let (feels, lines) = settle(wings, medium, still, w);
            if lines.is_some() || wings.is_empty() {
                let mut applied = self.skin(medium, still, w);
                applied += feels;
                return (applied, damping);
            }
        }
        let (applied, c) = self.answers(wings, medium, (still, w), true);
        let damping = c.positive_part(self.length);
        self.stiff = heavy.map_or_else(Stiff::default, |(own, step)| Stiff::new(&damping, air, &own, step));
        (applied, damping)
    }

    /// The wrench on it in air moving at `still` past its centre as it turns at `w`, `wings` solved there, and its velocity Jacobian `−∂F/∂(v, ω)`: the
    /// wings solved `as_one` where they can be, or each in turn.
    fn answers(
        &self,
        wings: &mut [Mounted],
        medium: &Moving<'_>,
        (still, w): (DVec3, DVec3),
        as_one: bool,
    ) -> (Wrench, Split) {
        let skin = if as_one { self.skin_slopes(medium, still, w) } else { None };
        let (feels, lines) =
            if as_one { settle(wings, medium, still, w) } else { (in_turn(wings, medium, still, w), None) };
        let mut applied = skin.map_or_else(|| self.skin(medium, still, w), |(feels, _)| feels);
        applied += feels;
        let lifts = lines.and_then(|lines| lines.slopes(wings, (still, w), medium.medium));
        let mut c = Split::default();
        // The body's own velocity takes from the air's.
        for slopes in skin.iter().map(|(_, slopes)| slopes).chain(&lifts) {
            let columns = slopes.air.iter().map(|w| (w, 1.0)).chain(slopes.spin.iter().map(|w| (w, -1.0)));
            for (k, (w, sign)) in columns.enumerate() {
                let six = w.force.to_array().into_iter().chain(w.moment.to_array());
                six.enumerate().for_each(|(r, x)| c.set(r, k, c.at(r, k) + sign * x));
            }
        }
        if skin.is_some() && (lifts.is_some() || wings.is_empty()) {
            return (applied, c);
        }
        // What is not worked out by hand, by central differences.
        let dv = PROBE * kn_math::det::max(still.length(), 10.0);
        let dw = dv / self.length;
        let probe = |air: DVec3, spin: DVec3| {
            let mut total = if skin.is_some() { Wrench::default() } else { self.skin(medium, air, spin) };
            if lifts.is_none() {
                total += in_turn(&mut wings.to_vec(), medium, air, spin);
            }
            total
        };
        for k in 0..6 {
            let (sv, sw) = if k < 3 { (unit(k) * dv, DVec3::ZERO) } else { (DVec3::ZERO, unit(k - 3) * dw) };
            let (up, down) = (probe(still - sv, w + sw), probe(still + sv, w - sw));
            let h = 2.0 * if k < 3 { dv } else { dw };
            let d = Wrench { force: up.force - down.force, moment: up.moment - down.moment };
            for (r, x) in d.force.to_array().into_iter().chain(d.moment.to_array()).enumerate() {
                c.set(r, k, c.at(r, k) - x / h);
            }
        }
        (applied, c)
    }

    /// What its shape feels, body axes about the centre, with the air at `air` relative to the centre and the body turning at `spin`.
    fn skin(&self, moving: &Moving<'_>, air: DVec3, spin: DVec3) -> Wrench {
        self.shape.loads_in(&moving.flow(air, spin), Some(&self.occlusion), &|p| moving.beside(p), self.over().as_ref())
    }

    /// [`AeroBody::skin`] and how it goes with that motion; `None` in still air.
    fn skin_slopes(&self, moving: &Moving<'_>, air: DVec3, spin: DVec3) -> Option<(Wrench, Slopes)> {
        let (flow, over) = (moving.flow(air, spin), self.over());
        self.shape.slopes_in(&flow, Some(&self.occlusion), &|p| moving.beside(p), over.as_ref(), self.length)
    }

    /// The road close under its floor, where it has one.
    fn over(&self) -> Option<Over<'_>> {
        self.floor.as_ref().filter(|_| !self.gaps.is_empty()).map(|floor| Over { floor, gaps: &self.gaps })
    }
}

/// What `wings` feel solved as one, and what tells how it changes near there; or solved in turn, and nothing.
fn settle(wings: &mut [Mounted], moving: &Moving<'_>, air: DVec3, spin: DVec3) -> (Wrench, Option<Lines>) {
    wings.iter_mut().for_each(|m| m.wing.meets(moving.medium.viscosity));
    let (still, wash) = (moving.still(wings, air, spin), Wash::new(wings, air, spin));
    match Lines::solve(wings, &still, wash, moving.medium) {
        Some((lines, feels)) => (feels, Some(lines)),
        None => (in_turn(wings, moving, air, spin), None),
    }
}

/// What `wings` feel, body axes about the centre, with the air at `air` relative to the centre and the body turning at `spin`, each solved in
/// the others' wash (`wash.rs`), as they were last solved, until all have settled.
fn in_turn(wings: &mut [Mounted], moving: &Moving<'_>, air: DVec3, spin: DVec3) -> Wrench {
    let medium = moving.medium;
    let still = moving.still(wings, air, spin);
    let wash = Wash::new(wings, air, spin);
    let mut loads = vec![WingLoads::default(); wings.len()];
    wash.settle(wings, |m, k, washed| {
        let back = m.turn.inverse();
        let air = still.get(k).map_or(&[][..], Vec::as_slice).iter().enumerate();
        let local: Vec<DVec3> = air.map(|(i, v)| back * (*v + washed.get(i).copied().unwrap_or(DVec3::ZERO))).collect();
        if let Some(l) = loads.get_mut(k) {
            m.wing.meets(medium.viscosity);
            *l = m.wing.solve(&local, medium.density, medium.sound);
        }
    });
    let mut total = Wrench::default();
    for (m, loads) in wings.iter().zip(&loads) {
        let force = m.turn * loads.force;
        total.force += force;
        total.moment += m.turn * loads.moment + m.origin.cross(force);
    }
    total
}

/// The medium, the jets in it and the field at each wing's control points and the skin's middles, the body's axes.
struct Moving<'a> {
    medium: &'a Medium,
    jets: &'a [Jet],
    extra: &'a [Vec<DVec3>],
    skin: &'a [(DVec3, DVec3)],
}

impl Moving<'_> {
    /// The air past the shape at `air` as it turns at `spin`.
    fn flow(&self, air: DVec3, spin: DVec3) -> Flow {
        Flow { air, spin, density: self.medium.density, viscosity: self.medium.viscosity }
    }

    /// What the field adds at the skin's middle `at`.
    fn beside(&self, at: DVec3) -> DVec3 {
        self.skin.iter().find(|(p, _)| *p == at).map_or(DVec3::ZERO, |&(_, v)| v)
    }

    /// The air at the control points of each of `wings` less what the wings add to it, body axes.
    fn still(&self, wings: &[Mounted], air: DVec3, spin: DVec3) -> Points {
        let each = |(k, m): (usize, &Mounted)| {
            let extra = self.extra.get(k).map_or(&[][..], Vec::as_slice);
            let points = m.wing.control_points().map(|p| m.origin + m.turn * p).enumerate();
            let air = points.map(|(i, at)| {
                let jet: DVec3 = self.jets.iter().map(|j| j.at(at)).sum();
                air + jet + extra.get(i).copied().unwrap_or(DVec3::ZERO) - spin.cross(at)
            });
            air.collect()
        };
        wings.iter().enumerate().map(each).collect()
    }
}

/// The unit vector along axis `k`.
fn unit(k: usize) -> DVec3 {
    match k {
        0 => DVec3::X,
        1 => DVec3::Y,
        _ => DVec3::Z,
    }
}

/// Puts `force` at the body's centre and `moment` as a couple of two equal and opposite forces (world axes).
pub(crate) fn apply(world: &mut impl Burden, body: BodyId, centre: DVec3, force: DVec3, moment: DVec3) {
    world.apply_force(body, force, centre);
    let m2 = moment.length_squared();
    if m2 > 0.0 {
        // glam's `any_orthonormal_vector` wants a unit vector: from the moment itself it gave an arm neither of unit
        // length nor across the moment, and a couple of the wrong size and direction (§278).
        let arm = (moment / kn_math::det::sqrt(m2)).any_orthonormal_vector();
        let push = moment.cross(arm) * 0.5;
        world.apply_force(body, push, centre + arm);
        world.apply_force(body, -push, centre - arm);
    }
}

#[cfg(test)]
mod tests;
