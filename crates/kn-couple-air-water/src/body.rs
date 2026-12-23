//! A body in the air (§6.1): its built shape's panels and rods and its wings, loaded each step by the air moving past
//! it, the stiff part of that load taken implicitly.
//!
//! Each step, at the body's motion `x₀ = (v, ω)` (its own axes, about its centre of mass, which is its origin), the
//! wrench `F₀` is worked out with the shape's occlusion table and every wing's lifting line, and so is its velocity
//! Jacobian `C = −∂F/∂x`, here by central differences of the same model (12 more evaluations; the analytic form of
//! §6.1 is speed work). The wings sit in each other's wash (`wash.rs`). Its symmetric positive semidefinite part `P` ([`crate::Split`]) goes to the physics as the
//! body's damping, which takes `−P x₁` at the end of the step implicitly; the explicit wrench applied is `F₀ + P x₀`,
//! so over the step the body feels `F₀ − P (x₁ − x₀)`: the whole force at `x₀`, its stiff part backward Euler, and the
//! rest of the Jacobian (the skew and negative parts that make galloping and stall flutter) explicit.

use kn_aero_surface::{Floor, Flow, Occlusion, Over, Shape, Wing, WingLoads, Wrench};
use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDamping, BodyId, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, PascalSeconds};

use crate::Split;

mod bends;
mod wash;

use bends::Bends;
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
        (self.floor, self.gaps) = (None, Vec::new());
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
    pub fn load(&mut self, world: &mut World, medium: &Medium) -> bool {
        self.load_in(world, medium, &[])
    }

    /// [`AeroBody::load`] with its wings in `jets` as well: a rudder in a screw's slipstream.
    pub fn load_in(&mut self, world: &mut World, medium: &Medium, jets: &[Jet]) -> bool {
        self.load_with(world, medium, jets, &|_| DVec3::ZERO)
    }

    /// [`AeroBody::load_in`] with `field` added to the air at each wing's control points and each of the skin's panels, rods and
    /// bars: a velocity (world axes, m/s) at a point (world), such as another aircraft's trailing vortices or a rotor's
    /// wash ([`crate::wash`]). It is read once a step, at the body's
    /// pose, and held through the Jacobian's probes, which move the body's velocity and not its place.
    pub fn load_with(
        &mut self,
        world: &mut World,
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
        let applied = self.wrench(&mut wings, medium, wind - v, w);
        let dv = PROBE * kn_math::det::max((wind - v).length(), 10.0);
        let dw = dv / self.length;
        let mut c = Split::default();
        for k in 0..6 {
            let (sv, sw) = if k < 3 { (unit(k) * dv, DVec3::ZERO) } else { (DVec3::ZERO, unit(k - 3) * dw) };
            let up = self.wrench(&mut wings.clone(), medium, wind - v - sv, w + sw);
            let down = self.wrench(&mut wings.clone(), medium, wind - v + sv, w - sw);
            let h = 2.0 * if k < 3 { dv } else { dw };
            for (block, d) in [up.force - down.force, up.moment - down.moment].iter().enumerate() {
                for (r, x) in [d.x, d.y, d.z].iter().enumerate() {
                    c.set(block * 3 + r, k, -x / h);
                }
            }
        }
        // The solve at the body's own motion warms the wings' circulation for the next step.
        self.wings = wings;
        let moves = (pose, world.velocity(self.body).unwrap_or_default(), world.settings().gravity);
        if let Some(own) = world.mass(self.body) {
            for b in &mut self.bends {
                b.step(&mut self.wings, moves, &own, medium.medium.density, world.settings().step);
            }
        }
        let p = c.positive_part(self.length);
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

    /// The wrench, body axes about the centre, with the air at `air` relative to the centre and the body turning at
    /// `spin`.
    fn wrench(&self, wings: &mut [Mounted], moving: &Moving<'_>, air: DVec3, spin: DVec3) -> Wrench {
        let medium = moving.medium;
        let flow = Flow { air, spin, density: medium.density, viscosity: medium.viscosity };
        let skin = |at: DVec3| moving.skin.iter().find(|(p, _)| *p == at).map_or(DVec3::ZERO, |&(_, v)| v);
        let over = self.floor.as_ref().filter(|_| !self.gaps.is_empty()).map(|floor| Over { floor, gaps: &self.gaps });
        let mut total = self.shape.loads_in(&flow, Some(&self.occlusion), &skin, over.as_ref());
        // Each wing in the others' wash (`wash.rs`), as they were last solved, until all have settled.
        let wash = Wash::new(wings, air, spin);
        let mut loads = vec![WingLoads::default(); wings.len()];
        wash.settle(wings, |m, k, washed| {
            let back = m.turn.inverse();
            let extra = moving.extra.get(k).map_or(&[][..], Vec::as_slice);
            let local: Vec<DVec3> = m
                .wing
                .control_points()
                .enumerate()
                .map(|(i, p)| {
                    let at = m.origin + m.turn * p;
                    let jet: DVec3 = moving.jets.iter().map(|j| j.at(at)).sum();
                    let more = [extra, washed].iter().filter_map(|v| v.get(i)).copied().sum::<DVec3>();
                    back * (air + jet + more - spin.cross(at))
                })
                .collect();
            if let Some(l) = loads.get_mut(k) {
                m.wing.meets(medium.viscosity);
                *l = m.wing.solve(&local, medium.density, medium.sound);
            }
        });
        for (m, loads) in wings.iter().zip(&loads) {
            let force = m.turn * loads.force;
            total.force += force;
            total.moment += m.turn * loads.moment + m.origin.cross(force);
        }
        total
    }
}

/// The medium, the jets in it and the field at each wing's control points and the skin's middles, the body's axes.
struct Moving<'a> {
    medium: &'a Medium,
    jets: &'a [Jet],
    extra: &'a [Vec<DVec3>],
    skin: &'a [(DVec3, DVec3)],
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
pub(crate) fn apply(world: &mut World, body: BodyId, centre: DVec3, force: DVec3, moment: DVec3) {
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
