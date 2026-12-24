//! A hull in the water (`air-water-hydro.md` §3.2 and §4.1; plan 1.23): its shell's hydrostatic pressure put on its
//! body each step, and the water it carries with it handed to the physics as added inertia.
//!
//! Each step the shell ([`kn_hydro::HydroMesh`], body axes about the centre of mass) is clipped at the water's surface
//! ([`kn_hydro::wet`]) and the pressure's force and moment about the centre are applied for the step, the moment as a
//! couple. The shell is placed at the step's midpoint, the body's pose carried half a step on at its velocity: the
//! physics moves a body by the mean of its start and end velocities (the trapezoid rule), and a restoring force read
//! at the start of the step would pump the bob's energy up by `(ω h)²/2` a step (1 % a half swing at 3 rad/s and
//! 240 Hz), where read at the midpoint it holds it.
//!
//! The hull's infinite-frequency added inertia, given at its floating draft, is set on the body
//! (`World::set_added_inertia`), which takes it implicitly inside the articulated pass, so an added mass above the
//! hull's own (a box's heave, §4.1) stays stable at any step. It is held whole while at least half the floating
//! displacement is wetted and taken down in a straight line to nothing as the hull leaves the water. That hold and
//! fade are a choice. [`HullBody::estimated`] takes the added inertia from the hull's own sections by strip theory,
//! and their wave radiation damping as Cummins memory ([`kn_hydro::radiation`]): each step its filters take the body's
//! speed up and sideways and its turn rates and give back the force and moment of the waves it has made, faded with the
//! added inertia. Slow motions sideways carry more water than quick ones. The body is given what quick ones do; the memory
//! brings the rest, but for what steers a hull under way, Kirchhoff's terms, which [`HullBody::load_in`] adds for it.
//!
//! A hull striking the water sets the water it takes up moving, out of its own momentum: `d(m_A v)/dt` as its added
//! inertia comes in (von Kármán, *The Impact on Seaplane Floats During Landing*, NACA TN 321, 1929), so a light plate
//! dropped flat all but stops at once. Leaving, it gives up that water with the momentum the water has, and keeps its
//! own speed.
//!
//! The physics gives the added inertia Kirchhoff's whole equations, the Munk moment with them, as for a body the water
//! closes behind. Under way, the water a transom's section has set moving goes off into the wake instead, and takes
//! `U a` of momentum a second for each metre a second that section heaves or sways: a drag on the hull's trailing end
//! that steadies its pitch and yaw (Salvesen, Tuck and Faltinsen 1970, the transom terms of their speed-dependent
//! coefficients; [`kn_hydro::ends`]).
//!
//! The water it carries goes with the water round it, not with the ground: under waves and in a stream the added inertia
//! answers to the hull's motion past them, and the water's own acceleration carries both along and turns them (`hull/swept.rs`).
//!
//! The water it moves through drags on it ([`HullBody::dragged`], [`HullBody::keeled`]): the form drag and friction of
//! its own wetted faces, and for a hull its resistance along the keel (`hull/drag.rs`).
//! One made to plane ([`HullBody::planing`]) rises on its bottom's lift as its transom runs dry (`hull/planing.rs`).

use kn_hydro::{AddedMass, End, HydroMesh, Impact, Memory, Placed, Radiation, Wetted, wet_at};
use kn_math::{DQuat, DVec3};
use kn_physics::{AddedInertia, BodyId, Burden};
use kn_units::{
    CubicMeters, Joules, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared,
};

use crate::body::apply;

mod drag;
mod planing;
mod swept;

pub use drag::Dragged;
use planing::Motion;
pub use swept::Swell;

/// The stations strip theory cuts a hull at (§4.1).
const STATIONS: u32 = 10;

/// The fraction of the floating displacement from which the added inertia is held whole.
const HELD_FROM: f64 = 0.5;

/// A body's hull.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HullBody {
    /// The body.
    pub body: BodyId,
    /// Its shell, body axes about its centre of mass.
    pub shell: HydroMesh,
    /// The water it carries with it at its floating draft, that a quick motion does.
    pub added: AddedInertia,
    /// What a slow one carries besides, which the radiation memory brings.
    pub late: AddedInertia,
    /// The volume it displaces floating.
    pub floating: CubicMeters,
    /// Its wave radiation memory, none for a hull given only its added inertia.
    pub radiation: Radiation,
    /// Its aft and fore end sections' added mass, nothing for a hull given only its added inertia.
    pub ends: [End; 2],
    /// How the water drags on it, not at all unless asked for.
    pub dragged: Option<Dragged>,
    last: Wetted,
    set: AddedInertia,
    /// The share of its added inertia it carries, unknown until it is first loaded: one put down afloat has not struck.
    share: Option<f64>,
    /// The velocity of the water round it at the last step, unknown until it is first loaded.
    #[serde(default)]
    flow: Option<DVec3>,
    /// How that water turned.
    #[serde(default)]
    spin: DVec3,
    /// The mean square distance along it of what it displaces from the middle of that ([`kn_hydro::spread`]).
    spread: f64,
    heave: Memory,
    pitch: Memory,
    /// Its sway's, yaw's and roll's.
    sideways: [Memory; 3],
    /// How much it planed at the last step, and on how long a bottom.
    planed: (f64, f64),
    /// Its shell where the last step's water was read on it.
    #[serde(skip)]
    placed: Placed,
}

impl HullBody {
    /// `body` with `shell`, carrying `added` when it displaces `floating`.
    #[must_use]
    pub fn new(body: BodyId, shell: HydroMesh, added: AddedInertia, floating: CubicMeters) -> Self {
        let spread = kn_hydro::spread(&shell, kn_hydro::waterline(&shell, floating), STATIONS);
        Self {
            body,
            shell,
            added,
            late: AddedInertia::NONE,
            floating,
            radiation: Radiation::NONE,
            ends: [End::default(); 2],
            dragged: None,
            last: Wetted::default(),
            set: AddedInertia::NONE,
            share: None,
            flow: None,
            spin: DVec3::ZERO,
            spread,
            heave: Memory::default(),
            pitch: Memory::default(),
            sideways: [Memory::default(); 3],
            planed: (0.0, 0.0),
            placed: Placed::default(),
        }
    }

    /// `body` with `shell` displacing `floating` in water of `density` under `gravity`, carrying the
    /// added mass and the radiation memory that strip theory gives from the shell's own sections
    /// at that draft ([`kn_hydro::added_mass`], [`kn_hydro::radiation`], ten stations).
    #[must_use]
    pub fn estimated(
        body: BodyId,
        shell: HydroMesh,
        floating: CubicMeters,
        water: (KilogramsPerCubicMeter, MetersPerSecondSquared),
    ) -> Self {
        let level = kn_hydro::waterline(&shell, floating);
        let strips = kn_hydro::added_mass(&shell, level, STATIONS, water.0);
        let inertia = |of: AddedMass| AddedInertia { mass: of.mass, coupling: of.coupling, inertia: of.inertia };
        let radiation = kn_hydro::radiation(&shell, level, STATIONS, water);
        let ends = kn_hydro::ends(&shell, level, water.0);
        let Some((quick, late)) = strips.quick(&radiation) else {
            let radiation = Radiation { heave: radiation.heave, pitch: radiation.pitch, ..Radiation::NONE };
            return Self { radiation, ends, ..Self::new(body, shell, inertia(strips), floating) };
        };
        Self { radiation, ends, late: inertia(late), ..Self::new(body, shell, inertia(quick), floating) }
    }

    /// Forgets the waves the hull has made and the water it carried, for a body put somewhere new (§9.2).
    pub fn forget(&mut self) {
        self.heave.clear();
        self.pitch.clear();
        self.sideways.iter_mut().for_each(Memory::clear);
        (self.share, self.flow) = (None, None);
    }

    /// The least and the greatest corners of its shell, body axes about its centre of mass.
    fn bounds(&self) -> (DVec3, DVec3) {
        let mut shell = self.shell.vertices().iter().copied();
        let first = shell.next().unwrap_or(DVec3::ZERO);
        shell.fold((first, first), |(low, high), p| (low.min(p), high.max(p)))
    }

    /// What the water did at the last step, world axes, the moment about the centre of mass, but for the drag on its
    /// motion, which the physics takes with the step.
    #[must_use]
    pub fn last(&self) -> Wetted {
        self.last
    }

    /// Its shell as the last step's water was read on it, the step's middle: what else asks for the sea at the same corners
    /// (the slamming) need not read it again.
    #[must_use]
    pub const fn placed(&self) -> &Placed {
        &self.placed
    }

    /// How much of its lift was a planing bottom's at the last step, none to one, and that bottom's mean wetted length over
    /// its beam: nothing for a hull with none ([`HullBody::planing`]).
    #[must_use]
    pub const fn on_plane(&self) -> (f64, f64) {
        self.planed
    }

    /// What it does to its `screws` of `diameter`, making `way` along its keel in water of `density` under `gravity`: the wake they work
    /// in and the thrust they lose to it, less as it rises onto the plane and leaves them clean water. Nothing for a body that is no hull.
    #[must_use]
    pub fn behind(
        &self,
        water: (KilogramsPerCubicMeter, MetersPerSecondSquared),
        way: MetersPerSecond,
        screws: (usize, Meters),
    ) -> kn_hydro::Behind {
        let afloat = 1.0 - self.planed.0;
        let full = self.dragged.map_or_else(kn_hydro::Behind::default, |d| d.behind(water, way, screws));
        kn_hydro::Behind { wake: full.wake * afloat, deduction: full.deduction * afloat }
    }

    /// The work a slam ([`kn_hydro::Slamming`]) has behind it on one of this hull's panels, `mass` the hull's: what is lost
    /// as the hull and the water it takes up come to one speed, `½ M A v²/(M + A)`, by the panel's share of the waterplane.
    /// Water that nothing gives way to throws it up as spray; a plate that bows takes it.
    #[must_use]
    pub fn blow(&self, mass: Kilograms, slam: &Impact) -> Joules {
        let (hull, water) = (mass.value(), self.added.mass.y_axis.y);
        let below: f64 = self.shell.triangles().map(|[a, b, c]| (0.5 * (b - a).cross(c - a).y).min(0.0).abs()).sum();
        if hull + water <= 0.0 || below <= 0.0 {
            return Joules::new(0.0);
        }
        let (v, share) = (slam.speed.value(), slam.area.value() * slam.normal.y.abs() / below);
        Joules::new(0.5 * hull * water / (hull + water) * v * v * share)
    }

    /// Puts the water's pressure and added inertia on the body for the coming step, in water of `density` whose
    /// surface height at a point's `(x, z)` is `surface`. Returns `false`, doing nothing, for a body the world does not
    /// move.
    pub fn load(
        &mut self,
        world: &mut impl Burden,
        density: KilogramsPerCubicMeter,
        surface: &impl Fn(kn_math::DVec3) -> Meters,
    ) -> bool {
        self.load_in(world, density, surface, Swell::CALM)
    }

    /// [`HullBody::load`] on waves: the pressure under the local surface and its fall with depth ([`Swell`], §3.2), and
    /// the water the hull carries going with them.
    pub fn load_in(
        &mut self,
        world: &mut impl Burden,
        density: KilogramsPerCubicMeter,
        surface: &impl Fn(kn_math::DVec3) -> Meters,
        swell: Swell,
    ) -> bool {
        let (Some(pose), Some((v, w))) = (world.pose(self.body), world.velocity(self.body)) else { return false };
        let half = 0.5 * world.settings().step.value();
        let (position, rotation) = (pose.position + v * half, DQuat::from_scaled_axis(w * half) * pose.rotation);
        let gravity = MetersPerSecondSquared::new(world.settings().gravity.length());
        let mut shell = core::mem::take(&mut self.placed);
        shell.place(&self.shell, (position, rotation), surface);
        let mut wetted = wet_at(&shell, &self.shell, position, (density, gravity), surface, position);
        let (push, couple) = swell.push(&wetted, (position, self.spread), density, surface);
        wetted.force += push;
        wetted.moment += couple;
        let share =
            kn_math::det::clamp(wetted.volume.value() / (HELD_FROM * self.floating.value().max(1e-12)), 0.0, 1.0);
        let speed = pose.rotation.inverse() * v;
        let added = AddedInertia {
            mass: self.added.mass * share,
            coupling: self.added.coupling * share,
            inertia: self.added.inertia * share,
        };
        let (flow, spin) = swell.flow_at(&wetted, surface);
        let past = v - flow;
        // How the hull moves past the water and turns in it, body axes.
        let (by, turn) = (pose.rotation.inverse() * past, pose.rotation.inverse() * (w - spin));
        let motion = Motion { past, speed: v, turn: w, round: w - spin, added };
        let plane = self.dragged.as_ref().map(|d| {
            let placed = (position, rotation);
            d.plane(placed, &motion, (density, gravity), surface, (&wetted, self.ends[0].sway, self.floating.value()))
        });
        // On the plane its lift takes the place of the pressure at rest and of the strips' heave and pitch.
        let plane = plane.unwrap_or_default();
        self.planed = (plane.share, plane.wetted);
        let afloat = 1.0 - plane.share;
        wetted.force = wetted.force * afloat + plane.force * plane.share;
        wetted.moment = wetted.moment * afloat + plane.moment * plane.share;
        let step = world.settings().step.value();
        // It makes waves only as far as it lies in the water, and only so far do they act on it: remembered whole, a fall
        // through the air would come back as a push from waves it never made (§1362).
        let waving = share * afloat;
        let sinks = (by.y + turn.z * self.radiation.heaves) * waving;
        let heave = self.heave.push(self.radiation.heave, sinks, step) * waving;
        let pitch = self.pitch.push(self.radiation.pitch, turn.z * waving, step) * waving;
        wetted.force -= pose.rotation * (DVec3::Y * heave);
        wetted.moment -= pose.rotation * (DVec3::Z * (pitch + heave * self.radiation.heaves));
        let (push, twist) = self.sideways(by, turn, (waving, step));
        wetted.force += pose.rotation * push * waving;
        wetted.moment += pose.rotation * twist * waving;
        // What the trailing end's section leaves in the wake.
        let [aft, fore] = self.ends;
        let end = if by.x >= 0.0 { aft } else { fore };
        let left = by.x.abs() * share;
        let drag = DVec3::new(0.0, -end.heave * (by.y + turn.z * end.at), -end.sway * (by.z - turn.y * end.at))
            * left
            * afloat;
        // How fast the water round it gathers speed, followed along the hull's own way.
        let gathers = self.flow.map_or([DVec3::ZERO; 2], |was| [(flow - was) / step, (spin - self.spin) / step]);
        (self.flow, self.spin) = (Some(flow), spin);
        let (carried, turned) = swept::swept(&added, pose.rotation, [v, w], [flow, spin], gathers);
        wetted.force += pose.rotation * drag + carried * afloat;
        wetted.moment += pose.rotation * (DVec3::X * end.at).cross(drag) + turned * afloat;
        if added != self.set && !world.set_added_inertia(self.body, added) {
            return false;
        }
        let struck = self.share.map_or(0.0, |before| share - before);
        if struck > 0.0 {
            // The water it newly carries is set moving with it, out of its own momentum.
            let (push, twist) = self.added.momentum(by, turn);
            wetted.force -= pose.rotation * push * (struck / step);
            wetted.moment -= pose.rotation * twist * (struck / step);
        }
        (self.set, self.share) = (added, Some(share));
        if let Some(dragged) = &self.dragged {
            let placed = ((&self.shell, &shell), (position, rotation), &wetted);
            let (push, twist) = dragged.set(
                world,
                self.body,
                placed,
                (density, gravity),
                (speed, by, turn, (&plane, Meters::new(swell.depth))),
            );
            wetted.force += pose.rotation * push;
            wetted.moment += pose.rotation * twist;
        }
        apply(world, self.body, pose.position, wetted.force, wetted.moment);
        (self.last, self.placed) = (wetted, shell);
        true
    }

    /// The force and the moment on it, body axes, of the waves it has made going sideways past the water at `by` and turning at
    /// `turn`, a `step` on, `waving` of it making them; and of its way on the water those waves bring with them.
    fn sideways(&mut self, by: DVec3, turn: DVec3, (waving, step): (f64, f64)) -> (DVec3, DVec3) {
        let Radiation { sway, yaw, roll, sways: [ahead, up], .. } = self.radiation;
        let speeds = [by.z + turn.x * up - turn.y * ahead, turn.y, turn.x].map(|speed| speed * waving);
        let mut back = [0.0; 3];
        for ((back, memory), (kernel, speed)) in
            back.iter_mut().zip(&mut self.sideways).zip([sway, yaw, roll].into_iter().zip(speeds))
        {
            // One first seen under way has not just been set going.
            if self.share.is_none() {
                memory.settle(kernel, speed);
            }
            *back = memory.push(kernel, speed, step);
        }
        let [push, yaws, rolls] = back;
        let (steers, turns) = swept::kirchhoff(&self.late, by, turn);
        (DVec3::Z * -push - steers, DVec3::new(-rolls - push * up, push * ahead - yaws, 0.0) - turns)
    }
}

#[cfg(test)]
mod tests;
