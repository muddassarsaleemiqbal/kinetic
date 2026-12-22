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
//! and their wave radiation damping as Cummins memory ([`kn_hydro::radiation`]): each step the heave and pitch
//! filters take the body's own vertical speed and pitch rate and give back the force and moment of the waves it has
//! made, faded with the added inertia.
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
//! The water it moves through drags on it ([`HullBody::dragged`], [`HullBody::keeled`]): the form drag and friction of
//! its own wetted faces, and for a hull its resistance along the keel (`hull/drag.rs`).
//! One made to plane ([`HullBody::planing`]) rises on its bottom's lift as its transom runs dry (`hull/planing.rs`).

use kn_hydro::{End, HydroMesh, Impact, Memory, Radiation, Wetted, wet};
use kn_math::{DQuat, DVec3};
use kn_physics::{AddedInertia, BodyId, World};
use kn_units::{
    CubicMeters, Joules, Kilograms, KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared,
};

use crate::body::apply;

mod drag;
mod planing;

pub use drag::Dragged;
use planing::Motion;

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
    /// The water it carries with it at its floating draft.
    pub added: AddedInertia,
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
    heave: Memory,
    pitch: Memory,
    /// How much it planed at the last step, and on how long a bottom.
    planed: (f64, f64),
}

impl HullBody {
    /// `body` with `shell`, carrying `added` when it displaces `floating`.
    #[must_use]
    pub fn new(body: BodyId, shell: HydroMesh, added: AddedInertia, floating: CubicMeters) -> Self {
        Self {
            body,
            shell,
            added,
            floating,
            radiation: Radiation::NONE,
            ends: [End::default(); 2],
            dragged: None,
            last: Wetted::default(),
            set: AddedInertia::NONE,
            share: None,
            heave: Memory::default(),
            pitch: Memory::default(),
            planed: (0.0, 0.0),
        }
    }

    /// `body` with `shell` displacing `floating` in water of `density` under `gravity`, carrying the
    /// infinite-frequency added mass and the radiation memory that strip theory gives from the shell's own sections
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
        let added = AddedInertia { mass: strips.mass, coupling: strips.coupling, inertia: strips.inertia };
        let radiation = kn_hydro::radiation(&shell, level, STATIONS, water);
        let ends = kn_hydro::ends(&shell, level, water.0);
        Self { radiation, ends, ..Self::new(body, shell, added, floating) }
    }

    /// Forgets the waves the hull has made and the water it carried, for a body put somewhere new (§9.2).
    pub fn forget(&mut self) {
        self.heave.clear();
        self.pitch.clear();
        self.share = None;
    }

    /// What the water did at the last step, world axes, the moment about the centre of mass, but for the drag on its
    /// motion, which the physics takes with the step.
    #[must_use]
    pub fn last(&self) -> Wetted {
        self.last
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
        world: &mut World,
        density: KilogramsPerCubicMeter,
        surface: &impl Fn(kn_math::DVec3) -> Meters,
    ) -> bool {
        self.load_in(world, density, surface, Swell::CALM)
    }

    /// [`HullBody::load`] on waves: the pressure under the local surface, and Froude–Krylov's `ρ V a e^{−k d}` for
    /// the water's vertical acceleration `swell.lift` under the hull, through its centre of buoyancy (§3.2).
    pub fn load_in(
        &mut self,
        world: &mut World,
        density: KilogramsPerCubicMeter,
        surface: &impl Fn(kn_math::DVec3) -> Meters,
        swell: Swell,
    ) -> bool {
        let (Some(pose), Some((v, w))) = (world.pose(self.body), world.velocity(self.body)) else { return false };
        let half = 0.5 * world.settings().step.value();
        let (position, rotation) = (pose.position + v * half, DQuat::from_scaled_axis(w * half) * pose.rotation);
        let gravity = MetersPerSecondSquared::new(world.settings().gravity.length());
        let mut wetted = wet(&self.shell, (position, rotation), (density, gravity), surface, position);
        let push = swell.push(&wetted, density, surface);
        wetted.force += push;
        wetted.moment += (wetted.centre - position).cross(push);
        let share =
            kn_math::det::clamp(wetted.volume.value() / (HELD_FROM * self.floating.value().max(1e-12)), 0.0, 1.0);
        let (speed, turn) = (pose.rotation.inverse() * v, pose.rotation.inverse() * w);
        let added = AddedInertia {
            mass: self.added.mass * share,
            coupling: self.added.coupling * share,
            inertia: self.added.inertia * share,
        };
        let past = v - swell.flow_at(&wetted, surface);
        let motion = Motion { past, speed: v, turn: w, added };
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
        let heave = self.heave.push(self.radiation.heave, speed.y, step) * share * afloat;
        let pitch = self.pitch.push(self.radiation.pitch, turn.z, step) * share * afloat;
        wetted.force -= pose.rotation * (DVec3::Y * heave);
        wetted.moment -= pose.rotation * (DVec3::Z * pitch);
        // What the trailing end's section leaves in the wake.
        let [aft, fore] = self.ends;
        let end = if speed.x >= 0.0 { aft } else { fore };
        let left = speed.x.abs() * share;
        let drag = DVec3::new(0.0, -end.heave * (speed.y + turn.z * end.at), -end.sway * (speed.z - turn.y * end.at))
            * left
            * afloat;
        wetted.force += pose.rotation * drag;
        wetted.moment += pose.rotation * (DVec3::X * end.at).cross(drag);
        if added != self.set && !world.set_added_inertia(self.body, added) {
            return false;
        }
        let struck = self.share.map_or(0.0, |before| share - before);
        if struck > 0.0 {
            // The still water it newly carries is set moving with it, out of its own momentum.
            let (push, twist) = self.added.momentum(speed, turn);
            wetted.force -= pose.rotation * push * (struck / step);
            wetted.moment -= pose.rotation * twist * (struck / step);
        }
        (self.set, self.share) = (added, Some(share));
        if let Some(dragged) = &self.dragged {
            let placed = (&self.shell, (position, rotation), &wetted);
            let (push, twist) = dragged.set(
                world,
                self.body,
                placed,
                (density, gravity),
                surface,
                (speed, pose.rotation.inverse() * past, turn, (&plane, Meters::new(swell.depth))),
            );
            wetted.force += pose.rotation * push;
            wetted.moment += pose.rotation * twist;
        }
        apply(world, self.body, pose.position, wetted.force, wetted.moment);
        self.last = wetted;
        true
    }
}

/// The waves' vertical acceleration under a hull: what the caller samples at its centre (`WaterSample::lift`), and
/// the waves' wavenumber for its fall with depth, the ocean's peak.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Swell {
    /// The water's vertical acceleration at the surface, m/s².
    pub lift: f64,
    /// The wavenumber its fall with depth goes by, rad/m.
    pub wavenumber: f64,
    /// The water's velocity in the waves at the surface, m/s: it falls with depth as their acceleration does.
    pub orbit: DVec3,
    /// The current it all rides on, m/s, the same at any depth.
    pub current: DVec3,
    /// How deep the still water is, m: infinite in deep water.
    pub depth: f64,
}

impl Swell {
    /// Still water.
    pub const CALM: Self =
        Self { lift: 0.0, wavenumber: 0.0, orbit: DVec3::ZERO, current: DVec3::ZERO, depth: f64::INFINITY };

    /// How much of the waves' motion is left at the wetted volume's centre: `e^{−k d}`.
    fn left(self, wetted: &Wetted, surface: &impl Fn(DVec3) -> Meters) -> f64 {
        let depth = (surface(wetted.centre).value() - wetted.centre.y).max(0.0);
        kn_math::det::exp(-self.wavenumber.max(0.0) * depth)
    }

    /// The water's velocity at the wetted volume's centre.
    fn flow_at(self, wetted: &Wetted, surface: &impl Fn(DVec3) -> Meters) -> DVec3 {
        if self.orbit == DVec3::ZERO { self.current } else { self.current + self.orbit * self.left(wetted, surface) }
    }

    /// Froude–Krylov's dynamic push on the wetted volume `wetted`: the pressure gradient `−ρ a` of the water's own
    /// acceleration over the displaced volume, fallen by `e^{−k d}` at the centre of buoyancy's depth `d` (Newman,
    /// *Marine Hydrodynamics*, 1977; Fossen 2011). The hydrostatic sum under the local surface already holds the
    /// waves' height; this is the first-order part of the pressure's fall with depth that it leaves out, the Smith
    /// effect, so a wall-sided hull of draft `T` under a crest `η` feels `ρ g A η (1 − k T e^{−kT/2})` in all,
    /// linear theory's `ρ g A η e^{−kT}` to second order in `kT`.
    fn push(self, wetted: &Wetted, density: KilogramsPerCubicMeter, surface: &impl Fn(DVec3) -> Meters) -> DVec3 {
        let volume = wetted.volume.value();
        if volume <= 0.0 || self.lift == 0.0 {
            return DVec3::ZERO;
        }
        DVec3::Y * (density.value() * volume * self.lift * self.left(wetted, surface))
    }
}

#[cfg(test)]
mod tests;
