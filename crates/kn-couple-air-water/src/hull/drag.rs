//! The water's drag on a floating body, taken implicitly (`air-water-hydro.md` §4.2).
//!
//! The form drag and friction of the shell's own wetted faces ([`kn_hydro::drag`]) are the damping of the body's motion
//! over the water, `F = −D (u − u_w)`: `D` is set on the body for the coming step ([`World::set_body_drag`]) and
//! `D u_w`, what a moving sea pushes, is the force. A light raft in a stream settles at its speed whatever the step.
//!
//! A hull under way along its keel has §4.2's resistance there instead, the ITTC line with Holtrop & Mennen's form
//! factor, wave making and transom drag from its own particulars afloat, `R(|u|)` as the damping `R/|u|` along the keel through the
//! centre of buoyancy, its friction by the area it has wet and its waves by the volume it displaces; the waves lift its bow besides. In
//! shallow water it is held back more and drawn down onto the bed ([`kn_hydro::squat`]). That holds while
//! its keel lies nearer level than upright and some of it is dry; a hull gone under, or on end, is dragged as any other body is.

use kn_hydro::drag::{ACROSS, WHOLE};
use kn_hydro::resist::{allowance, form_factor, transom, viscous, wave_making};
use kn_hydro::squat::deep_speed;
use kn_hydro::{Behind, Bottom, Drag, Fouling, Hull, HydroMesh, Squat, Water, Wetted, drag, resist};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyDamping, BodyId, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, SquareMeters};

use super::HullBody;
use super::planing::{Motion, Plane, plane};

/// The share of the shell's volume under water from which it has gone under.
const UNDER: f64 = 0.98;
/// How far from level the keel may lie, its rise along itself.
const LEVEL: f64 = core::f64::consts::FRAC_1_SQRT_2;

/// The prismatic coefficient past which a hull has no bow to speak of (§4.2's regression was made from hulls of 0.55 to
/// 0.85): it is a box to the water, dragged by its own flat ends.
const FULLEST: f64 = 0.95;

/// How the water drags on a body.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dragged {
    /// The water's viscosity.
    pub viscosity: PascalSeconds,
    /// Its particulars as a hull afloat, its keel along the body's x axis; none for anything that is not a hull.
    pub hull: Option<Hull>,
    /// Its planing bottom and how deep its transom floats at rest, for a hull made to rise on it.
    pub bottom: Option<(Bottom, Meters)>,
    /// How shallow water draws it down, for a hull.
    pub squat: Squat,
    /// What grows on its bottom.
    pub fouling: Fouling,
}

impl HullBody {
    /// Dragged by water of `viscosity` whichever way it moves, as any closed shell is: a crate, a car, a wreck.
    #[must_use]
    pub fn dragged(self, viscosity: PascalSeconds) -> Self {
        let (squat, fouling) = (Squat::default(), Fouling::Smooth);
        Self { dragged: Some(Dragged { viscosity, hull: None, bottom: None, squat, fouling }), ..self }
    }

    /// Dragged by water of `viscosity` as a hull: its resistance along its keel (the body's x axis) from the
    /// particulars its own shell has afloat on an even keel, and the cross-flow drag of its drift, yaw and roll.
    /// A box barge, too full for the resistance's regression, is [`HullBody::dragged`].
    #[must_use]
    pub fn keeled(self, viscosity: PascalSeconds) -> Self {
        let level = kn_hydro::waterline(&self.shell, self.floating);
        let hull = resist::measure(&self.shell, (DVec3::ZERO, DQuat::IDENTITY), &|_| level, DVec3::X);
        let hull = hull.filter(|h| h.prismatic < FULLEST);
        let squat = Squat::of(&self.shell, level);
        Self { dragged: Some(Dragged { viscosity, hull, bottom: None, squat, fouling: Fouling::Smooth }), ..self }
    }

    /// [`HullBody::keeled`] for a hull that rises onto the plane, on the bottom its own shell has ([`Bottom::of`]).
    #[must_use]
    pub fn planing(self, viscosity: PascalSeconds) -> Self {
        let level = kn_hydro::waterline(&self.shell, self.floating);
        let bottom = Bottom::of(&self.shell).map(|b| (b, Meters::new((level.value() - b.keel.y).max(1e-3))));
        let keeled = self.keeled(viscosity);
        Self { dragged: keeled.dragged.map(|d| Dragged { bottom, ..d }), ..keeled }
    }

    /// Its bottom as foul as `fouling` where it runs as a hull ([`HullBody::keeled`]).
    pub const fn foul(&mut self, fouling: Fouling) {
        if let Some(dragged) = &mut self.dragged {
            dragged.fouling = fouling;
        }
    }
}

/// How much of `slope` times a hull's metacentric height the wave it climbs turns it by at `pitch`, bow up, `stiff` that
/// height over its length: the lever that rights a hull grows no further than a third of its length, where its water lies
/// under one end, so once it has pitched past that the slope adds little (`docs/decisions.md` §1360).
fn climbed(slope: f64, pitch: f64, stiff: f64) -> f64 {
    let share = |angle: f64| 1.0 + 9.0 * stiff * stiff * angle * angle;
    // The least slope whose two levers still differ by more than their rounding: under it, how the lever grows there.
    if slope.abs() < 1e-6 {
        let within = share(pitch);
        return slope.signum() / (within * det::sqrt(within));
    }
    let lever = |angle: f64| angle / det::sqrt(share(angle));
    (lever(pitch) - lever(pitch - slope)) / slope.abs()
}

impl Dragged {
    /// What this hull does at `speed` along its keel, in water of `(density, gravity)`, to its `screws` of `diameter`
    /// ([`resist::behind`]), nothing for what is no hull.
    #[must_use]
    pub fn behind(
        &self,
        (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
        speed: MetersPerSecond,
        screws: (usize, Meters),
    ) -> Behind {
        let water = Water { density, viscosity: self.viscosity, gravity };
        self.hull.map_or_else(Behind::default, |hull| {
            resist::behind(&hull, &water, speed, screws, allowance(&hull, &water, speed, self.fouling.sand()))
        })
    }

    /// Its planing bottom's lift and drag, its transom's section carrying `sway` sideways; no share of the whole for a hull that has none.
    pub(super) fn plane(
        &self,
        placed: (DVec3, DQuat),
        motion: &Motion,
        (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
        surface: &impl Fn(DVec3) -> Meters,
        (still, sway, floating): (&Wetted, f64, f64),
    ) -> Plane {
        let water = Water { density, viscosity: self.viscosity, gravity };
        let Some((bottom, draught)) = &self.bottom else { return Plane::default() };
        plane((bottom, *draught, sway, floating), placed, motion, (&water, surface), still)
    }

    /// Sets the drag on `body` for the coming step and gives the push of the water's own motion with it, body axes: its
    /// shell placed as it is wetted, in water of `(density, gravity)` under `surface`, moving at `speed`, over the
    /// water at `past`, turning at `turn` (body axes).
    pub(super) fn set(
        &self,
        world: &mut World,
        body: BodyId,
        (shell, placed, wetted): (&HydroMesh, (DVec3, DQuat), &Wetted),
        (density, gravity): (KilogramsPerCubicMeter, MetersPerSecondSquared),
        surface: &impl Fn(DVec3) -> Meters,
        (speed, past, turn, (plane, depth)): (DVec3, DVec3, DVec3, (&Plane, Meters)),
    ) -> (DVec3, DVec3) {
        let water = Water { density, viscosity: self.viscosity, gravity };
        let (position, rotation) = placed;
        let afloat = wetted.volume.value() < UNDER * shell.volume().value();
        let hull = self.hull.filter(|_| afloat && (rotation * DVec3::X).y.abs() < LEVEL);
        // On the plane, what its bottom feels in heave and pitch is its lift's.
        let free = if hull.is_some() { ACROSS - DVec3::Y * plane.share } else { WHOLE };
        let mut sum = drag(shell, placed, surface, (past, turn), (&water, free));
        let (mut climb, mut drawn) = (0.0, 0.0);
        if let Some(hull) = hull
            && past.x != 0.0
        {
            // In shallow water it is held back as it would be faster in deep.
            let midship = SquareMeters::new(hull.volume.value() / (hull.prismatic * hull.length.value()));
            let v = deep_speed(&water, depth, midship, MetersPerSecond::new(past.x));
            let rough = allowance(&hull, &water, v, self.fouling.sand());
            let rubs = viscous(&hull, &water, v, form_factor(&hull), rough).value();
            let afloat = 1.0 - plane.share;
            // On the plane only what it displaces beyond its bottom's wedge makes waves of its own.
            let making = afloat * wetted.volume.value() / hull.volume.value() + plane.share * plane.beyond;
            let waves = wave_making(&hull, &water, v).value() * making;
            let rest = transom(&hull, &water, v).value() + rubs * wetted.area.value() / hull.wetted.value();
            let over = past.x.abs();
            sum.add((waves + rest * afloat) / over, DVec3::X, rotation.inverse() * (wetted.centre - position));
            // The waves' push is its own pressure, square to the slope of the wave it climbs: it goes through the
            // longitudinal metacentre, `C_WP² B L³ / 12 ∇` over its buoyancy, and lifts its bow.
            let [length, beam] = [hull.length.value(), hull.beam.value()];
            let above =
                hull.waterplane * hull.waterplane * beam * length * length * length / (12.0 * hull.volume.value());
            let [lift, trim] = self.squat.load(&water, depth, MetersPerSecond::new(past.x));
            let slope =
                wave_making(&hull, &water, v).value() / (density.value() * gravity.value() * hull.volume.value());
            let pitch = det::asin(det::clamp((rotation * DVec3::X).y, -1.0, 1.0));
            // On the plane it is its lift that rights it, however it is trimmed.
            let felt = afloat * climbed(slope * past.x.signum(), pitch, above / length) + plane.share * past.x.signum();
            climb = waves * above * felt + trim * making;
            drawn = lift * making;
        }
        sum.add(plane.drag * plane.share, DVec3::X, plane.at);
        sum.angular.x_axis.x += plane.roll * plane.share;
        // The level way across it, about which its bow lifts.
        let across = DVec3::X.cross(rotation.inverse() * DVec3::Y);
        let Drag { linear, coupling, angular } = sum;
        if world.set_body_drag(body, BodyDamping { linear, coupling, angular }) {
            let (force, moment) = sum.hold(speed - past, DVec3::ZERO);
            (force + DVec3::Y * drawn, moment + across * climb)
        } else {
            // Not taken: pushed at the motion it starts the step with.
            let (force, moment) = sum.hold(past, turn);
            (DVec3::Y * drawn - force, across * climb - moment)
        }
    }
}
