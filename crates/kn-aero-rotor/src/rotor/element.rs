//! One blade's air loads in hub axes, summed over its elements.

use core::f64::consts::FRAC_PI_8;

use kn_aero_surface::{Ice, Section};
use kn_math::{DVec3, det};
use kn_units::Radians;

use super::{BladeSet, Controls, Rotor, ice};
use crate::Inflow;
use crate::blade::{GAUSS_2, GAUSS_8, span};

/// What a sub-interval's elements read, the same for every blade.
pub(super) struct Air<'a> {
    pub rotor: &'a Rotor,
    pub controls: &'a Controls,
    pub section: Section,
    /// The ice on each blade; empty while they are clean.
    pub ice: &'a [[Ice; ice::STATIONS]],
    /// How the blades are set apart; empty while they are all alike.
    pub sets: &'a [BladeSet],
    /// The hub's air and angular velocity, and the shaft's speed.
    pub air: DVec3,
    pub rate: DVec3,
    pub spin: f64,
    pub density: f64,
    pub sound: f64,
    /// The inflow, its scale in m/s, and the in-plane wind's azimuth in hub axes.
    pub inflow: Inflow,
    pub scale: f64,
    pub wind: f64,
}

/// The air's viscosity, Pa·s: a warm day's and a cold day's are within a tenth of it.
const VISCOSITY: f64 = 1.789_4e-5;

/// One blade's loads.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Loads {
    /// Force on the blade and its moment about the hub centre, hub axes.
    pub force: DVec3,
    pub moment: DVec3,
    /// The moment about the flap hinge, along its axis `a = −e_T`.
    pub hinge: f64,
    /// The moment its pitch link holds it with, toward more pitch ([`super::links`]).
    pub link: f64,
    /// The thrust (along the shaft) and its first moments `Σ dT r sin ψ_w`, `Σ dT r cos ψ_w` in wind axes, N.
    pub thrust: f64,
    pub sine: f64,
    pub cosine: f64,
}

impl Air<'_> {
    /// The loads on blade `index` at azimuth `psi` flapped `beta` from the shaft's normal plane at rate `rate`, `left` of
    /// its length still on the hub: a broken blade ends there, its tip loss with it.
    pub fn blade(&self, (index, left): (usize, f64), psi: f64, beta: f64, rate: f64) -> Loads {
        let blade = &self.rotor.blade;
        let (sin_psi, cos_psi) = det::sin_cos(psi);
        let radial = DVec3::new(cos_psi, sin_psi, 0.0);
        let tangent = DVec3::new(-sin_psi, cos_psi, 0.0);
        let (sin_beta, cos_beta) = det::sin_cos(beta);
        let along = radial * cos_beta + DVec3::Z * sin_beta;
        let normal = DVec3::Z * cos_beta - radial * sin_beta;
        let c = self.controls;
        let set = self.sets.get(index).map_or(0.0, |s| s.pitch.value());
        let pitch = c.collective.value() + set + c.cosine.value() * cos_psi + c.sine.value() * sin_psi
            - self.rotor.pitch_flap * (beta - self.rotor.precone.value());
        let (sin_wind, cos_wind) = det::sin_cos(psi - self.wind);
        // The blade's turning about its own length: the swashplate's, and the hub's and shaft's along it.
        let turning = self.spin * (c.sine.value() * cos_psi - c.cosine.value() * sin_psi)
            - self.rotor.pitch_flap * rate
            + (self.rate + DVec3::Z * self.spin).dot(along);
        let cyclic = c.cosine.value() * cos_psi + c.sine.value() * sin_psi;
        let mut loads = Loads::default();
        if left <= blade.root {
            return loads;
        }
        let tip = det::clamp(self.rotor.tip * left, blade.root, left);
        let sections = ice::sections(self.section, self.ice.get(index), blade.chord);
        let outer = sections.last().copied().unwrap_or(self.section);
        let lifting = span(GAUSS_8, blade.root, tip).zip(sections).map(|((r, w), s)| (r, w, s, true));
        let dragging = span(&GAUSS_2, tip, left).map(|(r, w)| (r, w, outer, false));
        let (radius, out) = (blade.radius.value(), self.rotor.out());
        let (mut flattening, mut twist) = (0.0, 0.0);
        for (r, weight, section, lifts) in lifting.chain(dragging) {
            // Out along the hub to the hinge, and along the blade past it.
            let past = r * radius - out;
            let at = radial * det::min(r * radius, out) + along * det::max(past, 0.0);
            let induced = self.inflow.at(r, psi - self.wind) * self.scale * blade.induced;
            let air = self.air
                - DVec3::Z * induced
                - self.rate.cross(at)
                - (DVec3::Z * self.spin).cross(at)
                - normal * (det::max(past, 0.0) * rate);
            let (ut, up) = (-air.dot(tangent), -air.dot(normal));
            let (sin_theta, cos_theta) = det::sin_cos(blade.pitch(Radians::new(pitch), r));
            flattening += weight * sin_theta * cos_theta;
            let speed2 = ut * ut + up * up;
            if speed2 < 1.0e-12 {
                continue;
            }
            let speed = det::sqrt(speed2);
            let alpha = blade.pitch(Radians::new(pitch), r) - det::atan2(up, ut);
            let section = section.at(self.density * speed * blade.chord.value() / VISCOSITY);
            let coefficients = section.coefficients(Radians::new(alpha), speed / self.sound);
            let q = 0.5 * self.density * speed * blade.chord.value() * radius * weight;
            let damping = FRAC_PI_8 * blade.chord.value() * turning / speed;
            twist += q * speed * blade.chord.value() * (coefficients.moment - damping);
            let lift = if lifts { coefficients.lift } else { 0.0 };
            let force =
                (normal * ut - tangent * up) * (q * lift) - (tangent * ut + normal * up) * (q * coefficients.drag);
            let moment = at.cross(force);
            let thrust = force.z;
            loads.force += force;
            loads.moment += moment;
            loads.hinge += det::max(past, 0.0) * force.dot(normal);
            loads.thrust += thrust;
            loads.sine += thrust * r * sin_wind;
            loads.cosine += thrust * r * cos_wind;
        }
        // The cut-out's share of the plate turns at the lifting part's mean pitch.
        let mean = flattening / (left - blade.root);
        loads.link = self.rotor.feathering().value() * left * self.spin * self.spin * (mean - cyclic) - twist;
        loads
    }
}
