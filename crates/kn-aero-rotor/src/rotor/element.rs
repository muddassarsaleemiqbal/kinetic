//! One blade's air loads in hub axes, summed over its elements.

use kn_aero_surface::Section;
use kn_math::{DVec3, det};
use kn_units::Radians;

use super::{Controls, Rotor};
use crate::Inflow;
use crate::blade::{GAUSS_2, GAUSS_8, span};

/// What a sub-interval's elements read, the same for every blade.
pub(super) struct Air<'a> {
    pub rotor: &'a Rotor,
    pub controls: &'a Controls,
    pub section: Section,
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

/// One blade's loads.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct Loads {
    /// Force on the blade and its moment about the hub centre, hub axes.
    pub force: DVec3,
    pub moment: DVec3,
    /// The moment about the flap hinge's axis `a = −e_T`.
    pub hinge: f64,
    /// The thrust (along the shaft) and its first moments `Σ dT r sin ψ_w`, `Σ dT r cos ψ_w` in wind axes, N.
    pub thrust: f64,
    pub sine: f64,
    pub cosine: f64,
}

impl Air<'_> {
    /// The loads on a blade at azimuth `psi` flapped `beta` from the shaft's normal plane at rate `rate`, `left` of its
    /// length still on the hub: a broken blade ends there, its tip loss with it.
    pub fn blade(&self, psi: f64, beta: f64, rate: f64, left: f64) -> Loads {
        let blade = &self.rotor.blade;
        let (sin_psi, cos_psi) = det::sin_cos(psi);
        let radial = DVec3::new(cos_psi, sin_psi, 0.0);
        let tangent = DVec3::new(-sin_psi, cos_psi, 0.0);
        let (sin_beta, cos_beta) = det::sin_cos(beta);
        let along = radial * cos_beta + DVec3::Z * sin_beta;
        let normal = DVec3::Z * cos_beta - radial * sin_beta;
        let c = self.controls;
        let pitch = c.collective.value() + c.cosine.value() * cos_psi + c.sine.value() * sin_psi
            - self.rotor.pitch_flap * (beta - self.rotor.precone.value());
        let (sin_wind, cos_wind) = det::sin_cos(psi - self.wind);
        let mut loads = Loads::default();
        if left <= blade.root {
            return loads;
        }
        let tip = det::clamp(self.rotor.tip * left, blade.root, left);
        let lifting = span(GAUSS_8, blade.root, tip).map(|(r, w)| (r, w, true));
        let dragging = span(&GAUSS_2, tip, left).map(|(r, w)| (r, w, false));
        let radius = blade.radius.value();
        for (r, weight, lifts) in lifting.chain(dragging) {
            let at = along * (r * radius);
            let induced = self.inflow.at(r, psi - self.wind) * self.scale;
            let air = self.air
                - DVec3::Z * induced
                - self.rate.cross(at)
                - (DVec3::Z * self.spin).cross(at)
                - normal * (r * radius * rate);
            let (ut, up) = (-air.dot(tangent), -air.dot(normal));
            let speed2 = ut * ut + up * up;
            if speed2 < 1.0e-12 {
                continue;
            }
            let speed = det::sqrt(speed2);
            let alpha = blade.pitch(Radians::new(pitch), r) - det::atan2(up, ut);
            let coefficients = self.section.coefficients(Radians::new(alpha), speed / self.sound);
            let q = 0.5 * self.density * speed * blade.chord.value() * radius * weight;
            let lift = if lifts { coefficients.lift } else { 0.0 };
            let force =
                (normal * ut - tangent * up) * (q * lift) - (tangent * ut + normal * up) * (q * coefficients.drag);
            let moment = at.cross(force);
            let thrust = force.z;
            loads.force += force;
            loads.moment += moment;
            loads.hinge -= moment.dot(tangent);
            loads.thrust += thrust;
            loads.sine += thrust * r * sin_wind;
            loads.cosine += thrust * r * cos_wind;
        }
        loads
    }
}
