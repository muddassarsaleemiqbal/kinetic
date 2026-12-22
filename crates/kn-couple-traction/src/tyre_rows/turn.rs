//! The tyre's sixth row, its turn: spin about the road's normal, so a wheel steered at a standstill meets the tread's
//! twist and then the bore torque, where slip angle has no meaning (`tyres.md` §2.4, L6; `kn_tyre::relax::turn`).
//!
//! A series row like the along and across ones: a torsional spring in series with the tread's damper `V_r / C_Mφ`,
//! `C_Mφ = C_κ b² / 12` (a rectangular brush's spin stiffness, `docs/decisions.md` §168); its cap the bore torque. The
//! spring is two in line (§736). The belt turns about the normal as a stiff ring on its side walls (the rigid ring of
//! Pacejka, *Tire and Vehicle Dynamics*, 3rd ed. 2012, ch. 9): walls whose stiffness across is `k_cy` in all, spread round
//! a circle of radius `r₀`, resist its turn with `k_cy r₀² / 2`. And the tread's own bristles, `C_κ / a` in shear over the
//! patch, twist with `(C_κ / a) (b² + (2a)²) / 12`.
//!
//! - **On a road** the bore torque is Johnson's `(3π / 16) μ F_z a_eq` (*Contact Mechanics*, 1985, §8.3), `a_eq` the
//!   radius of the circle of the patch's area, `μ` the mean of the friction ellipse's two coefficients with Savkoor's
//!   sliding fall, as the other rows have it.
//! - **On soil** the strength is uniform over the patch, not Hertzian: a disc of uniform shear strength `τ` turns
//!   against `(2/3) τ A a_eq`, the uniform-pressure clutch's torque (Shigley, *Mechanical Engineering Design*, the
//!   uniform-pressure disc clutch, `T = (2/3) μ F R` for a full disc), with `τ A` the contact's strength
//!   (`super::soil`). The tread's spin compliance is the soil secant's `C = F(i) / i` spread as the brush's,
//!   `C_Mφ = C b² / 12`: the along rows' compliance times `12 / b²`.
//!
//! A wheel rolling at a camber on a road would roll round a cone; held straight, its tread twists it toward its lean by
//! `M_γ = c_Mγ F_z a sin γ` ([`Camber::moment`]). That is the row's own drift, `M_γ` times the tread's compliance, so it
//! goes as the wheel stops. The moment a tyre keeps with no force across (`Alignment::moment`, `docs/decisions.md` §901)
//! is carried the same way.

use kn_physics::ExternalKind;
use kn_tyre::load::Camber;
use kn_tyre::relax::{bore_torque, spin_stiffness};
use kn_units::{Meters, Newtons, Pascals, Radians, SquareMeters};

use super::Tyre;
use super::soil::Shear;

impl Tyre {
    /// The turn row for the coming step: `load` and `pressure` on a patch `2 half` long, its tread passing at `speed`,
    /// on a road of friction `mu` or on soil sheared as `soil`, leaning `camber` toward `across`.
    pub(super) fn turn(
        &self,
        (load, pressure): (Newtons, Pascals),
        half: Meters,
        (speed, camber): (f64, Radians),
        (mu, soil): (f64, Option<Shear>),
    ) -> ExternalKind {
        let b = self.size.tread.value();
        let l = 2.0 * half.value();
        let [_, ky] = self.stiffness.spring;
        let (r0, bristles) = (self.size.free.value(), self.size.load.slip_stiffness(load, pressure));
        let ring = 0.5 * ky * r0 * r0;
        let rubber = if l > 0.0 { bristles.value() / (0.5 * l) * (b * b + l * l) / 12.0 } else { 0.0 };
        let torsion = if ring + rubber > 0.0 { ring * rubber / (ring + rubber) } else { 0.0 };
        let a_eq = libm::sqrt(b * l / core::f64::consts::PI);
        let (tread, cap, own) = match soil {
            Some(s) if b > 0.0 => (s.tread * 12.0 / (b * b), 2.0 / 3.0 * s.cap * a_eq, 0.0),
            _ => {
                let spin = spin_stiffness(bristles, self.size.tread);
                let tread = if spin > 0.0 { speed.abs() / spin } else { 0.0 };
                let lean = Camber::of(self.size.construction).moment(load, half, camber).value();
                let cap = bore_torque(mu, load, SquareMeters::new(b * l)).value();
                let held = mu * load.value();
                let used = if held > 0.0 { self.state.force[1] / held } else { 1.0 };
                let kept = self.alignment.moment(load, self.size.free, used).value();
                // Toward `across` is down about the normal, and rolling back it is up.
                (tread, cap, (kept - lean * speed.signum()) * tread)
            }
        };
        if !(torsion > 0.0 && tread.is_finite() && cap.is_finite()) {
            return super::wheel::IDLE_SERIES;
        }
        ExternalKind::Series { stiffness: torsion, damping: 0.0, deflection: self.state.twist, tread, drift: own, cap }
    }
}
