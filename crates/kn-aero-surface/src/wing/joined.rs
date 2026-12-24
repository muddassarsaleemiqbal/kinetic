//! A wing's share of one system for all the wings of a body: Newton's method on every strip of every wing at once.
//!
//! Wings solved in turn, each in the others' wash as last solved, take several rounds of several steps each. Written as one system the
//! whole settles in two or three steps, and its matrix, factored, then tells how every circulation answers a small change of the air,
//! which is what a body's velocity Jacobian asks for. The strip's equation is the lifting line's own (`wing.rs`),
//! `R = Γ − ½ |V_⊥| c c_l(α)`, and what the rest of the system needs of it is `R` and how the lift side goes with the air at the strip.

use kn_math::{DMat3, DVec3, det};
use kn_units::{KilogramsPerCubicMeter, MetersPerSecond, Radians};

use super::{SLOPE_STEP, STILL, Wing, WingLoads};
use crate::Coefficients;

/// One strip's equation where it stands.
#[derive(Clone, Copy, Debug)]
pub struct Pull {
    /// Its circulation less what its section carries in the air it meets, m²/s.
    pub residual: f64,
    /// How what its section carries goes with the air at the strip: m²/s for each m/s, the wing's axes.
    pub by: DVec3,
}

/// How one strip's force and moment go with the air at it, where it stands, the wing's axes.
#[derive(Clone, Copy, Debug)]
pub struct Sway {
    /// Its force by the air it meets, the wing's own wash and all, its circulation held.
    pub force: DMat3,
    /// Its force for each m²/s of circulation.
    pub by_circulation: DVec3,
    /// Its force for each part its Reynolds number grows by.
    pub by_met: DVec3,
    /// Its moment about its span by the air it meets.
    pub moment: DVec3,
    /// What its section carries, m²/s, for each part its Reynolds number grows by.
    pub carries: f64,
    /// The part its Reynolds number grows by with the air there, the wing's own wash apart.
    pub thickens: DVec3,
}

/// `a bᵀ`.
fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

impl Wing {
    /// Meets `air` (as [`Wing::solve`]) with its circulation as it stands, solving nothing; `false` if there is not one a strip.
    pub fn meet(&mut self, air: &[DVec3], density: KilogramsPerCubicMeter) -> bool {
        if air.len() != self.strips.len() {
            return false;
        }
        self.face(air, density);
        true
    }

    /// Strip `i`'s equation in `air`, which the wing has met; `None` where its section carries less at a higher angle,
    /// where Newton's method needs more care ([`Wing::solve`]).
    #[must_use]
    pub fn pull(&self, i: usize, air: &[DVec3], sound: MetersPerSecond) -> Option<Pull> {
        let (frame, strip, section) = (self.frames.get(i)?, self.strips.get(i)?, self.sections.get(i)?);
        let v = self.local(i, air);
        let (vn, vc) = (v.dot(frame.normal), v.dot(frame.chord));
        let speed2 = (vn * vn + vc * vc).max(STILL);
        let speed = det::sqrt(speed2);
        let (alpha, mach) = (det::atan2(vn, vc), speed / sound.value().max(1.0));
        let lift = section.lift(alpha, mach);
        let slope =
            (section.lift(alpha + SLOPE_STEP, mach) - section.lift(alpha - SLOPE_STEP, mach)) / (2.0 * SLOPE_STEP);
        // A little faster it carries a little more, as the air's squeezing goes (Prandtl and Glauert).
        let quicker = speed * (section.lift(alpha, mach + SLOPE_STEP) - lift) / (SLOPE_STEP * sound.value().max(1.0));
        if slope < 0.0 {
            return None;
        }
        let half_chord = 0.5 * strip.chord.value();
        let faster = (frame.normal * vn + frame.chord * vc) * ((lift + quicker) / speed);
        let steeper = (frame.normal * vc - frame.chord * vn) * (slope / speed);
        let carried = self.circulation.get(i).copied().unwrap_or(0.0);
        Some(Pull { residual: carried - half_chord * speed * lift, by: (faster + steeper) * half_chord })
    }

    /// How what strip `i` feels goes with the air at it, where the wing has met and solved `air` of `density`; `None` in still air.
    #[must_use]
    pub fn sways(
        &self,
        i: usize,
        air: &[DVec3],
        density: KilogramsPerCubicMeter,
        sound: MetersPerSecond,
    ) -> Option<Sway> {
        let (frame, strip, section) = (self.frames.get(i)?, self.strips.get(i)?, self.sections.get(i)?);
        let (v, met) = (self.local(i, air), air.get(i).copied()?);
        let (vn, vc) = (v.dot(frame.normal), v.dot(frame.chord));
        let speed2 = vn * vn + vc * vc;
        if speed2 <= STILL {
            return None;
        }
        let (speed, sound) = (det::sqrt(speed2), sound.value().max(1.0));
        let (alpha, mach) = (det::atan2(vn, vc), speed / sound);
        let at = |alpha: f64, mach: f64| section.coefficients(Radians::new(alpha), mach);
        let here = at(alpha, mach);
        let (up, down, quick) =
            (at(alpha + SLOPE_STEP, mach), at(alpha - SLOPE_STEP, mach), at(alpha, mach + SLOPE_STEP));
        // By the angle, by the speed's own logarithm, and by the Reynolds number's.
        let by_angle = |f: fn(&Coefficients) -> f64| (f(&up) - f(&down)) / (2.0 * SLOPE_STEP);
        let by_speed = |f: fn(&Coefficients) -> f64| (f(&quick) - f(&here)) * mach / SLOPE_STEP;
        let reynolds = density.value() / self.viscosity.max(1e-9) * met.length() * strip.chord.value();
        let thicker = self.dressed.get(i)?.at(reynolds * (1.0 + SLOPE_STEP)).coefficients(Radians::new(alpha), mach);
        let by_reynolds = |f: fn(&Coefficients) -> f64| (f(&thicker) - f(&here)) / SLOPE_STEP;
        let stream = frame.normal * vn + frame.chord * vc;
        let ahead = stream / speed;
        // How the angle and the speed's logarithm go with the air.
        let (turns, gains) = ((frame.normal * vc - frame.chord * vn) / speed2, ahead / speed);
        let (chord, line) = (strip.chord.value(), strip.end - strip.start);
        let q_area = 0.5 * density.value() * speed2 * chord * frame.length;
        let gamma = density.value() * self.circulation.get(i).copied().unwrap_or(0.0);
        // `v × l` as a matrix on `v`, and the drag `q A c_d` along the stream, which is `½ ρ A |v| c_d` times the stream itself.
        let lifts = DMat3::from_cols(DVec3::X.cross(line), DVec3::Y.cross(line), DVec3::Z.cross(line)) * gamma;
        let plane = outer(frame.normal, frame.normal) + outer(frame.chord, frame.chord);
        let drag = |c: &Coefficients| c.drag;
        let grows = turns * by_angle(drag) + gains * (by_speed(drag) + here.drag);
        let drags = plane * (q_area * here.drag / speed) + outer(ahead, grows) * q_area;
        let couple = |c: &Coefficients| c.moment;
        let pitch = turns * by_angle(couple) + gains * (by_speed(couple) + 2.0 * here.moment);
        let thickens = met / met.length_squared().max(STILL);
        let half = 0.5 * chord * speed;
        Some(Sway {
            force: lifts + drags,
            by_circulation: v.cross(line) * density.value(),
            by_met: ahead * (q_area * by_reynolds(drag)),
            moment: pitch * (q_area * chord),
            carries: half * by_reynolds(|c| c.lift),
            thickens,
        })
    }

    /// The velocity a unit of each strip's circulation adds at strip `i`'s control point, its wake trailing as it does in the air last met.
    pub fn own_wash(&self, i: usize) -> impl Iterator<Item = DVec3> + '_ {
        let (n, share) = (self.strips.len(), self.ground * self.trails);
        self.influence.get(i * n..(i + 1) * n).unwrap_or(&[]).iter().map(move |u| *u * share)
    }

    /// Whether its wake trails wholly off one edge or the other, and not between as it does square on to the air.
    #[must_use]
    pub fn settled(&self) -> bool {
        self.trails.abs() >= 1.0
    }

    /// What the ground leaves of what it induces ([`Wing::set_ground`]).
    #[must_use]
    pub const fn spared(&self) -> f64 {
        self.ground
    }

    /// Changes each strip's circulation by `steps`; `false` where one would be more than the strip can have in `air`.
    pub fn stir(&mut self, steps: &[f64], air: &[DVec3]) -> bool {
        let most = self.most(air);
        self.circulation.iter_mut().zip(steps).for_each(|(g, s)| *g += s);
        self.circulation.iter().zip(&most).all(|(g, m)| g.abs() <= *m)
    }

    /// Sets each strip's circulation.
    pub fn recall(&mut self, circulation: &[f64]) {
        self.circulation.iter_mut().zip(circulation).for_each(|(g, c)| *g = *c);
    }

    /// What it feels in `air` with its circulation as it stands, met and solved elsewhere.
    pub fn feel(&mut self, air: &[DVec3], density: KilogramsPerCubicMeter, sound: MetersPerSecond) -> WingLoads {
        self.loads(air, density.value(), sound.value().max(1.0))
    }
}
