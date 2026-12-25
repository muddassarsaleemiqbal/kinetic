//! Stepping a rotor: sub-intervals, the blades' flap and the inflow, and the averaged wrench on the hub.

use core::f64::consts::{PI, TAU};

use kn_aero_surface::Wrench;
use kn_math::{DVec3, det};
use kn_units::Seconds;

use super::element::{Air, Loads};
use super::{Controls, Flap, Hub, Motion, Rotor, State, rough};
use crate::{Propagator, ground};

/// The most azimuth a sub-interval may cover, rad.
const PIECE: f64 = 0.22;

/// The flap's linear part and what the rest of its equation needs.
struct Flapping {
    propagator: Propagator,
    damping: f64,
    stiffness: f64,
    inertia: f64,
    spring: f64,
    stop: f64,
    rate: DVec3,
    acceleration: DVec3,
    spin: f64,
    /// The hinge's distance out, `S e / I` ([`Rotor::lead`]), and a blade's mass and its middle's distance from the hinge.
    out: f64,
    lead: f64,
    mass: f64,
    middle: f64,
}

/// The share of its length a blade keeps that keeps `share` of its inertia.
fn length(share: f64) -> f64 {
    if share < 1.0 { det::pow(det::max(share, 1.0e-9), 1.0 / 3.0) } else { 1.0 }
}

impl Flapping {
    /// The flap's acceleration from the loads, less the hub's inertial terms and the spring, then the part the
    /// propagator does not take exactly: `g = β̈ + c β̇ + ω² β`.
    /// `share` is what is left of the blade's inertia, over the whole blade's.
    fn forcing(&self, loads: &Loads, psi: f64, beta: f64, (flap, share): (Flap, f64)) -> f64 {
        let (sin_psi, cos_psi) = det::sin_cos(psi);
        let radial = DVec3::new(cos_psi, sin_psi, 0.0);
        let axis = DVec3::new(sin_psi, -cos_psi, 0.0);
        let (sin_beta, cos_beta) = det::sin_cos(beta);
        let along = radial * cos_beta + DVec3::Z * sin_beta;
        let normal = DVec3::Z * cos_beta - radial * sin_beta;
        let total = self.rate + DVec3::Z * self.spin;
        let inertial =
            self.acceleration.dot(axis) + self.rate.dot(total.cross(axis)) + total.dot(along) * total.dot(normal);
        // The hinge, a metre out, is flung round with the hub; a blade broken to `l` keeps `l²` of its first moment.
        let flung = self.lead * self.flung(radial, DVec3::ZERO).dot(normal) / length(share);
        let accel = loads.hinge / (self.inertia * share) - inertial - flung - self.spring * flap.angle / share;
        accel + self.damping * flap.rate + self.stiffness * flap.angle
    }

    /// The acceleration of a point at `at` from the hub's centre that goes round with the shaft and moves by `velocity` over
    /// that.
    fn flung(&self, at: DVec3, velocity: DVec3) -> DVec3 {
        let shaft = DVec3::Z * self.spin;
        let round = shaft.cross(at);
        self.acceleration.cross(at)
            + self.rate.cross(self.rate.cross(at))
            + self.rate.cross(round + velocity) * 2.0
            + shaft.cross(round + velocity * 2.0)
    }

    /// The moment about the flap's axis that a blade's pull on its hinge out from the shaft gives the hub, N·m: the hinge's
    /// distance times the lift on the blade less what its middle's acceleration takes ([`Self::forcing`]'s arguments, and
    /// the `forcing` it gave).
    fn shear(&self, loads: &Loads, psi: f64, beta: f64, (flap, share): (Flap, f64), forcing: f64) -> f64 {
        if self.out <= 0.0 {
            return 0.0;
        }
        let (sin_psi, cos_psi) = det::sin_cos(psi);
        let radial = DVec3::new(cos_psi, sin_psi, 0.0);
        let (sin_beta, cos_beta) = det::sin_cos(beta);
        let along = radial * cos_beta + DVec3::Z * sin_beta;
        let normal = DVec3::Z * cos_beta - radial * sin_beta;
        let accel = forcing - self.damping * flap.rate - self.stiffness * flap.angle;
        let left = length(share);
        let middle = self.middle * left;
        let flung = self.flung(radial * self.out + along * middle, normal * (middle * flap.rate))
            + (normal * accel - along * (flap.rate * flap.rate)) * middle;
        self.out * (loads.force.z - self.mass * left * flung.z)
    }

    /// One flap degree of freedom over the sub-interval, held at its stops, and the rate the stop took from it.
    fn advance(&self, flap: Flap, forcing: f64) -> (Flap, f64) {
        let (angle, rate) = self.propagator.apply(flap.angle, flap.rate, forcing);
        let held = if angle > self.stop {
            Flap { angle: self.stop, rate: det::min(rate, 0.0) }
        } else if angle < -self.stop {
            Flap { angle: -self.stop, rate: det::max(rate, 0.0) }
        } else {
            Flap { angle, rate }
        };
        (held, rate - held.rate)
    }
}

impl State {
    /// Steps the rotor by `dt` and returns the air's mean wrench on the hub over it, in hub axes about the hub centre.
    /// The moment's `z` is the air's torque on the shaft (negative while the rotor is driven).
    pub fn step(&mut self, rotor: &Rotor, motion: &Motion, controls: &Controls, dt: Seconds) -> Wrench {
        let radius = rotor.blade.radius.value();
        let spin = det::max(motion.spin.value(), 0.0);
        let scale = det::max(spin * radius, 1.0);
        let ratio = self.scale / scale;
        self.inflow.states = self.inflow.states.map(|s| s * ratio);
        self.scale = scale;
        let pieces = det::max(1.0, (spin * dt.value() / PIECE).ceil());
        let h = dt.value() / pieces;
        let flapping = flapping(rotor, motion, h);
        let from = (self.azimuth.value(), dt.value());
        let unbalance = self.unbalance(rotor, spin, from.0, from.1) + self.weighed(rotor, spin, from);
        let mut total = Wrench::default();
        self.bump = 0.0;
        self.links = [0.0; 3];
        let mut done = 0.0;
        while done < pieces - 0.5 {
            let wrench = self.piece(rotor, motion, controls, &flapping, h);
            total.force += wrench.force / pieces;
            total.moment += wrench.moment / pieces;
            done += 1.0;
        }
        self.bump /= pieces;
        self.links = self.links.map(|l| l / pieces);
        self.azimuth = kn_units::Radians::new(self.azimuth.value().rem_euclid(TAU));
        let (force, moment) = self.rough(rotor, motion, total.force.z, dt.value());
        total.force += force + unbalance;
        total.moment += moment;
        self.clock += dt.value();
        total
    }

    /// The vortex ring's roughness over a step of `dt` seconds making `thrust`, read at the step's middle.
    fn rough(&self, rotor: &Rotor, motion: &Motion, thrust: f64, dt: f64) -> (DVec3, DVec3) {
        let hover = det::sqrt(0.5 * det::max(self.forcing[0], 0.0));
        if hover <= 0.0 {
            return (DVec3::ZERO, DVec3::ZERO);
        }
        rough::roughness(self.clock + 0.5 * dt, self.ring(motion), thrust, rotor.blade.radius.value())
    }

    /// How deep the rotor sits in the vortex ring state, 0 to 1 ([`crate::wake::depth`]), in `motion` at the thrust it
    /// last gave.
    #[must_use]
    pub fn ring(&self, motion: &Motion) -> f64 {
        let hover = det::sqrt(0.5 * det::max(self.forcing[0], 0.0));
        if hover <= 0.0 {
            return 0.0;
        }
        let (mu, climb) = self.wind(motion);
        crate::wake::depth(climb / hover, mu / hover)
    }

    /// One sub-interval of `h` seconds.
    fn piece(&mut self, rotor: &Rotor, motion: &Motion, controls: &Controls, flapping: &Flapping, h: f64) -> Wrench {
        let mid = self.azimuth.value() + 0.5 * flapping.spin * h;
        let (mu, climb) = self.wind(motion);
        let wind = self.face(motion, h);
        let mut inflow = self.inflow;
        inflow.step(self.forcing, mu, climb, 0.5 * self.scale * h / rotor.blade.radius.value());
        let air = Air {
            rotor,
            controls,
            section: rotor.blade.effective(),
            ice: &self.ice,
            sets: &self.sets,
            air: motion.air,
            rate: motion.rate,
            spin: flapping.spin,
            density: motion.density.value(),
            sound: motion.sound.value(),
            inflow,
            scale: self.scale * self.ground(rotor, motion),
            wind,
        };
        let precone = rotor.precone.value();
        let count = rotor.blade.count;
        let spacing = TAU / f64::from(count.max(1));
        let mut sum = Loads::default();
        let spring = rotor.spring.value();
        let lefts = &self.left;
        let left = |b: usize| lefts.get(b).copied().unwrap_or(1.0);
        let mut held = DVec3::ZERO;
        // `passed` is what a hinge passes on about its own axis: its spring's moment and the blade's pull on it.
        let mut add = |loads: &Loads, psi: f64, passed: Option<f64>| {
            let axis = DVec3::new(det::sin(psi), -det::cos(psi), 0.0);
            held += DVec3::new(1.0, -axis.y, axis.x) * loads.link;
            sum.force += loads.force;
            sum.moment += loads.moment;
            if let Some(about) = passed {
                sum.moment += axis * (about - loads.moment.dot(axis));
            }
            sum.thrust += loads.thrust;
            sum.sine += loads.sine;
            sum.cosine += loads.cosine;
        };
        // The momentum a stop takes from what flaps goes to the hub, as a moment over the sub-interval.
        let mut struck = DVec3::ZERO;
        let stop =
            |psi: f64, taken: f64| DVec3::new(det::sin(psi), -det::cos(psi), 0.0) * (flapping.inertia * taken / h);
        match rotor.hub {
            Hub::Rigid => {
                let mut at = 0.0;
                for b in 0..usize::try_from(count).unwrap_or(0) {
                    let psi = mid + spacing * at;
                    add(&air.blade((b, left(b)), psi, precone, 0.0), psi, None);
                    at += 1.0;
                }
            }
            Hub::Articulated => {
                let mut at = 0.0;
                for (b, flap) in self.flaps.iter_mut().enumerate() {
                    let (psi, share) = (mid + spacing * at, rotor.share(left(b)));
                    if share > 0.0 {
                        let half = Flap { angle: flap.angle + 0.5 * h * flap.rate, rate: flap.rate };
                        let loads = air.blade((b, left(b)), psi, precone + half.angle, half.rate);
                        let forcing = flapping.forcing(&loads, psi, precone + half.angle, (half, share));
                        let pull = flapping.shear(&loads, psi, precone + half.angle, (half, share), forcing);
                        let (held, taken) = flapping.advance(*flap, forcing);
                        *flap = held;
                        add(&loads, psi, Some(spring * half.angle + pull));
                        struck += stop(psi, share * taken);
                    }
                    at += 1.0;
                }
            }
            Hub::Teetering => {
                let shares = [rotor.share(left(0)), rotor.share(left(1))];
                let whole = shares[0] + shares[1];
                if let Some(flap) = self.flaps.first_mut().filter(|_| whole > 0.0) {
                    let half = Flap { angle: flap.angle + 0.5 * h * flap.rate, rate: flap.rate };
                    let mirror = Flap { angle: -half.angle, rate: -half.rate };
                    let mut pull = 0.0;
                    for (b, (psi, flap, way)) in [(mid, half, 1.0), (mid + PI, mirror, -1.0)].into_iter().enumerate() {
                        let share = shares.get(b).copied().unwrap_or(0.0);
                        if share <= 0.0 {
                            continue;
                        }
                        let loads = air.blade((b, left(b)), psi, precone + flap.angle, flap.rate);
                        pull += way * share * flapping.forcing(&loads, psi, precone + flap.angle, (flap, share));
                        add(&loads, psi, Some(spring * flap.angle));
                    }
                    let (held, taken) = flapping.advance(*flap, pull / whole);
                    *flap = held;
                    struck += stop(mid, whole * taken);
                }
            }
        }
        self.bump += struck.length();
        sum.moment += struck;
        if self.is_broken() {
            sum.force += self.imbalance(rotor, flapping.spin, mid, spacing);
        }
        self.links = (DVec3::from_array(self.links) + held).to_array();
        self.advance_inflow(rotor, motion, &sum, inflow.states[0], h);
        self.azimuth = kn_units::Radians::new(self.azimuth.value() + flapping.spin * h);
        Wrench { force: sum.force, moment: sum.moment }
    }

    /// Turns the inflow's axes to the wind of the coming `h` seconds, and gives its azimuth in hub axes. The inflow is the air's: where the wind
    /// comes round, as it does at once when a hovering rotor's drift goes from one way to the other, what stands over the disc stands
    /// where it did, and only its reading along the wind and across it is another.
    fn face(&mut self, motion: &Motion, h: f64) -> f64 {
        let wind = det::atan2(motion.air.y, motion.air.x);
        // The hub has turned under it meanwhile.
        let by = wind - self.faces + motion.rate.z * h;
        self.faces = wind;
        if by == 0.0 {
            return wind;
        }
        let (sin, cos) = det::sin_cos(by);
        for [_, sine, cosine] in [&mut self.inflow.states, &mut self.forcing] {
            (*sine, *cosine) = (*sine * cos - *cosine * sin, *sine * sin + *cosine * cos);
        }
        wind
    }

    /// Cheeseman and Bennett's factor on the induced inflow near the ground.
    fn ground(&self, rotor: &Rotor, motion: &Motion) -> f64 {
        motion.height.map_or(1.0, |height| {
            let induced = det::max(self.inflow.states[0] * self.scale, 1.0e-3);
            let forward = det::hypot(motion.air.x, motion.air.y) / induced;
            ground::induced_ratio(height.value() / rotor.blade.radius.value(), forward)
        })
    }

    /// The inflow over the sub-interval, forced by the blades' thrust and its first moments, its mass flow read at
    /// the midpoint's mean inflow `about`.
    fn advance_inflow(&mut self, rotor: &Rotor, motion: &Motion, sum: &Loads, about: f64, h: f64) {
        let norm = motion.density.value() * rotor.blade.disc() * self.scale * self.scale;
        self.forcing = if norm > 0.0 { [sum.thrust / norm, sum.sine / norm, sum.cosine / norm] } else { [0.0; 3] };
        let (mu, climb) = self.wind(motion);
        self.inflow.step_about(about, self.forcing, mu, climb, self.scale * h / rotor.blade.radius.value());
    }

    /// The advance ratio and the climb inflow, over the inflow's scale.
    fn wind(&self, motion: &Motion) -> (f64, f64) {
        (det::hypot(motion.air.x, motion.air.y) / self.scale, -motion.air.z / self.scale)
    }
}

/// The flap's linear coefficients over a sub-interval of `h` seconds.
fn flapping(rotor: &Rotor, motion: &Motion, h: f64) -> Flapping {
    let spin = det::max(motion.spin.value(), 0.0);
    let lock = rotor.lock(motion.density);
    let inertia = det::max(rotor.inertia.value(), 1.0e-9);
    let spring = rotor.spring.value() / inertia;
    let damping = lock * spin / 8.0;
    let stiffness = spin * spin * (1.0 + rotor.lead() + lock * rotor.pitch_flap / 8.0) + spring;
    Flapping {
        propagator: Propagator::new(damping, stiffness, h),
        damping,
        stiffness,
        inertia,
        spring,
        stop: rotor.stop.value(),
        rate: motion.rate,
        acceleration: motion.acceleration,
        spin,
        out: rotor.out(),
        lead: rotor.lead(),
        mass: rotor.blade_mass().value(),
        middle: 0.5 * rotor.arm(),
    }
}
