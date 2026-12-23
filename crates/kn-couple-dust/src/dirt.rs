//! What a machine at work gets on itself (`damage-wear.md` §3.4; `rendering-materials-geometry.md` §1.1, its `dust` and `mud`): the dust its ground raises settles on it, and the mud in its own tyres is
//! thrown at it.
//!
//! - **Dust** comes down on what looks up, as fast as it falls ([`kn_dust::cloud::Grain::falls`]) out of the air as dusty as it is there ([`crate::Dust::at`]). An upright side gets none: grains so fine turn
//!   aside with the air that goes round it (a plate 1.5 m wide at 10 m/s, their Stokes number under a hundredth).
//! - **Mud** that a wheel throws out ([`kn_tyre`]'s `Mud`) leaves the tread all round it, where it stands, along the tread's own way. What a panel is in the way of stays on it: clay sticky enough to be carried is
//!   sticky enough to stay. The rest falls to the ground.
//! - **Water** washes it: rain on what looks up ([`Grime::wet`]).
//!
//! The mud on a panel is a film's worth: it is looked at and rusts what is under it, and is weighed neither on the machine nor against the ground.

use kn_corrosion::{Grime, Water};
use kn_dust::cloud::Grain;
use kn_math::{DVec3, det};
use kn_physics::Pose;
use kn_units::{Kilograms, KilogramsPerCubicMeter, KilogramsPerSquareMeter, Meters, MetersPerSecond, Seconds};

/// How many places round a tread its mud is followed from, and across it.
const ROUND: u32 = 96;
const ACROSS: u32 = 3;

/// A flat piece of a machine's outside.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Panel {
    /// Its middle in the machine's axes, its `y` out of it.
    pub at: Pose,
    /// Its size along its own `x` and `z`.
    pub size: [Meters; 2],
    /// What lies on it.
    pub grime: Grime,
}

impl Panel {
    /// A clean one.
    #[must_use]
    pub fn new(at: Pose, size: [Meters; 2]) -> Self {
        Self { at, size, grime: Grime::default() }
    }

    /// How far along `way` (a unit vector) from `from` something meets its face, m; none that misses it or comes from behind.
    fn meets(&self, from: DVec3, way: DVec3) -> Option<f64> {
        let out = self.at.rotation * DVec3::Y;
        let closes = -way.dot(out);
        let far = (from - self.at.position).dot(out);
        if closes <= 1e-9 || far < 0.0 {
            return None;
        }
        let along = far / closes;
        let hit = self.at.inverse().transform_point(from + way * along);
        let [x, z] = self.size;
        (hit.x.abs() <= 0.5 * x.value() && hit.z.abs() <= 0.5 * z.value()).then_some(along)
    }
}

/// A wheel that throws its mud, in the machine's axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Throws {
    /// Its middle and the way its axle points: its spin about it is a positive one.
    pub hub: DVec3,
    /// Its axle.
    pub axle: DVec3,
    /// Its radius and its tread's width.
    pub radius: Meters,
    /// Its tread's width.
    pub width: Meters,
    /// The mud that leaves it.
    pub mud: Kilograms,
}

/// The outside of a machine, as dirty as it is.
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Dirt {
    /// Its panels.
    pub panels: Vec<Panel>,
}

impl Dirt {
    /// Clean, of `panels`.
    #[must_use]
    pub const fn new(panels: Vec<Panel>) -> Self {
        Self { panels }
    }

    /// `dt` in air as dusty as `dust` says, the machine at `machine`.
    pub fn settles(&mut self, machine: &Pose, dust: impl Fn(DVec3) -> KilogramsPerCubicMeter, dt: Seconds) {
        for panel in &mut self.panels {
            let stands = machine.compose(&panel.at);
            let up = (stands.rotation * DVec3::Y).y;
            if up > 0.0 {
                let falls = dust(stands.position).value() * Grain::DUST.falls.value() * up * dt.value();
                panel.grime.settle(KilogramsPerSquareMeter::new(falls), KilogramsPerSquareMeter::new(0.0));
            }
        }
    }

    /// `dt` of rain on it.
    pub fn rained_on(&mut self, machine: &Pose, rain: MetersPerSecond, dt: Seconds) {
        for panel in &mut self.panels {
            let up = (machine.compose(&panel.at).rotation * DVec3::Y).y;
            if up > 0.0 && rain.value() > 0.0 {
                let amount = KilogramsPerSquareMeter::new(1e3 * rain.value() * up * dt.value());
                panel.grime.wet(&Water { amount, salt: 0.0, silt: 0.0 });
            }
        }
    }

    /// A wheel throws its mud: what each panel stands in the way of stays on it. Returns how much has.
    pub fn flung(&mut self, wheel: &Throws) -> Kilograms {
        let (radius, axle) = (wheel.radius.value(), wheel.axle.normalize_or(DVec3::Z));
        let first = axle.any_orthonormal_vector();
        let second = axle.cross(first);
        let each = wheel.mud.value() / f64::from(ROUND * ACROSS);
        let mut stays = 0.0;
        for (n, k) in (0..ROUND).flat_map(|n| (0..ACROSS).map(move |k| (n, k))) {
            let (sin, cos) = det::sin_cos(core::f64::consts::TAU * (f64::from(n) + 0.5) / f64::from(ROUND));
            let out = first * cos + second * sin;
            let beside = (f64::from(k) + 0.5) / f64::from(ACROSS) - 0.5;
            let from = wheel.hub + out * radius + axle * (beside * wheel.width.value());
            // Spinning about its axle, its rim goes `axle × out`.
            let way = axle.cross(out);
            let nearest = self
                .panels
                .iter_mut()
                .filter_map(|p| p.meets(from, way).map(|far| (far, p)))
                .min_by(|a, b| a.0.total_cmp(&b.0));
            if let Some((_, panel)) = nearest {
                let [x, z] = panel.size;
                panel.grime.muddied(KilogramsPerSquareMeter::new(each / (x.value() * z.value())));
                stays += each;
            }
        }
        Kilograms::new(stays)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_math::DQuat;

    fn m(x: f64) -> Meters {
        Meters::new(x)
    }

    /// Flat on its back in air with a gram of dust a cubic metre for a hundred seconds a roof gets `1e-3 × 0.0115 × 100` kg/m², a door none, and a bonnet at 30° its share; rain takes it off again.
    #[test]
    fn dust_comes_down_on_what_looks_up() {
        let level = Pose::at(DVec3::Y);
        let tilted = |angle: f64| Pose::new(DVec3::Y, DQuat::from_rotation_x(angle));
        let size = [m(1.0), m(1.0)];
        let half = core::f64::consts::FRAC_PI_2;
        let mut dirt = Dirt::new([level, tilted(half), tilted(half / 3.0)].map(|at| Panel::new(at, size)).to_vec());
        let machine = Pose::at(DVec3::new(5.0, 0.0, 0.0));
        dirt.settles(&machine, |_| KilogramsPerCubicMeter::new(1e-3), Seconds::new(100.0));
        let on = |d: &Dirt, n: usize| d.panels[n].grime.layers()[0].value();
        assert!((on(&dirt, 0) / 1.15e-3 - 1.0).abs() < 1e-9 && on(&dirt, 1) < 1e-12);
        assert!((on(&dirt, 2) / on(&dirt, 0) - libm::cos(half / 3.0)).abs() < 1e-9);
        dirt.rained_on(&machine, MetersPerSecond::new(2e-3 / 3.6e3), Seconds::new(3.6e3));
        assert!(on(&dirt, 0) < 0.4 * 1.15e-3, "{}", on(&dirt, 0));
    }

    /// A flap 0.7 m behind the hub of a wheel of 0.4 m that rolls forward, hanging from its hub's height down to 0.2 m under it, stops what leaves the tread between the two places its edges are seen from along the tread: by hand,
    /// towards a point `(−d, y)` it leaves at `atan(d / −y) − acos(r / √(d² + y²))` past the wheel's foot. The same flap as far before it and as much over its hub gets as much off the top.
    #[test]
    fn a_flap_stops_what_is_thrown_at_it() {
        let (r, d) = (0.4, 0.7);
        let half = core::f64::consts::FRAC_PI_2;
        // Its face looks to the wheel, its own `z` across.
        let flap = |x: f64, y: f64| {
            let turn = DQuat::from_rotation_z(half * x.signum());
            Panel::new(Pose::new(DVec3::new(x, y, 0.0), turn), [m(0.2), m(0.6)])
        };
        let mut dirt = Dirt::new(vec![flap(-d, -0.1), flap(d, 0.1)]);
        // Rolling towards +x it turns about −z.
        let mud = Kilograms::new(3.0);
        let wheel = Throws { hub: DVec3::ZERO, axle: DVec3::NEG_Z, radius: m(r), width: m(0.2), mud };
        let stays = dirt.flung(&wheel).value();
        let leaves = |y: f64| libm::atan2(d, -y) - libm::acos(r / libm::hypot(d, y));
        let hand = 3.0 * (leaves(0.0) - leaves(-0.2)) / core::f64::consts::TAU;
        let on = |n: usize| dirt.panels[n].grime.layers()[1].value() * 0.2 * 0.6;
        assert!((on(0) / hand - 1.0).abs() < 0.15 && (on(0) - on(1)).abs() < 0.04, "{} kg, {hand} by hand", on(0));
        assert!((on(0) + on(1) - stays).abs() < 1e-9);
    }

    /// The nearer of two panels in a row takes it all, and none lands on the back of one.
    #[test]
    fn one_shields_the_next() {
        let down = DQuat::from_rotation_x(core::f64::consts::PI);
        let over = |y: f64, turn: DQuat| Panel::new(Pose::new(DVec3::Y * y, turn), [m(4.0), m(1.0)]);
        let mut dirt = Dirt::new(vec![over(0.6, down), over(0.9, down), over(0.5, DQuat::IDENTITY)]);
        let wheel =
            Throws { hub: DVec3::ZERO, axle: DVec3::NEG_Z, radius: m(0.4), width: m(0.2), mud: Kilograms::new(1.0) };
        dirt.flung(&wheel);
        let on = |n: usize| dirt.panels[n].grime.layers()[1].value();
        assert!(on(0) > 0.0 && on(1) == 0.0 && on(2) == 0.0);
    }
}
