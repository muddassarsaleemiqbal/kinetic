//! The screw stand (`air-water.md` §8.2, bench 4): one Wageningen B-series screw ([`kn_hydro::BSeries`]) in a stream,
//! run clean, run fast and shallow until it cavitates, and raised until it draws air, with a rudder in its wash
//! ([`kn_hydro::propeller::slipstream()`]), read as a thin all-moving wing ([`kn_aero_surface::Wing`]) in water.

use kn_aero_surface::{Section, Wing};
use kn_hydro::propeller::slipstream;
use kn_hydro::{BSeries, Immersion, Loads};
use kn_math::{DQuat, DVec3, det};
use kn_physics::Pose;
use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, Pascals, Radians, RadiansPerSecond,
};

use super::boat::{GRAVITY, SEA};

/// The screw: 0.6 m across, three blades, square pitch.
const SCREW: BSeries = BSeries { diameter: Meters::new(0.6), pitch_ratio: 1.0, area_ratio: 0.55, blades: 3 };
/// The rudder's span and chord, m, its angle to the shaft, rad (20°), and how far behind the screw it stands, m.
const RUDDER: (f64, f64, f64, f64) = (0.8, 0.4, 0.349_065_85, 0.6);
/// Sound's speed in sea water, m/s.
const SOUND: f64 = 1_500.0;

/// How the screw is run.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Running {
    /// Two metres down at 12 rev/s in a 4 m/s stream: clean.
    #[default]
    Clean,
    /// Half a metre down at 32 rev/s in the same stream: past Burrill's limit.
    Cavitating,
    /// Its shaft raised to 0.1 m under the surface at 12 rev/s: part of the disc draws air.
    Ventilating,
    /// Clean again at 12 rev/s in still water, as a boat with no way on turns in its own wash.
    Bollard,
    /// Turned astern at 12 rev/s in the same stream, as a ship is stopped in a hurry.
    Stopping,
    /// Held still in the stream, as a sailing boat drags its screw.
    Held,
}

impl Running {
    /// The next way to run it.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Clean => Self::Cavitating,
            Self::Cavitating => Self::Ventilating,
            Self::Ventilating => Self::Bollard,
            Self::Bollard => Self::Stopping,
            Self::Stopping => Self::Held,
            Self::Held => Self::Clean,
        }
    }

    /// The shaft's depth, m, its speed, rev/s (negative astern), and the stream's, m/s.
    #[must_use]
    pub const fn setting(self) -> (f64, f64, f64) {
        match self {
            Self::Clean => (2.0, 12.0, 4.0),
            Self::Cavitating => (0.5, 32.0, 4.0),
            Self::Ventilating => (0.1, 12.0, 4.0),
            Self::Bollard => (2.0, 12.0, 0.0),
            Self::Stopping => (2.0, -12.0, 4.0),
            Self::Held => (2.0, 0.0, 4.0),
        }
    }
}

/// What the stand reads.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Dynamometer {
    /// The screw's thrust, torque, advance ratio, cavitation and what they left.
    pub loads: Loads,
    /// The open-water efficiency at its advance ratio; none where it does not push the way the ship goes.
    pub efficiency: f64,
    /// The water's speed in the screw's wash, m/s.
    pub wash: f64,
    /// The rudder's side force, N, and what it would be in the stream with the screw stopped.
    pub rudder: [f64; 2],
}

/// The stand.
#[derive(Clone, Copy, Debug, Default)]
pub struct ScrewStand {
    /// How the screw is run.
    pub running: Running,
    turned: f64,
}

impl ScrewStand {
    /// The next way to run it.
    pub const fn act(&mut self) {
        self.running = self.running.next();
    }

    /// One 60 fps frame of turning.
    pub fn frame(&mut self) {
        let (_, revs, _) = self.running.setting();
        self.turned = (self.turned + revs / 60.0).rem_euclid(1.0);
    }

    /// What it reads.
    #[must_use]
    pub fn reading(&self) -> Dynamometer {
        let (depth, revs, stream) = self.running.setting();
        let density = KilogramsPerCubicMeter::new(SEA);
        let immersion = Immersion {
            depth: Meters::new(depth),
            atmosphere: Pascals::new(101_325.0),
            vapour: Pascals::new(1_705.0),
            gravity: MetersPerSecondSquared::new(GRAVITY),
        };
        let shaft = RadiansPerSecond::new(core::f64::consts::TAU * revs);
        let inflow = MetersPerSecond::new(stream);
        let loads = SCREW.loads(density, shaft, inflow, &immersion);
        let jet = slipstream(loads.thrust, inflow, SCREW.diameter, density);
        let (wash, radius) = (jet.speed.value(), jet.radius.value());
        Dynamometer {
            loads,
            efficiency: if revs > 0.0 { SCREW.efficiency(loads.advance) } else { 0.0 },
            wash,
            rudder: [side_force((wash, radius), stream), side_force((stream, 0.0), stream)],
        }
    }

    /// The hub, the blades and the rudder as boxes (size, m, and place), the surface at `y` = 0.
    #[must_use]
    pub fn parts(&self) -> Vec<(DVec3, Pose)> {
        let (depth, ..) = self.running.setting();
        let hub = DVec3::Y * -depth;
        let radius = SCREW.diameter.value() / 2.0;
        let mut out = vec![(DVec3::new(0.5, 0.12, 0.12), Pose::at(hub + DVec3::X * 0.2))];
        for b in 0..SCREW.blades {
            let around = core::f64::consts::TAU * (self.turned + f64::from(b) / f64::from(SCREW.blades));
            // A blade out along its own y, its chord turned to the pitch at 0.7 of the radius.
            let pitch = det::atan(SCREW.pitch_ratio / (0.7 * core::f64::consts::PI));
            let turn = DQuat::from_rotation_x(around) * DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2 - pitch);
            let blade = DVec3::new(0.6 * radius, 0.85 * radius, 0.02);
            let out_along = DQuat::from_rotation_x(around) * (DVec3::Y * (0.55 * radius));
            out.push((blade, Pose::new(hub + out_along, turn)));
        }
        let (span, chord, angle, behind) = RUDDER;
        let turn = DQuat::from_rotation_y(angle);
        out.push((DVec3::new(chord, span, 0.05), Pose::new(hub - DVec3::X * (behind + 0.5 * chord), turn)));
        out
    }
}

/// The rudder's force across the shaft, N, the `(speed, radius)` of the wash around the shaft's line and the `stream`
/// outside it, m/s.
fn side_force((wash, radius): (f64, f64), stream: f64) -> f64 {
    let (span, chord, angle, _) = RUDDER;
    let section = Section {
        lift_slope: 2.0 * core::f64::consts::PI,
        zero_lift: Radians::new(0.0),
        lift_max: 1.3,
        lift_min: -1.3,
        drag_min: 0.008,
        drag_lift: 0.01,
        moment: 0.0,
        thickness: 0.15,
        aspect: span / chord,
    };
    let rudder = Wing::rectangular(Meters::new(span), Meters::new(chord), 16, section);
    let (sin, cos) = (det::sin(angle), det::cos(angle));
    // The rudder's own axes: x with the water, y along its span, z its lift.
    let water: Vec<DVec3> = rudder
        .control_points()
        .map(|p| DVec3::new(cos, 0.0, sin) * if p.y.abs() <= radius { wash } else { stream })
        .collect();
    let mut rudder = rudder;
    let force = rudder.solve(&water, KilogramsPerCubicMeter::new(SEA), MetersPerSecond::new(SOUND)).force;
    force.z * cos - force.x * sin
}

#[cfg(test)]
mod tests {
    use super::{Running, ScrewStand};

    /// Cavitation and air each cut the thrust the polynomials give; with no stream only the wash works the rudder.
    #[test]
    fn cavitation_and_air_cut_the_thrust_and_the_wash_works_the_rudder() {
        let read = |running| ScrewStand { running, ..ScrewStand::default() }.reading();
        let clean = read(Running::Clean);
        assert!((clean.loads.kept - 1.0).abs() < 1e-12 && clean.efficiency > 0.5, "{clean:?}");
        let cavitating = read(Running::Cavitating);
        assert!(cavitating.loads.cavitation > 10.0 && cavitating.loads.kept < 0.8, "{cavitating:?}");
        let airy = read(Running::Ventilating);
        assert!(airy.loads.kept < 0.9 && airy.loads.thrust < clean.loads.thrust, "{airy:?}");
        let still = read(Running::Bollard);
        let [washed, stopped] = still.rudder;
        assert!(washed > 500.0 && stopped.abs() < 1e-9, "{still:?}");
        // Turned astern it brakes harder than held still, and against the engine that turns it back; the stream turns
        // the one held still ahead.
        let (stopping, held) = (read(Running::Stopping), read(Running::Held));
        assert!(
            stopping.loads.thrust < held.loads.thrust && held.loads.thrust.value() < -500.0,
            "{stopping:?} {held:?}"
        );
        assert!(stopping.loads.torque.value() < 0.0 && held.loads.torque.value() < 0.0, "{stopping:?} {held:?}");
    }
}
