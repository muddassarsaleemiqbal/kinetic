//! The screw stand (`air-water.md` §8.2, bench 4): one Wageningen B-series screw ([`kn_hydro::BSeries`]) in a stream,
//! run clean, run fast and shallow until it cavitates, and raised until it draws air, with a rudder in its wash
//! ([`kn_hydro::propeller::slipstream()`]), read as a thin all-moving wing ([`kn_aero_surface::Wing`]) in water. A helmsman holds the rudder by a wheel and
//! cables, and feels its stock's torque at the rim; going astern the water takes it out of his hands. Run fast and shallow the stand's hours pass
//! quickly, and the blades are eaten ([`Pitting`]).

use kn_aero_surface::{Section, Wing};
use kn_hydro::propeller::slipstream;
use kn_hydro::{BSeries, Immersion, Loads, Pitting};
use kn_math::{DQuat, DVec3, det};
use kn_physics::Pose;
use kn_units::{
    KilogramsPerCubicMeter, Meters, MetersPerSecond, MetersPerSecondSquared, PascalSeconds, Pascals, Radians,
    RadiansPerSecond, Seconds,
};

use super::boat::{GRAVITY, SEA, VISCOSITY};
use super::steering::stock_torque;

/// The screw: 0.6 m across, three blades, square pitch.
const SCREW: BSeries = BSeries { diameter: Meters::new(0.6), pitch_ratio: 1.0, area_ratio: 0.55, blades: 3 };
/// The rudder's span and chord, m, its angle to the shaft, rad (20°), and how far behind the screw it stands, m.
const RUDDER: (f64, f64, f64, f64) = (0.8, 0.4, 0.349_065_85, 0.6);
/// The wheel: its rim's radius, m, its turns from stop to stop, the share of a pull its cables bring through, and the most its helmsman holds at the rim, N.
const WHEEL: (f64, f64, f64, f64) = (0.2, 3.5, 0.75, 120.0);
/// The rudder's stops, rad (35°), and how fast it goes over to them when the wheel is torn from his hands, rad/s.
const STOPS: f64 = 0.610_865;
const FLIES: f64 = 1.5;
/// The hours of running that a second on the stand stands for where the screw cavitates.
const HOURS: f64 = 5.0;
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
    /// Turned astern at 14 rev/s, the boat going astern at 6 m/s: the stream meets the rudder's after edge.
    Backing,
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
            Self::Held => Self::Backing,
            Self::Backing => Self::Clean,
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
            Self::Backing => (2.0, -14.0, -6.0),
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
    /// The torque on its stock, N·m, towards a greater angle, and what that pulls at the wheel's rim, N.
    pub helm: [f64; 2],
}

/// The stand.
#[derive(Clone, Copy, Debug)]
pub struct ScrewStand {
    /// How the screw is run.
    pub running: Running,
    turned: f64,
    /// The rudder's angle, rad.
    pub angle: f64,
    /// What cavitation has eaten of the blades, and in how many hours.
    pub pitting: Pitting,
    /// See `pitting`.
    pub hours: f64,
}

impl Default for ScrewStand {
    fn default() -> Self {
        let (_, _, angle, _) = RUDDER;
        Self { running: Running::default(), turned: 0.0, angle, pitting: Pitting::default(), hours: 0.0 }
    }
}

impl ScrewStand {
    /// The next way to run it.
    pub const fn act(&mut self) {
        self.running = self.running.next();
        (_, _, self.angle, _) = RUDDER;
    }

    /// One 60 fps frame of turning.
    pub fn frame(&mut self) {
        let (_, revs, stream) = self.running.setting();
        self.turned = (self.turned + revs / 60.0).rem_euclid(1.0);
        let r = self.reading();
        let [torque, pull] = r.helm;
        let (.., holds) = WHEEL;
        if pull.abs() > holds {
            self.angle = det::clamp(self.angle + torque.signum() * FLIES / 60.0, -STOPS, STOPS);
        }
        if self.running == Running::Cavitating {
            let around = 0.7 * core::f64::consts::PI * revs * SCREW.diameter.value();
            self.pitting.wear(&r.loads, MetersPerSecond::new(det::hypot(around, stream)), Seconds::new(60.0 * HOURS));
            self.hours += HOURS / 60.0;
        }
    }

    /// Whether the blades are eaten through.
    #[must_use]
    pub fn is_eaten_through(&self) -> bool {
        self.pitting.is_through(&SCREW)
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
        let loads = self.pitting.roughens(&SCREW, loads, (revs, SEA));
        let jet = slipstream(loads.thrust, inflow, SCREW.diameter, density);
        // Going astern the rudder stands ahead of the screw, in water it has not touched.
        let (wash, radius) = if stream < 0.0 { (stream, 0.0) } else { (jet.speed.value(), jet.radius.value()) };
        let (washed, torque) = rudder((wash, radius), stream, self.angle);
        let (bare, _) = rudder((stream, 0.0), stream, self.angle);
        let (rim, turns, brings, _) = WHEEL;
        let geared = turns * core::f64::consts::PI / STOPS;
        Dynamometer {
            loads,
            efficiency: if revs > 0.0 {
                inflow.value() * loads.thrust.value() / (shaft.value() * loads.torque.value())
            } else {
                0.0
            },
            wash,
            rudder: [washed, bare],
            helm: [torque, torque * brings / (geared * rim)],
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
        let (span, chord, _, behind) = RUDDER;
        let turn = DQuat::from_rotation_y(self.angle);
        out.push((DVec3::new(chord, span, 0.05), Pose::new(hub - DVec3::X * (behind + 0.5 * chord), turn)));
        out
    }
}

/// The rudder's force across the shaft, N, and the torque on its stock towards a greater angle, N·m, at `angle`, rad, the `(speed, radius)` of the wash around the shaft's line and the `stream`
/// outside it, m/s.
fn rudder((wash, radius): (f64, f64), stream: f64, angle: f64) -> (f64, f64) {
    let (span, chord, ..) = RUDDER;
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
        reynolds: 3.0e6,
    };
    let mut rudder = Wing::rectangular(Meters::new(span), Meters::new(chord), 16, section);
    rudder.meets(PascalSeconds::new(VISCOSITY));
    let (sin, cos) = (det::sin(angle), det::cos(angle));
    // The rudder's own axes: x with the water, y along its span, z its lift.
    let water: Vec<DVec3> = rudder
        .control_points()
        .map(|p| DVec3::new(cos, 0.0, sin) * if p.y.abs() <= radius { wash } else { stream })
        .collect();
    // A greater angle here turns the blade about its own y, the other way from a boat's.
    let load = rudder.solve(&water, KilogramsPerCubicMeter::new(SEA), MetersPerSecond::new(SOUND));
    (load.force.z * cos - load.force.x * sin, -stock_torque(&load, chord))
}

#[cfg(test)]
mod tests {
    use super::{Running, STOPS, ScrewStand};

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
    /// The water at 20° turns the blade back amidships, gently; astern it turns it over, too hard to hold. An overloaded screw's blades are eaten.
    #[test]
    fn the_wheel_is_torn_away_astern_and_a_hard_run_screw_is_eaten() {
        let mut s = ScrewStand::default();
        let run = |s: &mut ScrewStand, seconds: u32| (0..60 * seconds).for_each(|_| s.frame());
        run(&mut s, 2);
        let ahead = s.reading();
        println!("{ahead:?}");
        assert!(ahead.helm[1] < 0.0 && ahead.helm[1] > -100.0 && s.angle < STOPS && s.pitting.depth().value() == 0.0);
        s.act();
        let new = s.reading();
        run(&mut s, 20);
        let old = s.reading();
        println!("{} h, {} mm: {new:?} {old:?}", s.hours, 1e3 * s.pitting.depth().value());
        assert!(s.pitting.depth().value() > 1e-4 && old.efficiency < 0.97 * new.efficiency);
        while s.running != Running::Backing {
            s.act();
        }
        let first = s.reading();
        run(&mut s, 1);
        println!("{first:?} {:?}", s.reading());
        assert!(first.helm[1] > 120.0 && s.angle == STOPS);
    }
}
