//! The ship's two rudders (`air-water-hydro.md` §5.2): each a balanced blade behind an inner screw, in that screw's slipstream, on the
//! lifting-line strips of `kn-aero-surface` in water, turned by a steering gear.
//!
//! - **Area:** 1 % of the length times the draught, more for a beamy ship: `T L / 100 (1 + 25 (B / L)²)` (DNV's rule for the
//!   least rudder area) is 9.9 m² on 120 m by 20 m drawing 4.9 m, 4.95 m² a blade.
//! - **The gear** turns them from 35° one side to 30° the other in 28 s, SOLAS's least (chapter II-1, regulation 29.3.2).
//! - **The helm** is a proportional and derivative autopilot on the heading, its gains estimates.

use kn_aero_surface::{Section, Shape, Wing};
use kn_couple_air_water::{AeroBody, Jet, Medium, Mounted};
use kn_math::{DQuat, DVec3, det};
use kn_physics::{BodyId, World};
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, Radians};

use super::super::boat::{SEA, water};

/// A blade's height and chord, m.
const BLADE: (f64, f64) = (2.6, 1.9);
/// Hard over, rad, and the gear's speed, rad/s.
const HARD: f64 = 0.610_865;
const GEAR: f64 = 65.0 * core::f64::consts::PI / 180.0 / 28.0;
/// The helm's gains: rudder per radian off course, and per radian a second of swing.
const HELM: [f64; 2] = [1.5, 20.0];
/// Sound's speed in the sea, m/s.
const SOUND: f64 = 1_500.0;

/// The ship's rudders.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Rudders {
    blades: AeroBody,
    /// Their angle, rad: positive turns the ship's head to port.
    angle: f64,
}

impl Rudders {
    /// Two blades on `ship`, their stocks at `stocks` in its own axes.
    #[must_use]
    pub fn new(ship: BodyId, stocks: [DVec3; 2]) -> Self {
        let (span, chord) = BLADE;
        let section = Section {
            lift_slope: 2.0 * core::f64::consts::PI,
            zero_lift: Radians::new(0.0),
            lift_max: 1.3,
            lift_min: -1.3,
            drag_min: 0.008,
            drag_lift: 0.01,
            moment: 0.0,
            thickness: 0.18,
            aspect: span / chord,
        };
        let wing = Wing::rectangular(Meters::new(span), Meters::new(chord), 8, section);
        let wings = stocks.map(|origin| Mounted { wing: wing.clone(), origin, turn: turned(0.0) }).to_vec();
        Self { blades: AeroBody::new(ship, Shape::default(), wings), angle: 0.0 }
    }

    /// Their angle, rad.
    #[must_use]
    pub const fn angle(&self) -> f64 {
        self.angle
    }

    /// Their force on the ship, its own axes, N, at the last step.
    #[must_use]
    pub fn force(&self) -> DVec3 {
        self.blades.last().force
    }

    /// Steers for `dt` seconds with the ship's head `off` rad to starboard of its course and swinging to port at `swing` rad/s, and puts
    /// the water's force on them for the coming step: water moving at `orbit` with the screws' `jets` in it.
    pub fn steer(&mut self, world: &mut World, (off, swing): (f64, f64), (orbit, jets): (DVec3, &[Jet]), dt: f64) {
        let wanted = det::clamp(HELM[0] * off - HELM[1] * swing, -HARD, HARD);
        self.angle += det::clamp(wanted - self.angle, -GEAR * dt, GEAR * dt);
        for blade in &mut self.blades.wings {
            blade.turn = turned(self.angle);
        }
        let sea = Medium {
            wind: orbit,
            density: KilogramsPerCubicMeter::new(SEA),
            viscosity: water().viscosity,
            sound: MetersPerSecond::new(SOUND),
        };
        let _ = self.blades.load_in(world, &sea, jets);
    }
}

/// A blade's axes in the ship's at `angle`: the water comes at it along its own x, from ahead.
fn turned(angle: f64) -> DQuat {
    DQuat::from_rotation_y(core::f64::consts::PI - angle)
}
