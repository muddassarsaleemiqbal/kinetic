//! A screw in a nozzle: the Ka4-70 in Wageningen's nozzle No. 19A ([`super::nozzle`]), its thrust the blades' and the
//! nozzle's together. At bollard the nozzle, drawing water in round its lip, gives half of it: a tug or a trawler pulls a quarter to a
//! third more on the same shaft. With way on the nozzle turns to drag, and past about ten knots an open screw does better.
//!
//! Its blades cavitate by their own share of the thrust, and near the surface it loses thrust as an open screw does, its torque by
//! the power 0.8 ([`super::ventilation`]).

use kn_math::det;
use kn_units::{KilogramsPerCubicMeter, Meters, MetersPerSecond, NewtonMeters, Newtons, RadiansPerSecond};

use super::cavitation::{Immersion, back_cavitation, cavitation_number, thrust_kept};
use super::nozzle::{PITCHED, PITCHES, Series};
use super::quadrant::between;
use super::series::{Loads, advance};
use super::ventilation::{Working, kept_near};

/// Its blades' expanded area over its disc's.
const AREA: f64 = 0.7;
/// The power of the thrust it keeps near the surface that its torque keeps.
const DUCTED: f64 = 0.8;

/// A Ka4-70 screw in a nozzle 19A.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Ducted {
    /// The screw's diameter.
    pub diameter: Meters,
    /// Its pitch over its diameter, 0.6 to 1.4.
    pub pitch_ratio: f64,
}

impl Ducted {
    /// The whole thrust, the nozzle's part of it and the torque, each over `½ ρ (V_A² + (0.7 π n D)²) (π/4) D²` (the torque over that
    /// times `D`), at the advance angle of cosine `c` and sine `s`.
    fn star(&self, (c, s): (f64, f64)) -> [f64; 3] {
        let Some((low, high, share)) = between(&PITCHES, &PITCHED, self.pitch_ratio) else { return [0.0; 3] };
        let read = |series: &Series| {
            let mut turn = (1.0, 0.0);
            let mut sum = [0.0; 3];
            for [at, bt, an, bn, aq, bq] in series {
                sum[0] += at * turn.0 + bt * turn.1;
                sum[1] += an * turn.0 + bn * turn.1;
                sum[2] += 0.1 * (aq * turn.0 + bq * turn.1);
                turn = (turn.0 * c - turn.1 * s, turn.1 * c + turn.0 * s);
            }
            sum
        };
        let (a, b) = (read(low), read(high));
        [a[0] + (b[0] - a[0]) * share, a[1] + (b[1] - a[1]) * share, a[2] + (b[2] - a[2]) * share]
    }

    /// Its whole thrust and torque in water of `density` with the shaft turning at `shaft` and the water arriving at `inflow` along
    /// the shaft (positive from ahead), its hub at `immersion`; and the nozzle's part of the thrust.
    #[must_use]
    pub fn loads(
        &self,
        density: KilogramsPerCubicMeter,
        shaft: RadiansPerSecond,
        inflow: MetersPerSecond,
        immersion: &Immersion,
    ) -> (Loads, Newtons) {
        let (n, d, va) = (shaft.value() / core::f64::consts::TAU, self.diameter.value(), inflow.value());
        let tip = 0.7 * core::f64::consts::PI * n * d;
        let speed2 = va * va + tip * tip;
        let dynamic = 0.5 * density.value() * speed2;
        if d <= 0.0 || dynamic < 1e-12 {
            let none = Loads {
                thrust: Newtons::new(0.0),
                torque: NewtonMeters::new(0.0),
                advance: 0.0,
                cavitation: 0.0,
                kept: 1.0,
            };
            return (none, Newtons::new(0.0));
        }
        let speed = det::sqrt(speed2);
        let [whole, nozzle, torque] = self.star((tip / speed, va / speed));
        let disc = core::f64::consts::FRAC_PI_4 * d * d;
        let blades = whole - nozzle;
        let loading = blades.abs() / (AREA * (1.067 - 0.229 * self.pitch_ratio));
        let cavitation = back_cavitation(cavitation_number(density, immersion, inflow, shaft, self.diameter), loading);
        let solid = thrust_kept(cavitation);
        let advance = advance(n * d, va);
        let near = kept_near(
            &Working {
                depth: immersion.depth,
                diameter: self.diameter,
                area_ratio: AREA,
                advance,
                thrust: blades.abs() * dynamic * disc / det::max(density.value() * n * n * d * d * d * d, 1e-9),
                speed2,
            },
            immersion.gravity,
        );
        let kept = near * solid;
        let loads = Loads {
            thrust: Newtons::new(whole * dynamic * disc * kept),
            torque: NewtonMeters::new(torque * dynamic * disc * d * solid * det::pow(near, DUCTED)),
            advance,
            cavitation,
            kept,
        };
        (loads, Newtons::new(nozzle * dynamic * disc * kept))
    }
}
