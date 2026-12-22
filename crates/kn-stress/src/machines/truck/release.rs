//! What stands between the truck driver's foot and the clutch: plain oil, or a heavier cover with an air servo ([`AirServo`]) on the truck's air.

use kn_couple_machines::DryClutchSpec;
use kn_drivetrain::clutch::{AirServo, Cover, Cushion, ServoSpec};
use kn_units::{Meters, Newtons, Pascals, Seconds, SquareMeters};

/// The pedal's stroke down to its floor, m, and the most a leg gives it, N.
const STROKE: f64 = 0.150;
const LEG: f64 = 450.0;
/// The truck's air as its compressor keeps it, bar.
const AIR: f64 = 8.0;

/// The clutch's release.
#[derive(Clone, Copy, Debug)]
pub(super) struct ClutchRelease {
    servo: Option<AirServo>,
    /// The truck's air for it, bar over the atmosphere.
    pub(super) air: f64,
    /// The foot's push on the pedal, N.
    foot: f64,
}

/// `light` with two of its springs one on the other and a cushion as much stiffer: twice the clamp, and twice the push.
pub(super) fn heavy(light: DryClutchSpec) -> DryClutchSpec {
    let mut spec = light;
    let spring = spec.cover.spring;
    spec.cover.spring.modulus = Pascals::new(2.0 * spring.modulus.value());
    let c = spec.cover.cushion;
    spec.cover.cushion = Cushion { load: Newtons::new(2.0 * c.load.value()), ..c };
    spec
}

impl ClutchRelease {
    pub(super) const fn new() -> Self {
        Self { servo: None, air: AIR, foot: 0.0 }
    }

    /// Fits the servo that a heavy cover needs, or takes it off again.
    pub(super) fn fit(&mut self, heavy: bool) {
        // Its pedal comes to the floor as this clutch's bearing comes to its own.
        let spec = ServoSpec { oil: SquareMeters::new(4.2e-4), master: SquareMeters::new(3.8e-4), ..ServoSpec::TRUCK };
        self.servo = heavy.then(|| AirServo::new(spec, Newtons::new(LEG)));
    }

    /// Whether it has a servo.
    pub(super) const fn helped(&self) -> bool {
        self.servo.is_some()
    }

    /// Bleeds its air away, or fills its tank again; says whether it has air.
    pub(super) fn bleed(&mut self) -> bool {
        self.air = if self.air > 1.0 { 0.0 } else { AIR };
        self.air > 1.0
    }

    /// The foot's push, N, and the air behind the servo, bar.
    pub(super) fn feels(&self) -> (f64, f64) {
        (self.foot, self.servo.map_or(0.0, |s| 1e-5 * s.feels().1.value()))
    }

    /// The foot asks the bearing to `travel` of its `floor`, against `cover` on a disc `thinned`; gives where it comes to, m.
    pub(super) fn press(&mut self, travel: f64, floor: f64, cover: &Cover, thinned: Meters, dt: f64) -> f64 {
        let Some(servo) = &mut self.servo else {
            // Plain oil: what the foot does over its stroke the bearing has over its own.
            self.foot = cover.push(Meters::new(travel), thinned).value() * floor / STROKE;
            return travel;
        };
        let air = Pascals::from_bar(self.air);
        let at = servo.step(Meters::new(travel), air, |x| cover.push(x, thinned), Seconds::new(dt));
        self.foot = servo.feels().0.value();
        at.value()
    }
}
