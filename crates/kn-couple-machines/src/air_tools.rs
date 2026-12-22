//! Air at work on a shaft: an impact wrench on a nut and an air starter on an engine's ring gear (`docs/catalogue/pneumatics.md`, air
//! tools and motors). Both are a `kn_net_fluid::AirMotor` on the network with an inertia of their own here.

use kn_net_core::{Handle, Network, PortDrive, PortMotion};
use kn_net_fluid::{AirMotor, AirMotorSpec};
use kn_structure::{ImpactDrive, Nut};
use kn_units::{KilogramMetersSquared, NewtonMeters, Radians, RadiansPerSecond, Seconds, Watts};

/// The torque at which a wrench's hammer begins to strike; under it the nut spins on with it, N·m (estimate).
const ENGAGES: f64 = 10.0;

/// The line the network gives a motor's shaft: its torque at rest on it and its fall with speed.
fn line(net: &mut Network<f64>, motor: Handle<AirMotor>) -> (f64, f64) {
    match net.drive(motor) {
        Some(PortDrive::Torque { torque, damping }) => (torque.value(), damping.value()),
        _ => (0.0, 0.0),
    }
}

/// An air impact wrench: its motor runs a hammer up over a turn and the hammer strikes the socket ([`ImpactDrive`]).
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct AirWrench {
    motor: Handle<AirMotor>,
    impact: ImpactDrive,
    /// The hammer's speed and how far it has come since its last blow.
    speed: f64,
    run: f64,
    blows: u64,
    torque: f64,
}

impl AirWrench {
    /// The motor of a workshop's half-inch wrench: three quarters of a kilowatt, 8,000 r/min free (a common tool's figures).
    #[must_use]
    pub fn half_inch() -> (AirMotorSpec, ImpactDrive) {
        let motor = AirMotorSpec::of(Watts::new(750.0), RadiansPerSecond::from_rpm(4_200.0));
        // Estimates that give the 800 N·m such a wrench is sold by at 6.3 bar.
        (motor, ImpactDrive { hammer: KilogramMetersSquared::new(4.4e-4), stiffness: 2.3e4 })
    }

    /// A wrench with `motor`, already on its network, and `impact`, at rest.
    #[must_use]
    pub const fn new(motor: Handle<AirMotor>, impact: ImpactDrive) -> Self {
        Self { motor, impact, speed: 0.0, run: 0.0, blows: 0, torque: 0.0 }
    }

    /// Its motor.
    #[must_use]
    pub const fn motor(&self) -> Handle<AirMotor> {
        self.motor
    }

    /// How many blows it has struck, and the torque of the last.
    #[must_use]
    pub const fn struck(&self) -> (u64, NewtonMeters) {
        (self.blows, NewtonMeters::new(self.torque))
    }

    /// Its hammer's speed.
    #[must_use]
    pub const fn speed(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.speed)
    }

    /// Before the network's commit: moves its hammer over `dt` by the motor's line from the solve, and strikes `nut` where it comes
    /// round. Its valve's sign says whether it tightens.
    pub fn step(&mut self, net: &mut Network<f64>, nut: Option<&mut Nut>, way: f64, dt: Seconds) {
        let h = dt.value();
        let (torque, damping) = line(net, self.motor);
        let j = self.impact.hammer.value();
        let next = (j * self.speed + h * torque) / (j + h * damping);
        let mean = 0.5 * (self.speed + next);
        self.speed = if next.is_finite() { next } else { 0.0 };
        let motion = PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(mean) };
        net.set_motion(self.motor, motion);
        let Some(nut) = nut else { return };
        let on = way > 0.0;
        if nut.resists(on).value() < ENGAGES {
            // The nut runs with it.
            self.run = 0.0;
            nut.turn(Radians::new(self.speed * h));
            return;
        }
        self.run += way.signum() * self.speed * h;
        if self.run >= core::f64::consts::TAU {
            let blow = self.impact.strike(self.speed(), nut, on);
            (self.speed, self.run) = (way.signum() * blow.after.value(), 0.0);
            (self.blows, self.torque) = (self.blows + 1, blow.torque.value());
        }
    }

    /// Tells the network the speed its motor has now: before its solve.
    pub fn sense(&self, net: &mut Network<f64>) {
        net.set_motion(self.motor, PortMotion::Turning { angle: Radians::ZERO, rate: self.speed() });
    }
}

/// An air starter: an air motor behind a reduction, its pinion on the ring gear by a sprag that the engine overruns once it fires.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct AirStarter {
    motor: Handle<AirMotor>,
    /// The motor's turns for one of the crank, and its gears' efficiency.
    ratio: f64,
    efficiency: f64,
}

impl AirStarter {
    /// A starter with `motor`, already on its network, turning `ratio` times for the crank's once.
    #[must_use]
    pub const fn new(motor: Handle<AirMotor>, ratio: f64) -> Self {
        Self { motor, ratio, efficiency: 0.85 }
    }

    /// Its motor.
    #[must_use]
    pub const fn motor(&self) -> Handle<AirMotor> {
        self.motor
    }

    /// Tells the network the crank's `speed`: before its solve.
    pub fn sense(&self, net: &mut Network<f64>, speed: RadiansPerSecond) {
        let rate = RadiansPerSecond::new(self.ratio * speed.value().max(0.0));
        net.set_motion(self.motor, PortMotion::Turning { angle: Radians::ZERO, rate });
    }

    /// What it gives the crank at `speed`: a torque and its fall with the crank's speed, N·m·s/rad. Nothing once it is overrun.
    #[must_use]
    pub fn gives(&self, net: &mut Network<f64>, speed: RadiansPerSecond) -> (NewtonMeters, f64) {
        let (torque, damping) = line(net, self.motor);
        let by = self.ratio * self.efficiency;
        let at = torque - damping * self.ratio * speed.value().max(0.0);
        if at <= 0.0 { (NewtonMeters::ZERO, 0.0) } else { (NewtonMeters::new(by * torque), by * self.ratio * damping) }
    }
}
