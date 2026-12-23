//! One of the workshop bay's stands (`damage-wear.md` §8.2, bench 4; `damage-wear-wear-faults.md` §5): a 12 V blower on four metres of 1 mm²
//! wire in a loom, behind whatever somebody has put in its fuse holder.
//!
//! The blower draws some 8 A, and 26 when a rag has stopped its wheel. The right fuse, 10 A, opens in half a second. A 30 A one from another
//! slot holds that for as long as it likes: the wire passes 180 °C in two minutes, its insulation is pressed out from between it and its own
//! return wire, and the short that follows opens the big fuse with the loom already spoilt. A nail opens for nothing: the first half of the
//! wire glows and the loom burns. Run at five times real time.

use kn_net::dc::{Battery, DcMotor, Fuse, Insulated, Resistor, WireSpec};
use kn_net::{Domain, Handle, Network, Node, PortDrive, PortMotion};
use kn_units::{
    Amps, Coulombs, Henries, Kelvin, Meters, Ohms, Radians, RadiansPerSecond, Seconds, SquareMeters,
    VoltSecondsPerRadian,
};

const DT: f64 = 1.0 / 240.0;
/// Steps in a frame: five times real time.
const STEPS: u32 = 20;
const WIRE: WireSpec = WireSpec { length: Meters::new(4.0), area: SquareMeters::new(1e-6) };
/// The blower's constant, V·s, its winding, Ω, its wheel's inertia, kg·m², and what the wheel takes, N·m at one rad/s squared
/// (**estimates**: 80 W at some 3,000 r/min).
const MOTOR: (f64, f64) = (0.029, 0.4);
const WHEEL: (f64, f64) = (4e-4, 2.4e-6);
/// How fast a rag brings the wheel to rest, 1/s.
const RAG: f64 = 20.0;

/// What is in the fuse holder.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Fitted {
    /// The 10 A blade it is made for.
    #[default]
    Right,
    /// A 30 A one.
    Big,
    /// A nail.
    Nail,
}

impl Fitted {
    const fn next(self) -> Self {
        match self {
            Self::Right => Self::Big,
            Self::Big => Self::Nail,
            Self::Nail => Self::Right,
        }
    }

    const fn rating(self) -> Option<f64> {
        match self {
            Self::Right => Some(10.0),
            Self::Big => Some(30.0),
            Self::Nail => None,
        }
    }
}

/// What the stand shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct LoomReading {
    /// Time, s.
    pub time: f64,
    /// What is in the holder, and whether it has blown.
    pub fitted: Fitted,
    /// Whether the fuse has blown.
    pub blown: bool,
    /// The current out of the battery and into the blower, A.
    pub amps: [f64; 2],
    /// The wire's temperature at its hottest, °C, and what is left of its insulation, 0 to 1.
    pub wire: (f64, f64),
    /// Whether it touches its return, whether its copper has melted through, and whether the loom smokes and burns.
    pub shorted: bool,
    /// Whether its copper has melted through.
    pub parted: bool,
    /// Whether the loom smokes, and whether it burns.
    pub smokes: [bool; 2],
    /// The blower's wheel, r/min, and whether it is jammed.
    pub rpm: f64,
    /// Whether the wheel is jammed.
    pub jammed: bool,
}

/// The stand.
pub(super) struct Loom {
    net: Network<f64>,
    fuse: Option<Handle<Fuse>>,
    battery: Handle<Battery>,
    wire: Handle<Insulated>,
    motor: Handle<DcMotor>,
    omega: f64,
    pub angle: f64,
    pub reading: LoomReading,
}

impl Loom {
    pub fn new(fitted: Fitted) -> Self {
        let mut net = Network::<f64>::default();
        let [post, fed, load] = [(); 3].map(|()| net.node(Domain::Electric));
        let holds = Coulombs::from_amp_hours(60.0);
        let battery = net.add(Battery::lead_acid(post, Node::REFERENCE, 6, Ohms::new(0.01), holds));
        let fuse = match fitted.rating() {
            Some(amps) => Some(net.add(Fuse::blade(post, fed, Amps::new(amps)))),
            None => {
                net.add(Resistor::new(post, fed, Ohms::new(1e-4)));
                None
            }
        };
        let wire = net.add(Insulated::new([fed, load], Node::REFERENCE, WIRE, Kelvin::STANDARD_AMBIENT));
        let (k, ohms) = (VoltSecondsPerRadian::new(MOTOR.0), Ohms::new(MOTOR.1));
        let motor = net.add(DcMotor::new(load, Node::REFERENCE, k, ohms, Henries::new(2e-4)));
        let reading = LoomReading { fitted, wire: (20.0, 1.0), ..LoomReading::default() };
        Self { net, fuse, battery, wire, motor, omega: 0.0, angle: 0.0, reading }
    }

    /// Stops the blower's wheel with a rag, or takes it out.
    pub const fn jam(&mut self) {
        self.reading.jammed = !self.reading.jammed;
    }

    /// Puts the next thing in the fuse holder, and a new loom in with it.
    pub fn swap(&mut self) {
        let jammed = self.reading.jammed;
        *self = Self::new(self.reading.fitted.next());
        self.reading.jammed = jammed;
    }

    /// One 60 fps frame at five times real time.
    pub fn frame(&mut self) {
        for _ in 0..STEPS {
            self.step();
        }
        let r = &mut self.reading;
        if let Some(w) = self.net.get(self.wire) {
            r.wire = (w.temperature().to_celsius(), w.sound());
            (r.shorted, r.parted, r.smokes) = (w.shorted(), w.parted(), w.smokes());
        }
        r.blown = self.fuse.and_then(|f| self.net.get(f)).is_some_and(Fuse::blown);
        let out = self.net.get(self.battery).map_or(0.0, |b| b.current().value());
        let into = self.net.get(self.motor).map_or(0.0, |m| m.current().value());
        (r.amps, r.rpm) = ([out, into], self.omega * 30.0 / core::f64::consts::PI);
    }

    fn step(&mut self) {
        let turning = |omega: f64| PortMotion::Turning { angle: Radians::ZERO, rate: RadiansPerSecond::new(omega) };
        self.net.set_motion(self.motor, turning(self.omega));
        let (torque, damping) = match self.net.solve(Seconds::new(DT)).ok().and_then(|_| self.net.drive(self.motor)) {
            Some(PortDrive::Torque { torque, damping }) => (torque.value(), damping.value().max(0.0)),
            _ => (0.0, 0.0),
        };
        let (inertia, fan) = WHEEL;
        let drag = fan * self.omega.abs() + if self.reading.jammed { RAG * inertia } else { 0.0 };
        let next = (inertia * self.omega + DT * torque) / (inertia + DT * (damping + drag));
        // The rag has it once it is slow.
        let next = if self.reading.jammed && next.abs() < 40.0 { 0.0 } else { next };
        self.net.set_motion(self.motor, turning(0.5 * (self.omega + next)));
        self.net.commit();
        self.angle = (self.angle + 0.5 * (self.omega + next) * DT).rem_euclid(core::f64::consts::TAU);
        self.omega = next;
        self.reading.time += DT;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn until(l: &mut Loom, limit: f64, done: impl Fn(&LoomReading) -> bool) -> f64 {
        let from = l.reading.time;
        while !done(&l.reading) {
            l.frame();
            assert!(l.reading.time - from < limit, "{:?}", l.reading);
        }
        l.reading.time - from
    }

    /// It blows some 80 W of air on 8 A for as long as it is asked to. Stopped by a rag, the fuse it is made for saves its wire; the one from
    /// another slot costs it its loom; and a nail sets it alight.
    #[test]
    fn a_jammed_blower_and_three_things_in_its_fuse_holder() {
        let mut l = Loom::new(Fitted::Right);
        (0..600).for_each(|_| l.frame());
        let r = l.reading;
        println!("{r:?}");
        assert!((6.0..10.0).contains(&r.amps[0]) && (2_400.0..3_600.0).contains(&r.rpm) && !r.blown, "{r:?}");
        assert!(r.wire.0 < 50.0);
        l.jam();
        let opens = until(&mut l, 20.0, |r| r.blown);
        println!("10 A: opens after {opens:.1} s, its wire at {:.0} °C", l.reading.wire.0);
        assert!(l.reading.wire.0 < 60.0 && l.reading.wire.1 > 0.999);

        l.swap();
        assert_eq!(l.reading.fitted, Fitted::Big);
        let melts = until(&mut l, 1_800.0, |r| r.shorted);
        let opens = until(&mut l, 20.0, |r| r.blown);
        println!("30 A: melts after {melts:.0} s, opens {opens:.1} s later");
        assert!(melts > 60.0);

        l.swap();
        until(&mut l, 1_800.0, |r| r.shorted);
        until(&mut l, 60.0, |r| r.smokes[1]);
        (0..60).for_each(|_| l.frame());
        println!("a nail: {:?}", l.reading);
        assert!(l.reading.amps[0] > 50.0 && l.reading.wire.0 > 600.0 && l.reading.rpm == 0.0);
        l.swap();
        assert_eq!(l.reading.fitted, Fitted::Right);
    }
}
