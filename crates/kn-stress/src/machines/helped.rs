//! Bench 4's power steering (`docs/decisions.md` §1037): a light truck's front wheels on the ground, its rack, the valve that its torsion bar turns, and the vane pump that its engine's belt drives.
//!
//! - **The wheels** wind their tyres up as they are turned on the spot, until the whole patch slides: `μ F^1.5 / 3√p` each. Rolling lets that go within a patch's length.
//! - **The driver** turns from lock to lock as fast as they like and as hard as they can. What they feel is the torsion bar.
//! - **The pump** is [`VanePump`]: nothing with the engine off, less with a wet belt or with air in its oil, and hot in minutes with the wheel held at its stop.

use kn_suspension::steer::pump::{Pumped, VanePump, VanePumpSpec};
use kn_suspension::steer::{Hydraulic, Rack};
use kn_units::{
    CubicMetersPerSecond, Kelvin, KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, NewtonMeters,
    NewtonMetersPerRadian, Newtons, Pascals, Radians, RadiansPerSecond, Seconds, SquareMeters, Watts,
};

/// Its step, s.
pub const DT: f64 = 1.0 / 240.0;
/// The load on a front wheel, N, its tyre's pressure, Pa, the angle that winds it up in full, rad, and its patch's length, m.
const WHEEL: (f64, f64, f64, f64) = (6_500.0, 3.0e5, 0.10, 0.22);
/// The steering arms, m.
const ARM: f64 = 0.15;
/// The pump's pulley's speed over the engine's.
const GEARED: f64 = 1.15;
/// What a dry belt and a wet one turn it with, N·m.
const BELT: [f64; 2] = [32.0, 5.5];
/// A hose that weeps and one that has burst, m³/s at the relief's pressure.
const LEAKS: [f64; 3] = [0.0, 2.0e-6, 1.5e-3];
/// The most a driver pulls, and how hard they lean on the wheel at its stop, N·m.
const ARMS: (f64, f64) = (50.0, 12.0);
/// How fast they turn it, rad/s: at their ease, briskly and in a fright.
pub const HURRIES: [f64; 3] = [1.5, 3.5, 8.0];
/// How long the engine takes to a new speed, s.
const REVS: f64 = 0.4;

/// What the wheels stand on, by its grip.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Underfoot {
    /// Dry asphalt.
    #[default]
    Dry,
    /// Ice.
    Ice,
}

impl Underfoot {
    const fn grip(self) -> f64 {
        match self {
            Self::Dry => 0.9,
            Self::Ice => 0.1,
        }
    }
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct HelpedReading {
    /// Time, s.
    pub time: f64,
    /// The steering wheel's angle, rad, how fast it goes, rad/s, and what the driver pulls, N·m.
    pub hands: (f64, f64, f64),
    /// The front wheels' angle, rad, and the push on the rack that they ask for, N.
    pub wheels: (f64, f64),
    /// What the oil pushes the rack with, N, and its pressure, Pa.
    pub oil: (f64, f64),
    /// What the pump gives.
    pub pump: Pumped,
    /// How full it is, the air in it, its heat, °C, and how far its seals are spoilt.
    pub state: [f64; 4],
    /// The engine's speed, rad/s.
    pub engine: f64,
    /// How long the last way from lock to lock took, s, and the most that it asked of the driver, N·m.
    pub lap: (f64, f64),
}

/// The bench.
pub struct Helped {
    rack: Rack,
    valve: Hydraulic,
    /// The pump.
    pub pump: VanePump,
    /// The engine's speed as asked, rev/min.
    pub revs: f64,
    /// Which of [`HURRIES`] the driver turns it at.
    pub hurry: usize,
    /// Whether they hold it against its stop.
    pub holds: bool,
    /// Whether the belt is wet, which of the leaks it has, and the ground.
    pub wet: bool,
    leak: usize,
    /// See `wet`.
    pub ground: Underfoot,
    /// How fast it rolls, m/s.
    pub rolls: f64,
    /// Where the rack is, m, how far each tyre is wound up, rad, and the way the driver turns.
    at: f64,
    wound: f64,
    way: f64,
    lap: (f64, f64),
    reading: HelpedReading,
}

impl Default for Helped {
    fn default() -> Self {
        Self::new()
    }
}

impl Helped {
    /// It parked on dry asphalt, its engine idling, its oil warm.
    #[must_use]
    pub fn new() -> Self {
        let spec = VanePumpSpec::LIGHT_TRUCK;
        Self {
            rack: Rack {
                turn: Meters::new(0.047),
                travel: Meters::new(0.075),
                mass: Kilograms::new(4.0),
                friction: Newtons::new(250.0),
                bar: NewtonMetersPerRadian::new(115.0),
                stops: Radians::new(0.12),
                inertia: KilogramMetersSquared::new(0.035),
                drag: NewtonMeters::new(0.3),
            },
            valve: Hydraulic {
                piston: SquareMeters::new(8.5e-4),
                edge: SquareMeters::new(6.6e-6),
                closes: Radians::new(0.047),
                relief: spec.relief,
            },
            pump: VanePump::new(spec, NewtonMeters::new(BELT[0]), Kelvin::STANDARD_AMBIENT),
            revs: 800.0,
            hurry: 1,
            holds: false,
            wet: false,
            leak: 0,
            ground: Underfoot::Dry,
            rolls: 0.0,
            at: 0.0,
            wound: 0.0,
            way: 1.0,
            lap: (0.0, 0.0),
            reading: HelpedReading { engine: 83.8, ..HelpedReading::default() },
        }
    }

    /// The next leak: none, one that weeps, a burst hose; says which.
    pub const fn hole(&mut self) -> usize {
        self.leak = (self.leak + 1) % LEAKS.len();
        self.leak
    }

    /// New hoses and seals, a full reservoir and a dry belt.
    pub const fn mend(&mut self) {
        self.pump.seal();
        self.pump.fill();
        (self.leak, self.wet) = (0, false);
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> HelpedReading {
        self.reading
    }

    /// How far it goes each way, rad of the steering wheel.
    #[must_use]
    pub fn lock(&self) -> f64 {
        self.rack.travel.value() / self.rack.reach()
    }

    /// The push that the front wheels ask of the rack as they are turned, N.
    fn resists(&self) -> f64 {
        let (load, pressure, winds, _) = WHEEL;
        let most = self.ground.grip() * load * libm::sqrt(load) / (3.0 * libm::sqrt(pressure));
        2.0 * most * (self.wound / winds).clamp(-1.0, 1.0) / ARM
    }

    /// The bar's twist that, with what the oil then adds at `rate` of the rack, carries `push`, all the way the driver turns.
    fn twist(&self, push: f64, rate: f64) -> f64 {
        let carries = |x: f64| {
            let (bar, _) = self.rack.torque(Radians::new(x));
            let help = self.valve.help(self.reading.pump.flow, Radians::new(x), MetersPerSecond::new(rate));
            bar.value() / self.rack.reach() + help.force
        };
        let (mut low, mut high) = (0.0, self.rack.stops.value() + 0.02);
        if carries(high) < push {
            return high;
        }
        for _ in 0..30 {
            let middle = 0.5 * (low + high);
            if carries(middle) < push { low = middle } else { high = middle }
        }
        high
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = Seconds::new(DT);
        let reach = self.rack.reach();
        let asked = HURRIES.get(self.hurry).copied().unwrap_or(3.5);
        self.reading.engine += (self.revs * core::f64::consts::PI / 30.0 - self.reading.engine) * DT / REVS;
        let push = (self.resists() * self.way + self.rack.friction.value()).max(0.0);
        let ends = self.at * self.way >= self.rack.travel.value();
        let pulls = |x: f64| self.rack.torque(Radians::new(x)).0.value() + self.rack.drag.value();
        // As fast as they like, and slower where that is more than they can pull.
        let (mut rate, mut twist) = (0.0, ARMS.1 / self.rack.bar.value());
        if !ends {
            rate = asked;
            twist = self.twist(push, rate * reach);
            if pulls(twist) > ARMS.0 {
                let (mut slow, mut fast) = (0.0, asked);
                for _ in 0..12 {
                    let middle = 0.5 * (slow + fast);
                    if pulls(self.twist(push, middle * reach)) > ARMS.0 { fast = middle } else { slow = middle }
                }
                (rate, twist) = (slow, self.twist(push, slow * reach));
            }
        }
        let u = rate * reach * self.way;
        let help = self.valve.help(self.reading.pump.flow, Radians::new(twist), MetersPerSecond::new(rate * reach));
        let flow = self.reading.pump.flow.value();
        let pressure = if flow > 1e-9 { help.power / flow } else { 0.0 };
        self.pump.belt = NewtonMeters::new(BELT.get(usize::from(self.wet)).copied().unwrap_or(0.0));
        self.pump.leak = CubicMetersPerSecond::new(LEAKS.get(self.leak).copied().unwrap_or(0.0));
        let shaft = RadiansPerSecond::new(self.reading.engine * GEARED);
        let work = Watts::new((help.force * u.abs()).max(0.0));
        let pumped = self.pump.step((shaft, Pascals::new(pressure)), work, Kelvin::STANDARD_AMBIENT, dt);
        self.valve.relief = pumped.most;
        self.at = (self.at + u * DT).clamp(-self.rack.travel.value(), self.rack.travel.value());
        let (.., winds, patch) = WHEEL;
        self.wound += u / ARM * DT - self.wound * (self.rolls / patch * DT).min(1.0);
        self.wound = self.wound.clamp(-winds, winds);
        let pull = pulls(twist);
        self.lap = (self.lap.0 + DT, self.lap.1.max(if ends { 0.0 } else { pull }));
        if ends && !self.holds {
            self.reading.lap = self.lap;
            (self.way, self.lap) = (-self.way, (0.0, 0.0));
        }
        let [air, heat, spoilt] = self.pump.state();
        self.reading = HelpedReading {
            time: self.reading.time + DT,
            hands: (self.at / reach, rate * self.way, pull),
            wheels: (self.at / ARM, push),
            oil: (help.force, pressure),
            pump: pumped,
            state: [self.pump.full(), air, heat - 273.15, spoilt],
            ..self.reading
        };
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.reading.time + seconds;
        while self.reading.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A lap with `set` done to it: how long it takes, s, and the most it asks of the driver, N·m.
    fn lap(set: fn(&mut Helped)) -> (f64, f64) {
        let mut h = Helped::new();
        set(&mut h);
        h.run(40.0);
        println!("{:.2?}", h.reading());
        h.reading().lap
    }

    /// Parked on dry asphalt a finger or two turns it. With the engine off it takes both arms, and with a wet belt or a pump that draws air something between; on ice, or rolling, next to nothing even with no engine.
    #[test]
    fn it_is_light_only_with_its_pump() {
        let helped = lap(|_| {});
        let off = lap(|h| h.revs = 0.0);
        let wet = lap(|h| h.wet = true);
        let burst = lap(|h| while h.hole() != 2 {});
        let ice = lap(|h| (h.revs, h.ground) = (0.0, Underfoot::Ice));
        let rolling = lap(|h| (h.revs, h.rolls) = (0.0, 2.0));
        println!("{helped:.1?} off {off:.1?} wet {wet:.1?} burst {burst:.1?} ice {ice:.1?} rolling {rolling:.1?}");
        assert!(helped.1 < 7.0 && off.1 > 3.0 * helped.1 && burst.1 > 2.5 * helped.1);
        assert!(wet.1 > 1.2 * helped.1 && wet.1 < off.1);
        assert!(ice.1 < 0.5 * off.1 && rolling.1 < 0.5 * off.1);
    }

    /// Held at its stop, the oil goes past 135 °C within minutes; a quarter of an hour later its seals weep and it groans.
    #[test]
    fn holding_it_at_its_stop_cooks_it() {
        let mut h = Helped::new();
        h.holds = true;
        h.run(30.0);
        assert!(h.reading().oil.1 > 0.95 * VanePumpSpec::LIGHT_TRUCK.relief.value());
        h.run(570.0);
        println!("{:.2?}", h.reading());
        assert!(h.reading().state[2] > 135.0);
        h.run(1_800.0);
        println!("{:.2?}", h.reading());
        assert!(h.reading().state[3] > 0.9 && h.reading().pump.groans > 0.3);
    }
}
