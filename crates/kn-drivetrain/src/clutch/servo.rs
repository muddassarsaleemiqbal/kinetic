//! A clutch's release, a pedal's hydraulics with air to help it (`docs/catalogue/gearboxes.md`, `clutch_actuator`'s clutch servo; decisions §829).
//!
//! The pedal pushes a master cylinder's oil into a servo on the gearbox. That oil presses on a small piston, and by its pressure a valve lets in air on a big one
//! behind it: `p_air = g (p − p₀)`, up to what the truck's tank has. Both push the release fork. So the foot feels a share of what the clutch's spring takes, and its
//! travel is the oil's alone.
//!
//! - **The air comes through a small port,** by ISO 6358's law, so a foot that is faster than it carries the spring by itself for a moment.
//! - **With no air** the oil has the whole spring to move. A foot has so much and no more: the pedal stops part of the way down, and the clutch drags.

use kn_units::{CubicMeters, Kilograms, Meters, Newtons, Pascals, Seconds, SquareMeters};

/// Air's gas constant times a mild day's 293 K, J/kg, and its density as ISO 6358 has it, kg/m³.
const RT: f64 = 287.05 * 293.15;
const RHO: f64 = 1.185;
/// The atmosphere, Pa, and the pressure ratio at which a port chokes.
const ATM: f64 = 101_325.0;
const CHOKES: f64 = 0.35;
/// The steps in which the pedal's way down is looked along for where a foot stops.
const LOOKS: u32 = 24;

/// How one is made.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ServoSpec {
    /// The pedal's ratio, its foot's travel to its master cylinder's.
    pub pedal: f64,
    /// The master cylinder's bore's area, the servo's oil piston's and its air piston's.
    pub master: SquareMeters,
    /// The servo's oil piston's area.
    pub oil: SquareMeters,
    /// The servo's air piston's area.
    pub air: SquareMeters,
    /// The release fork's ratio, the servo's travel to the bearing's.
    pub fork: f64,
    /// The air a pascal of oil over the valve's spring lets in, and that spring's pressure.
    pub gain: f64,
    /// The oil's pressure at which its valve opens.
    pub opens: Pascals,
    /// Its port's sonic conductance, m³/(s·Pa).
    pub port: f64,
    /// The air's room behind the piston with the pedal up.
    pub dead: CubicMeters,
}

impl ServoSpec {
    /// A heavy truck's: 100 mm of air over 28 mm of oil (estimates of the class).
    pub const TRUCK: Self = Self {
        pedal: 6.0,
        master: SquareMeters::new(4.0e-4),
        oil: SquareMeters::new(6.2e-4),
        air: SquareMeters::new(78.5e-4),
        fork: 1.6,
        gain: 0.17,
        opens: Pascals::new(1.5e5),
        port: 4.5e-8,
        dead: CubicMeters::new(0.10e-3),
    };
}

/// One at work.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirServo {
    /// How it is made.
    pub spec: ServoSpec,
    /// The most a foot pushes with.
    pub leg: Newtons,
    /// The air behind its piston, Pa over the atmosphere, the bearing's travel, m, and the foot's push, N.
    air: f64,
    travel: f64,
    foot: f64,
    drawn: f64,
}

impl AirServo {
    /// One with its pedal up.
    #[must_use]
    pub const fn new(spec: ServoSpec, leg: Newtons) -> Self {
        Self { spec, leg, air: 0.0, travel: 0.0, foot: 0.0, drawn: 0.0 }
    }

    /// The bearing's travel it has come to.
    #[must_use]
    pub const fn travel(&self) -> Meters {
        Meters::new(self.travel)
    }

    /// What the foot pushes with, and the air behind the servo's piston over the atmosphere.
    #[must_use]
    pub const fn feels(&self) -> (Newtons, Pascals) {
        (Newtons::new(self.foot), Pascals::new(self.air))
    }

    /// The air it has taken from its tank.
    #[must_use]
    pub const fn drawn(&self) -> Kilograms {
        Kilograms::new(self.drawn)
    }

    /// The oil's pressure that moves the bearing's `push`, Pa.
    fn asks(&self, push: f64) -> f64 {
        ((push / self.spec.fork - self.air * self.spec.air.value()) / self.spec.oil.value()).max(0.0)
    }

    /// The foot asks for the bearing at `wanted`, with `tank` over the atmosphere behind it, and the clutch's spring pushes back with `spring` at each travel.
    /// Gives where the bearing comes to by the step's end.
    pub fn step(&mut self, wanted: Meters, tank: Pascals, spring: impl Fn(Meters) -> Newtons, dt: Seconds) -> Meters {
        let s = self.spec;
        // A foot's push as oil.
        let most = self.leg.value() * s.pedal / s.master.value();
        let push = |x: f64| spring(Meters::new(x)).value();
        let wanted = wanted.value().max(0.0);
        let was = self.travel;
        self.travel = if wanted <= was && self.asks(push(wanted)) <= most {
            wanted
        } else {
            // It goes on down from where it is, or back up, to the last place that the foot and the air can hold.
            let from = if self.asks(push(was)) <= most { was } else { 0.0 };
            (1..=LOOKS)
                .map(|k| from + (wanted - from) * f64::from(k) / f64::from(LOOKS))
                .take_while(|&x| self.asks(push(x)) <= most)
                .last()
                .unwrap_or(from)
        };
        let held = self.travel < wanted - 1e-9;
        let oil = if held { most } else { self.asks(push(self.travel)) };
        self.foot = oil * s.master.value() / s.pedal;
        self.breathe(oil, tank.value(), was, dt.value());
        Meters::new(self.travel)
    }

    /// Its valve lets air in or out toward what the oil's pressure asks.
    fn breathe(&mut self, oil: f64, tank: f64, was: f64, h: f64) {
        let s = self.spec;
        // What the oil would press with were the air right: the valve balances on it, so the push is shared as the areas and the gain are.
        let all = oil * s.oil.value() + self.air * s.air.value();
        let shared = (all + s.gain * s.air.value() * s.opens.value()) / (s.oil.value() + s.gain * s.air.value());
        let asks = (s.gain * (shared - s.opens.value())).clamp(0.0, tank.max(0.0));
        let room = |x: f64| s.dead.value() + s.air.value() * s.fork * x;
        let mass = (self.air + ATM) * room(was) / RT;
        let wants = (asks + ATM) * room(self.travel) / RT;
        let flow = |up: f64, down: f64| {
            let r = ((down / up - CHOKES) / (1.0 - CHOKES)).clamp(0.0, 1.0);
            s.port * RHO * up * libm::sqrt(1.0 - r * r)
        };
        let now = (self.air + ATM).max(ATM);
        let fills = flow((tank + ATM).max(now), now) * h;
        let empties = flow(now, ATM) * h;
        let moved = (wants - mass).clamp(-empties, fills);
        self.drawn += moved.max(0.0);
        self.air = ((mass + moved) * RT / room(self.travel) - ATM).max(0.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);
    const LEG: Newtons = Newtons::new(450.0);

    /// A heavy clutch's bearing: up to 7 kN and on at that.
    fn heavy(x: Meters) -> Newtons {
        Newtons::new((x.value() / 3e-3).min(1.0) * 7e3)
    }

    fn pressed(tank: f64) -> AirServo {
        let mut s = AirServo::new(ServoSpec::TRUCK, LEG);
        for _ in 0..240 {
            s.step(Meters::new(0.010), Pascals::from_bar(tank), heavy, DT);
        }
        s
    }

    /// With 8 bar a foot has some 130 N to hold what would take 470 without, by the areas and the gain; with 2 bar left it has more; with none it does not get it
    /// down.
    #[test]
    fn air_takes_most_of_the_spring() {
        let s = pressed(8.0);
        let (foot, air) = s.feels();
        let spec = ServoSpec::TRUCK;
        let oil = foot.value() * 6.0 / 4e-4;
        println!("{:.0} N, {:.2} bar, {:.1} g a stroke", foot.value(), air.value() * 1e-5, 1e3 * s.drawn().value());
        assert!((s.travel().value() - 0.010).abs() < 1e-9 && (90.0..180.0).contains(&foot.value()));
        assert!((oil * 6.2e-4 + air.value() * 78.5e-4 - 7e3 / 1.6).abs() < 5.0);
        assert!((air.value() / (spec.gain * (oil - 1.5e5)) - 1.0).abs() < 0.02);
        let low = pressed(2.0);
        println!("{:.0} N at 2 bar", low.feels().0.value());
        assert!(low.feels().0.value() > 1.7 * foot.value());
        let none = pressed(0.0);
        println!("{:.1} mm with none", 1e3 * none.travel().value());
        assert!(none.travel().value() < 4e-3 && (none.feels().0.value() - 450.0).abs() < 1e-6);
    }

    /// Let go, its air goes and its bearing comes back.
    #[test]
    fn it_lets_go() {
        let mut s = pressed(8.0);
        for _ in 0..120 {
            s.step(Meters::ZERO, Pascals::from_bar(8.0), heavy, DT);
        }
        assert!(s.travel().value() < 1e-9 && s.feels().1.value() < 2e3, "{s:?}");
    }
}
