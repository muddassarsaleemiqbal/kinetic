//! An airbag and what fires it (`docs/catalogue/cab.md`, `airbag_module`): a bag of gas between a cab and whoever sits in it.
//!
//! - **The controller** ([`CrashSensor`]) feels the cab's own deceleration and nothing of what hit it. It adds up what is over 4 g, a hard kerb's, and fires at 1 m/s of that
//!   (Chan, *Fundamentals of Crash Sensing in Automotive Air Bag Systems*, SAE 2000, ch. 3: velocity-change sensing with a bias; the figures are estimates that fire within some 15 ms at 50 km/h into a wall and never in a
//!   10 km/h bump).
//! - **The bag** ([`Airbag`]) is a chamber with a fixed supply of hot nitrogen let in over 35 ms, two vents at its back, and the volume its occupant leaves it. Its gas is one lump, mass and
//!   energy (Wang & Nefske, "A new CAL3D airbag inflation model", SAE 880654, 1988: the uniform-pressure bag). Its pressure over the air's, times the
//!   face the occupant leans on, pushes them and the cab apart.
//! - It is soft because it leaks. Seconds later it is empty, and spent: it wants a new module.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, World};
use kn_units::{Kilograms, Meters, MetersPerSecond, Seconds, SquareMeters};

/// Nitrogen's gas constant, J/(kg·K), and its ratio of specific heats.
const GAS: f64 = 296.8;
const GAMMA: f64 = 1.4;
/// The air round it, Pa.
const AIR: f64 = 101_325.0;
/// A vent's discharge coefficient.
const FLOWS: f64 = 0.7;
/// The longest step its gas takes, s.
const FINE: f64 = 2.5e-4;

/// The controller: it adds up the deceleration over its bias and fires at a change of speed.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct CrashSensor {
    /// The deceleration it takes for driving, m/s².
    pub bias: f64,
    /// The change of speed over that at which it fires.
    pub fires_at: MetersPerSecond,
    sum: f64,
    fired: bool,
}

impl Default for CrashSensor {
    fn default() -> Self {
        Self { bias: 4.0 * 9.806_65, fires_at: MetersPerSecond::new(1.0), sum: 0.0, fired: false }
    }
}

impl CrashSensor {
    /// `dt` with its cab slowing at `slows`, m/s² along its forward axis. Says whether it has fired.
    pub fn feel(&mut self, slows: f64, dt: Seconds) -> bool {
        self.sum = (self.sum + (slows - self.bias) * dt.value()).max(0.0);
        self.fired |= self.sum >= self.fires_at.value();
        self.fired
    }

    /// Whether it has fired. It stays so: its module is spent.
    #[must_use]
    pub const fn fired(&self) -> bool {
        self.fired
    }
}

/// An airbag's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirbagSpec {
    /// Its volume full, m³.
    pub volume: f64,
    /// How far it stands out full, and the face an occupant leans on.
    pub depth: Meters,
    /// See `depth`.
    pub face: SquareMeters,
    /// The gas its inflator holds, how hot that comes, K, and how long it takes.
    pub gas: Kilograms,
    /// See `gas`.
    pub hot: f64,
    /// See `gas`.
    pub fills: Seconds,
    /// Its vents together.
    pub vents: SquareMeters,
}

impl AirbagSpec {
    /// A driver's, in a steering wheel: 60 L, 0.30 m deep, 45 g of gas at 600 K, two vents of 35 mm (sizes of the class; estimates).
    pub const DRIVER: Self = Self {
        volume: 0.060,
        depth: Meters::new(0.30),
        face: SquareMeters::new(0.20),
        gas: Kilograms::new(0.045),
        hot: 600.0,
        fills: Seconds::new(0.035),
        vents: SquareMeters::new(1.9e-3),
    };
}

/// An airbag's gas.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Airbag {
    /// Its make.
    pub spec: AirbagSpec,
    /// How long ago it was fired, s.
    since: Option<f64>,
    /// The mass, kg, and the inner energy, J, of its gas.
    mass: f64,
    energy: f64,
    /// Its room at the last step, m³, and its pressure over the air's, Pa.
    room: f64,
    over: f64,
}

impl Airbag {
    /// The bag folded away.
    #[must_use]
    pub const fn new(spec: AirbagSpec) -> Self {
        Self { spec, since: None, mass: 0.0, energy: 0.0, room: 0.0, over: 0.0 }
    }

    /// Lights its inflator, once.
    pub const fn fire(&mut self) {
        if self.since.is_none() {
            self.since = Some(0.0);
        }
    }

    /// Whether it has been fired.
    #[must_use]
    pub const fn spent(&self) -> bool {
        self.since.is_some()
    }

    /// Its pressure over the air's, Pa.
    #[must_use]
    pub const fn over(&self) -> f64 {
        self.over
    }

    /// How far it stands out of its housing, m: it unfolds as it fills.
    #[must_use]
    pub fn stands_out(&self) -> Meters {
        let full = det::clamp((GAMMA - 1.0) * self.energy / (AIR * self.spec.volume), 0.0, 1.0);
        Meters::new(full * self.spec.depth.value())
    }

    /// `dt` with an occupant `gap` from its housing. Gives how hard it pushes them away, N.
    pub fn step(&mut self, gap: Meters, dt: Seconds) -> f64 {
        let Some(mut since) = self.since else { return 0.0 };
        let steps = (dt.value() / FINE).ceil().max(1.0);
        let h = dt.value() / steps;
        let into = (self.stands_out().value() - gap.value().max(0.0)).max(0.0);
        // The face grows into the bag over its first tenth.
        let face = self.spec.face.value() * det::clamp(10.0 * into / self.spec.depth.value(), 0.0, 1.0);
        let least = 0.05 * self.spec.volume;
        let (mut left, mut push) = (steps, 0.0);
        while left > 0.5 {
            left -= 1.0;
            let fills = self.spec.fills.value();
            // The supply falls off in a line to nothing.
            let brings = if since < fills { 2.0 * self.spec.gas.value() / fills * (1.0 - since / fills) } else { 0.0 };
            self.mass += h * brings;
            self.energy += h * brings * GAMMA * GAS / (GAMMA - 1.0) * self.spec.hot;
            since += h;
            // Slack cloth takes what room its gas wants at the air's pressure, up to its size less what is pushed in.
            let most = (self.spec.volume - self.spec.face.value() * into).max(least);
            let wants = (GAMMA - 1.0) * self.energy / AIR;
            let room = wants.min(most);
            // It does work on what gives way, and what is pushed in does work on it.
            let was = if self.room > 0.0 { self.room } else { room };
            self.energy = (self.energy - (AIR + self.over) * (room - was)).max(0.0);
            self.room = room;
            let p = if room > 0.0 { (GAMMA - 1.0) * self.energy / room } else { AIR };
            self.over = (p - AIR).max(0.0);
            if self.over > 0.0 && self.mass > 0.0 {
                // Subsonic all the way: under 0.9 bar over.
                let density = self.mass / room;
                let out =
                    (FLOWS * self.spec.vents.value() * det::sqrt(2.0 * density * self.over) * h).min(0.5 * self.mass);
                self.energy *= 1.0 - GAMMA * out / self.mass;
                self.mass -= out;
            }
            push += self.over * face / steps;
        }
        self.since = Some(since);
        push
    }
}

/// A bag in a cab: before each of the world's steps, the gap from its housing at `at` on `cab` along `forward` back to the front of `occupant`, `front` ahead of their middle, sets what
/// the bag does, and it pushes the two apart.
pub fn cushion(
    world: &mut World,
    bag: &mut Airbag,
    (cab, at): (BodyId, DVec3),
    (occupant, front): (BodyId, DVec3),
    dt: Seconds,
) {
    let (Some(c), Some(o)) = (world.pose(cab), world.pose(occupant)) else { return };
    let (housing, chest) = (c.transform_point(at), o.transform_point(front));
    let forward = c.rotation * DVec3::X;
    let push = bag.step(Meters::new((housing - chest).dot(forward)), dt);
    if push > 0.0 {
        world.apply_force(occupant, -forward * push, chest);
        world.apply_force(cab, forward * push, chest);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fired with nobody near, its 45 g of gas at 600 K wants 79 L at the air's pressure and has 60, so it stands full within its 35 ms, taut, and a second later its
    /// vents have let it down to the air's pressure.
    #[test]
    fn it_fills_and_empties() {
        let mut bag = Airbag::new(AirbagSpec::DRIVER);
        assert!(bag.step(Meters::new(1.0), Seconds::new(0.01)) == 0.0 && !bag.spent());
        bag.fire();
        let (mut most, mut full) = (0.0_f64, 0.0);
        for n in 1..=1_000_u32 {
            bag.step(Meters::new(1.0), Seconds::new(1e-3));
            most = most.max(bag.over());
            if full == 0.0 && bag.stands_out().value() > 0.1 && bag.over() > 1_000.0 {
                full = 1e-3 * f64::from(n);
            }
        }
        println!(
            "taut after {:.0} ms, {:.1} kPa at most, {:.2} kPa after a second",
            1e3 * full,
            1e-3 * most,
            1e-3 * bag.over()
        );
        assert!((0.005..0.035).contains(&full) && (5e3..5e4).contains(&most) && bag.over() < 500.0);
    }

    /// It fires in a 50 km/h crash's 100 ms half sine of 22 g within 25 ms, and not for a full stop at 1 g, a 10 g kerb of 10 ms, or a bump at 10 km/h that is over
    /// in 60 ms at 7 g.
    #[test]
    fn it_fires_for_a_crash_and_not_for_a_kerb() {
        let g = 9.806_65;
        let fired = |slows: &dyn Fn(f64) -> f64| {
            let mut s = CrashSensor::default();
            (0..2_000_u32).map(|n| 1e-3 * f64::from(n)).find(|&t| s.feel(slows(t), Seconds::new(1e-3)))
        };
        let pulse = |peak: f64, long: f64| {
            move |t: f64| if t < long { peak * g * det::sin(core::f64::consts::PI * t / long) } else { 0.0 }
        };
        let crash = fired(&pulse(22.0, 0.1)).unwrap();
        println!("fires after {:.0} ms", 1e3 * crash);
        assert!(crash < 0.025);
        assert!(fired(&|_| g).is_none() && fired(&pulse(10.0, 0.01)).is_none() && fired(&pulse(7.0, 0.06)).is_none());
    }
}
