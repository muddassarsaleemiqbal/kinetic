//! A wheel's nuts that work loose, and the wheel that comes off (`damage-wear-structure.md` §4.1 item 4).
//!
//! **What holds a wheel** is friction: its studs clamp it to the hub's face with `n F`, and the face carries the load on
//! the wheel and the brake's or the drive's torque at the studs' circle by `n μ F`. Tightened as a car's are (110 N·m on
//! M12, 54 kN a stud) that is some 40 kN, more than a braked wheel ever asks for. Left hand-tight it is less than the
//! wheel's own load.
//!
//! **Once it slips.** The load stands still while the wheel turns under it, so the wheel goes round its studs' clearance
//! once a turn, `c` for each radian; and a torque past what the face holds takes it across the clearance, `2 c` when it
//! changes sides. Each slip lets every nut creep back ([`Nut::slip`]), which leaves less clamp and more slip: a wheel
//! that has begun to work loose does not stop by itself.
//!
//! **The end of it.** With no clamp left the wheel leans by the nuts' gap across the studs' circle, wobbling as it turns,
//! until the nuts have walked off their studs and nothing holds it: its hub's joint breaks and it rolls away.
//! *Simplified:* the nuts go together.
//!
//! **Or its studs tire first.** What the face no longer holds the studs carry, bent across the wheel's thickness between the hub and the nut, and
//! the wheel's load goes round them once a turn. Past the endurance of a rolled thread, `σ_A = 0.85 (150 / d + 45)` MPa (`d` in mm), each lasts
//! `2 × 10⁶ (σ_A / σ)³` turns (VDI 2230-1:2015 §5.5.3), its damage added up by Miner's rule. They are not all as strong, so the weakest goes, the rest
//! carry more and clamp less, and they follow one after another, sooner and sooner. A car's own weight is under that endurance and its brakes are
//! not; a truck's twin wheels are over it by their weight alone.

use kn_physics::{JointId, JointMotion, World};
use kn_structure::Nut;
use kn_units::{Meters, NewtonMeters, Newtons, Radians};

/// The most studs a wheel has here.
const MOST: usize = 12;
/// How far a wheel's studs spread about their endurance, either way (an estimate: rolled threads scatter by some 5 to 10 %).
const SPREAD: f64 = 0.07;
/// The turns a thread's endurance is given for, and its finite life's slope (VDI 2230-1).
const TURNS: f64 = 2e6;

/// A wheel's nuts, all alike, on studs that are not.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WheelNuts {
    /// The joint its hub turns on.
    pub hub: JointId,
    /// How many there are, and one of them.
    pub count: u32,
    /// How thick the wheel is under them, which its studs bend across.
    pub grip: Meters,
    /// One of them.
    pub nut: Nut,
    /// The radius of the circle they stand on.
    pub circle: Meters,
    /// The friction between the wheel and its hub's face.
    pub friction: f64,
    /// The studs' clearance in the wheel, on the radius.
    pub clearance: Meters,
    /// Where the wheel stands in that clearance about its axle, `-1` to `1` (m over the clearance).
    side: f64,
    /// How much of each stud's life is spent, 1 a broken one.
    tired: [f64; MOST],
}

impl WheelNuts {
    /// `count` of `nut` on the wheel that turns on `hub`, on a circle of radius `circle`, against a face with `friction`,
    /// the studs loose in their holes by `clearance`; the wheel a car's 10 mm thick there.
    #[must_use]
    pub const fn new(hub: JointId, (count, nut): (u32, Nut), circle: Meters, friction: f64, clearance: Meters) -> Self {
        let grip = Meters::new(0.01);
        Self { hub, count, grip, nut, circle, friction, clearance, side: 0.0, tired: [0.0; MOST] }
    }

    /// How many of its studs are whole.
    #[must_use]
    pub fn whole(&self) -> u32 {
        (0..self.count).zip(self.tired).map(|(_, t)| u32::from(t < 1.0)).sum()
    }

    /// The turns the weakest of `whole` studs lasts with `across` newtons on them all, going round once a turn; without end under its endurance.
    #[must_use]
    pub fn lasts(&self, across: Newtons) -> f64 {
        self.life(across.value() / f64::from(self.whole().max(1)), 1.0 - SPREAD)
    }

    /// The turns a stud of `strength` times the endurance lasts with `each` newtons across it.
    fn life(&self, each: f64, strength: f64) -> f64 {
        let bolt = &self.nut.bolt;
        // The stress area's own diameter, and the thread's outer one, mm.
        let d = libm::sqrt(4.0 * bolt.stress_area.value() / core::f64::consts::PI);
        let outer = 1e3 * (bolt.pitch_diameter.value() + 0.65 * bolt.pitch.value());
        let endures = 0.85e6 * (150.0 / outer.max(1.0) + 45.0) * strength;
        // Held upright at both ends, it bends most at them: by half its force times its length.
        let bends = 16.0 * each.max(0.0) * self.grip.value() / (core::f64::consts::PI * d * d * d);
        if bends <= endures { f64::INFINITY } else { TURNS * libm::pow(endures / bends, 3.0) }
    }

    /// Tires its studs by `turns` turns with `across` newtons on them.
    fn tire(&mut self, across: f64, turns: f64) {
        let whole = self.whole();
        if whole == 0 || across <= 0.0 || turns <= 0.0 {
            return;
        }
        let each = across / f64::from(whole);
        let step = 2.0 * SPREAD / f64::from(self.count.max(2) - 1);
        for k in 0..self.count {
            let life = self.life(each, 1.0 - SPREAD + step * f64::from(k));
            if let Some(t) = usize::try_from(k).ok().and_then(|k| self.tired.get_mut(k))
                && *t < 1.0
            {
                *t = (*t + turns / life).min(1.0);
            }
        }
    }

    /// What the hub's face holds by friction at the studs' circle, `n μ F`.
    #[must_use]
    pub fn holds(&self) -> Newtons {
        Newtons::new(f64::from(self.whole()) * self.friction * self.nut.preload().value())
    }

    /// How far the wheel can lean on its hub, the gap its nuts have left across their circle.
    #[must_use]
    pub fn lean(&self) -> Radians {
        let across = 2.0 * self.circle.value();
        Radians::new(if across > 0.0 { libm::atan(self.nut.gap().value() / across) } else { 0.0 })
    }

    /// Works them by the step `world` has just taken, with `torque` from the brake or the drive passing through them, and
    /// breaks the hub's joint once they are off or their studs broken; `pace` steps' worth at once, for a trial that cannot wait (1 for what
    /// it is). Returns true in the step the wheel comes off.
    pub fn step(&mut self, world: &mut World, torque: NewtonMeters, pace: f64) -> bool {
        let (Some(JointMotion::Turning { rate, .. }), Some(load)) =
            (world.joint_motion(self.hub), world.joint_load(self.hub))
        else {
            return false;
        };
        let turned = rate.value().abs() * world.settings().step.value();
        self.work(Newtons::new(libm::hypot(load.force.y, load.force.z)), torque, Radians::new(turned), pace);
        (self.nut.off() || self.whole() == 0) && world.break_joint_now(self.hub)
    }

    /// The slip a load across the axle and a torque about it make as the wheel turns by `turned`.
    fn work(&mut self, load: Newtons, torque: NewtonMeters, turned: Radians, pace: f64) {
        let round = torque.value() / self.circle.value().max(1e-3);
        let holds = self.holds().value();
        let both = libm::hypot(load.value(), round);
        if both <= holds {
            return;
        }
        let c = self.clearance.value();
        // The load alone, or with the torque; past the face's hold by the torque, the studs bear on one side.
        let side = if round.abs() > holds { round.signum() } else { self.side };
        // The load goes round the studs once a turn; a torque that changes sides swings them the once.
        self.tire(load.value() - holds, turned.value() * pace / core::f64::consts::TAU);
        self.tire(both - holds, 0.5 * (side - self.side).abs());
        let slip = c * (turned.value() * pace + (side - self.side).abs());
        self.side = side;
        self.nut.slip(Meters::new(slip));
    }
}
