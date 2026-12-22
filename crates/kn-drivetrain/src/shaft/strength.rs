//! What a drive shaft stands (`machines-drivetrain.md` §5.1): the torque that twists it for good, the torque that twists it
//! off, and the speed at which it whirls.
//!
//! - **Torque.** A tube's surface shear is `τ = T c / J`; it yields at `R_e / √3` and, the whole section then flowing,
//!   breaks at the fully plastic torque of its ultimate shear, `T_u = 2π/3 · 0.6 R_m (c_o³ − c_i³)` (Budynas & Nisbett,
//!   *Shigley's Mechanical Engineering Design*, 10th ed. 2015, §3-12, §5-5).
//! - **Whirl.** Between simple bearings a uniform shaft bows out at `ω_c = (π/L)² √(E I / ρ A)` (Shigley §7-6). Turning at a
//!   speed `r ω_c` its bow is its own unbalance's, `e r² / √((1 − r²)² + (2 ζ r)²)` (the Jeffcott rotor: Genta, *Dynamics
//!   of Rotating Systems*, 2005, §2.3), and grows to it over `1 / (ζ ω_c)`, so a shaft run quickly through its critical
//!   speed lives and one held there bends by `E c (π/L)²` of its bow until it stays bent, and then tears.

use kn_units::{KilogramsPerCubicMeter, Meters, NewtonMeters, Pascals, RadiansPerSecond, Seconds};

/// A plain tube between two bearings.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ShaftTube {
    /// Its outer and inner diameters.
    pub diameters: (Meters, Meters),
    /// Its length between bearings.
    pub length: Meters,
    /// Its steel's Young's modulus and density.
    pub steel: (Pascals, KilogramsPerCubicMeter),
    /// Its steel's yield and ultimate strengths.
    pub strength: (Pascals, Pascals),
    /// How far its mass's centre is off its axis: its balance.
    pub unbalance: Meters,
    /// Its damping ratio in bending.
    pub damping: f64,
}

impl ShaftTube {
    /// A welded tube of S355 steel, balanced to 0.1 mm.
    #[must_use]
    pub const fn s355(outer: Meters, inner: Meters, length: Meters) -> Self {
        Self {
            diameters: (outer, inner),
            length,
            steel: (Pascals::new(210e9), KilogramsPerCubicMeter::new(7850.0)),
            strength: (Pascals::new(355e6), Pascals::new(490e6)),
            unbalance: Meters::new(1e-4),
            damping: 0.01,
        }
    }

    /// Its outer and inner radii, m.
    fn radii(&self) -> (f64, f64) {
        (0.5 * self.diameters.0.value(), 0.5 * self.diameters.1.value())
    }

    /// The torque its surface yields at.
    #[must_use]
    pub fn yields(&self) -> NewtonMeters {
        let (o, i) = self.radii();
        let j = 0.5 * core::f64::consts::PI * (o.powi(4) - i.powi(4));
        NewtonMeters::new(self.strength.0.value() / libm::sqrt(3.0) * j / o.max(1e-9))
    }

    /// The torque that twists it off.
    #[must_use]
    pub fn breaks(&self) -> NewtonMeters {
        let (o, i) = self.radii();
        let plastic = 2.0 * core::f64::consts::PI / 3.0 * (o.powi(3) - i.powi(3));
        NewtonMeters::new(0.6 * self.strength.1.value() * plastic)
    }

    /// Its first critical speed.
    #[must_use]
    pub fn critical(&self) -> RadiansPerSecond {
        let (o, i) = self.radii();
        let wave = core::f64::consts::PI / self.length.value().max(1e-6);
        let gyration = 0.5 * libm::sqrt(o * o + i * i);
        let sound = libm::sqrt(self.steel.0.value() / self.steel.1.value().max(1e-9));
        RadiansPerSecond::new(wave * wave * sound * gyration)
    }

    /// The bow it settles at turning at `rate`.
    #[must_use]
    pub fn bow(&self, rate: RadiansPerSecond) -> Meters {
        let r = rate.value().abs() / self.critical().value().max(1e-9);
        let (off, damped) = (1.0 - r * r, 2.0 * self.damping * r);
        let most = libm::sqrt(off * off + damped * damped).max(1e-9);
        Meters::new(self.unbalance.value() * r * r / most)
    }

    /// Its surface's bending stress at a bow of `bow`.
    #[must_use]
    pub fn bending(&self, bow: Meters) -> Pascals {
        let wave = core::f64::consts::PI / self.length.value().max(1e-6);
        Pascals::new(self.steel.0.value() * self.radii().0 * wave * wave * bow.value())
    }
}

/// How a shaft stands.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Whirling {
    /// Straight.
    #[default]
    Straight,
    /// Bowed enough to be felt: over a tenth of its yield.
    Shaking,
    /// Bent for good: its unbalance has grown by its set.
    Bent,
    /// Torn off.
    Gone,
}

/// A turning shaft's bow.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Whirl {
    tube: ShaftTube,
    bow: f64,
    bent: bool,
    gone: bool,
}

impl Whirl {
    /// A straight shaft.
    #[must_use]
    pub const fn new(tube: ShaftTube) -> Self {
        Self { tube, bow: 0.0, bent: false, gone: false }
    }

    /// Its tube, as it is now.
    #[must_use]
    pub const fn tube(&self) -> &ShaftTube {
        &self.tube
    }

    /// Holds it as `tube` from now on (a centre bearing gone, or put back), with the bow it has.
    pub const fn hold(&mut self, tube: ShaftTube) {
        self.tube = tube;
    }

    /// Its bow now.
    #[must_use]
    pub const fn bow(&self) -> Meters {
        Meters::new(self.bow)
    }

    /// A step of `dt` at `rate`, and how it then stands.
    pub fn step(&mut self, rate: RadiansPerSecond, dt: Seconds) -> Whirling {
        if self.gone {
            return Whirling::Gone;
        }
        let to = self.tube.bow(rate).value();
        let grows = self.tube.damping * self.tube.critical().value();
        self.bow += (to - self.bow) * (1.0 - libm::exp(-grows * dt.value()));
        let (yields, breaks) = (self.tube.strength.0.value(), self.tube.strength.1.value());
        let stress = self.tube.bending(Meters::new(self.bow)).value();
        if stress > yields {
            // The bow past its yield is set: from now on it is that much out of balance.
            let set = self.bow * (1.0 - yields / stress);
            self.tube.unbalance = Meters::new(self.tube.unbalance.value().max(set));
            self.bent = true;
        }
        self.gone = stress > breaks;
        match (self.gone, self.bent) {
            (true, _) => Whirling::Gone,
            (false, true) => Whirling::Bent,
            (false, false) if stress > 0.1 * yields => Whirling::Shaking,
            (false, false) => Whirling::Straight,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);

    /// A truck's prop shaft: 120 by 112 mm, 2.2 m between joints.
    fn prop() -> ShaftTube {
        ShaftTube::s355(Meters::new(0.120), Meters::new(0.112), Meters::new(2.2))
    }

    /// Its figures by hand: `J` = 4.910e-6 m⁴, so it yields at 16.8 kN·m; `T_u = 2π/3 · 294 MPa · (0.06³ − 0.056³)` =
    /// 24.9 kN·m; and `ω_c = (π/2.2)² · 5,172 · 0.04104` = 432.8 rad/s, 4,133 rpm. A bow of 1 mm at its middle is
    /// 25.7 MPa.
    #[test]
    fn a_prop_shafts_strength_and_critical_speed() {
        let s = prop();
        println!("{:?} {:?} {:?} {:?}", s.yields(), s.breaks(), s.critical(), s.bending(Meters::new(1e-3)));
        assert!((s.yields().value() / 16.77e3 - 1.0).abs() < 5e-3);
        assert!((s.breaks().value() / 24.87e3 - 1.0).abs() < 5e-3);
        assert!((s.critical().value() / 432.8 - 1.0).abs() < 2e-3);
        assert!((s.bending(Meters::new(1e-3)).value() / 25.7e6 - 1.0).abs() < 5e-3);
    }

    /// Run up through its critical speed over 10 s and on, it shakes and comes out straight; held there it bends, and once
    /// bent tears itself off; at 70 % of it, it runs for ever.
    #[test]
    fn it_lives_through_its_critical_speed_and_not_at_it() {
        let c = prop().critical().value();
        let mut quick = Whirl::new(prop());
        let mut worst = Whirling::Straight;
        for n in 0..2400_u32 {
            let s = quick.step(RadiansPerSecond::new(c * 1.6 * f64::from(n) / 2400.0), DT);
            if s != Whirling::Straight {
                worst = s;
            }
        }
        assert_eq!((worst, quick.step(RadiansPerSecond::new(1.6 * c), DT)), (Whirling::Shaking, Whirling::Straight));
        let mut calm = Whirl::new(prop());
        assert!((0..2400).all(|_| calm.step(RadiansPerSecond::new(0.7 * c), DT) == Whirling::Straight));
        let mut held = Whirl::new(ShaftTube { unbalance: Meters::new(4e-4), ..prop() });
        let ends = (1..4800_u32).find(|_| held.step(RadiansPerSecond::new(c), DT) == Whirling::Gone);
        println!("badly balanced and held there it tears off after {ends:?} steps");
        assert!(ends.is_some());
    }
}
