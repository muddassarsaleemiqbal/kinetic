//! What a keyboard's or a mouse's driver does with the wheel and the pedals (`tyres-tracks-rail.md` §5.2): hands of a real
//! strength that turn the real wheel, and feet that take the time a pedal's travel takes. Nothing here turns a vehicle.

use core::f64::consts::PI;

use kn_units::{
    MetersPerSecond, NewtonMeterSecondsPerRadian, NewtonMeters, NewtonMetersPerRadian, Radians, RadiansPerSecond,
    Seconds,
};

/// The fastest hands wind a steering wheel at a stand and at speed, rad/s, and how fast the one falls to the other, m/s:
/// §5.2's 540 degrees a second, 160 at 100 km/h, and never under 140.
const QUICK: f64 = 3.0 * PI;
const STEADY: f64 = 140.0 / 180.0 * PI;
const EASES: f64 = 22.8;
/// What two hands turn a wheel with at most, N·m: 100 N each on a 190 mm rim (`person-motion-interaction.md` §3.4's 80 to
/// 120 N).
const STRONG: f64 = 38.0;
/// How stiffly they hold it where they want it, N·m/rad, and what they damp it by, N·m·s/rad: estimates for braced arms.
const GRIP: f64 = 60.0;
const DAMPS: f64 = 2.0;
/// What open hands leave on it as it runs back through them, N·m·s/rad: an estimate.
const LOOSE: f64 = 0.15;
/// How deep a tap on a pedal goes, and how long that, the rest of the way down and the whole way up take, s (§5.2: 0.12 to
/// 0.2 s).
const TAP: f64 = 0.3;
const PRESSES: [f64; 2] = [0.07, 0.09];
const RISES: f64 = 0.12;

/// What the driver asks of the wheel.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum Ask {
    /// Nothing: it runs back through open hands.
    #[default]
    Loose,
    /// A key held: turned on to the left (`1`) or the right (`−1`), or anything between.
    Turn(f64),
    /// Held at this angle, as a mouse gives it ([`mouse`]).
    Hold(Radians),
}

/// Hands on a wheel: their torque on it now, positive to the left, and how much less of it each radian and each radian a
/// second further that way.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Grip {
    /// The torque now.
    pub torque: NewtonMeters,
    /// Its stiffness, none where they can do no more.
    pub stiffness: NewtonMetersPerRadian,
    /// Its damping.
    pub damping: NewtonMeterSecondsPerRadian,
}

impl Grip {
    /// A torque and nothing else.
    #[must_use]
    pub fn steady(torque: NewtonMeters) -> Self {
        Self { torque, ..Self::default() }
    }
}

/// The driver's hands: where they want the wheel.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hands {
    wants: f64,
}

/// The fastest hands turn the wheel at `speed` on the road.
#[must_use]
pub fn quickness(speed: MetersPerSecond) -> RadiansPerSecond {
    RadiansPerSecond::new((QUICK * libm::exp(-speed.value().abs() / EASES)).max(STEADY))
}

impl Hands {
    /// The hands' torque on a wheel at `angle` turning at `rate`, for what is asked over `step` at `speed` on the road.
    pub fn turn(
        &mut self,
        ask: Ask,
        (angle, rate): (Radians, RadiansPerSecond),
        speed: MetersPerSecond,
        step: Seconds,
    ) -> Grip {
        let most = quickness(speed).value() * step.value();
        let (at, rate, was) = (angle.value(), rate.value(), self.wants);
        match ask {
            Ask::Loose => {
                self.wants = at;
                return grip(-LOOSE * rate, (0.0, LOOSE));
            }
            Ask::Turn(way) => self.wants += way.clamp(-1.0, 1.0) * most,
            Ask::Hold(asked) => self.wants += (asked.value() - self.wants).clamp(-most, most),
        }
        // Hands get no further ahead of the wheel than they can push it from: on its stops they do not wind up.
        let ahead = STRONG / GRIP;
        self.wants = self.wants.clamp(at - ahead, at + ahead);
        // Arms go with the wheel they turn: they damp it only from the way they mean it to go.
        let goes = (self.wants - was) / step.value();
        grip(GRIP * (self.wants - at) + DAMPS * (goes - rate), (GRIP, DAMPS))
    }
}

/// Hands that would give `torque`, as far as they are strong.
fn grip(torque: f64, (stiffness, damping): (f64, f64)) -> Grip {
    if torque.abs() >= STRONG {
        return Grip::steady(NewtonMeters::new(STRONG.copysign(torque)));
    }
    Grip {
        torque: NewtonMeters::new(torque),
        stiffness: NewtonMetersPerRadian::new(stiffness),
        damping: NewtonMeterSecondsPerRadian::new(damping),
    }
}

/// The angle a mouse `off` its middle asks for, `−1` to `1`, of a wheel that turns `lock` either way: nothing within `dead`,
/// and past it `curve` 1 straight or more for a finer middle.
#[must_use]
pub fn mouse(off: f64, lock: Radians, (dead, curve): (f64, f64)) -> Radians {
    let past = ((off.abs() - dead) / (1.0 - dead)).clamp(0.0, 1.0);
    Radians::new(lock.value() * libm::pow(past, curve).copysign(off))
}

/// A foot on a pedal: how far down it is, 0 to 1.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Foot(pub f64);

impl Foot {
    /// Moves toward `asked` for `step`.
    pub fn press(&mut self, asked: f64, step: Seconds) {
        let asked = asked.clamp(0.0, 1.0);
        let dt = step.value();
        if asked > self.0 {
            let rate = if self.0 < TAP { TAP / PRESSES[0] } else { (1.0 - TAP) / PRESSES[1] };
            self.0 = (self.0 + rate * dt).min(asked);
        } else {
            self.0 = (self.0 - dt / RISES).max(asked);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: Seconds = Seconds::new(1.0 / 240.0);

    /// Hands on a wheel of 0.035 kg·m² with `load` on it, N·m/rad, and 0.2 N·m·s/rad of drag, for `n` steps: where it ends
    /// and the most it turned at.
    fn drive(ask: Ask, speed: f64, load: f64, n: u32, from: f64) -> (f64, f64) {
        let (mut hands, mut at, mut rate, mut most) = (Hands { wants: from }, from, 0.0_f64, 0.0_f64);
        for _ in 0..n {
            let t = hands.turn(ask, (Radians::new(at), RadiansPerSecond::new(rate)), MetersPerSecond::new(speed), DT);
            rate += (t.torque.value() - load * at - 0.2 * rate) / 0.035 * DT.value();
            at += rate * DT.value();
            most = most.max(rate.abs());
        }
        (at, most)
    }

    #[test]
    fn hands_wind_quickly_parked_and_steadily_at_speed() {
        // A second of the key: 540° parked and 160° at 100 km/h.
        let [parked, fast] = [0.0, 100.0 / 3.6].map(|v| drive(Ask::Turn(1.0), v, 0.0, 240, 0.0).0.to_degrees());
        assert!((parked - 540.0).abs() < 25.0 && (fast - 160.0).abs() < 8.0, "{parked} {fast}");
        // Against a load past their strength they stand: 38 N·m on 20 N·m/rad.
        let (stood, _) = drive(Ask::Turn(1.0), 0.0, 20.0, 960, 0.0);
        assert!((stood - 1.9).abs() < 0.1, "{stood}");
        // Let go, the wheel runs back by itself.
        let (back, _) = drive(Ask::Loose, 20.0, 2.0, 240, 1.0);
        assert!(back.abs() < 0.1, "{back}");
        let (held, _) = drive(Ask::Hold(Radians::new(0.5)), 20.0, 2.0, 240, 0.0);
        assert!((held - 0.5 * 60.0 / 62.0).abs() < 1e-3, "{held}");
    }

    #[test]
    fn a_mouse_and_a_foot() {
        let lock = Radians::new(8.0);
        assert!(
            mouse(0.02, lock, (0.03, 1.5)).value() == 0.0
                && (mouse(-1.0, lock, (0.03, 1.5)).value() + 8.0).abs() < 1e-12
        );
        assert!((mouse(0.515, lock, (0.03, 2.0)).value() - 2.0).abs() < 1e-9);
        let mut foot = Foot::default();
        let steps = (1..=240).find(|_| {
            foot.press(1.0, DT);
            foot.0 >= 1.0
        });
        let took = f64::from(steps.unwrap()) / 240.0;
        assert!((0.12..=0.21).contains(&took), "{took}");
        // A tap of 50 ms is a light one.
        let mut foot = Foot::default();
        (0..12).for_each(|_| foot.press(1.0, DT));
        assert!((foot.0 - 0.3 * 0.05 / 0.07).abs() < 1e-9);
    }
}
