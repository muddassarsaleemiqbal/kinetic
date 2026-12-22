//! The steering wheel and pedals under a player's keys (`tyres-tracks-rail.md` §5.2). A key has two states and a hand and a
//! foot do not, so the keys ask and the cockpit moves as real hands and feet can. Nothing here touches the vehicle but
//! through its steering column and its pedals.
//!
//! - **A steering key held** turns the column toward its lock at 540° a second standing still, slowing as `e^(−v / 22.8 m/s)`
//!   to 160° at 100 km/h and never under 140: quick in a yard, steady on a motorway. The lock is the rack's own, at every speed.
//! - **Let go**, the column is free. What turns it back is what the tyres and the kingpins' trail put on it, less the
//!   friction of the column and rack, against the column's damping: it straightens up by itself on the move, winds on
//!   opposite lock in a slide, and stays where it was left when the vehicle stands.
//! - **A pedal key** pushes the pedal down through its first third in 0.07 s and the rest in 0.09, so a tap is a light
//!   touch; let go, its spring brings it up in 0.12 s.

use super::driver::LOCK;

/// The steering wheel's turn over the road wheels'.
const GEAR: f64 = 16.0;
/// The fastest hands turn it standing still, the slowest at speed, rad/s, and how fast the one falls to the other, m/s.
const QUICK: f64 = 9.424_8;
const STEADY: f64 = 2.443_5;
const EASES: f64 = 22.8;
/// A free column's friction, N·m, and damping, N·m·s/rad, at the wheel's rim side of the gear, a power-steered car's
/// (chosen within what Harrer and Pfeffer's *Steering Handbook*, 2017, gives: 1 to 3 N·m of rack and column friction, less what the
/// assistance takes off).
const RUBS: f64 = 0.8;
const DAMPS: f64 = 0.5;
/// How deep a tap goes, and how long that, the rest of the way down, and the whole way up take, s.
const TAP: f64 = 0.3;
const PRESSES: [f64; 2] = [0.07, 0.09];
const RISES: f64 = 0.12;

/// The column and the pedals where they are.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(super) struct Cockpit {
    /// The throttle and the brake, 0 up to 1 on the floor.
    pub pedals: [f64; 2],
}

/// The fastest hands turn the column at `speed`, rad/s.
fn quickness(speed: f64) -> f64 {
    (QUICK * libm::exp(-speed.abs() / EASES)).max(STEADY)
}

/// The front wheels' angle after `dt` with the steering key at `key` (−1 right to 1 left, 0 let go), from `steer`, both rad
/// to the left. `moment` is what the front wheels put on the steering at their kingpins, N·m, and `stiff` its stiffness
/// there, N·m/rad.
pub(super) fn column(steer: f64, key: f64, speed: f64, (moment, stiff): (f64, f64), dt: f64) -> f64 {
    let step = quickness(speed) * dt / GEAR;
    if key != 0.0 {
        return steer + (key.clamp(-1.0, 1.0) * LOCK - steer).clamp(-step, step);
    }
    let felt = moment / GEAR;
    let turns = felt.signum() * (felt.abs() - RUBS).max(0.0) / DAMPS;
    // The moment falls as the column gives, by its stiffness: taken at the step's end.
    let turned = turns * dt / (1.0 + stiff * dt / (GEAR * GEAR * DAMPS)) / GEAR;
    let most = QUICK * dt / GEAR;
    (steer + turned.clamp(-most, most)).clamp(-LOCK, LOCK)
}

impl Cockpit {
    /// Moves the throttle and the brake toward what the keys ask of them, 0 to 1 each, for `dt`.
    pub(super) fn press(&mut self, asked: [f64; 2], dt: f64) {
        for (pedal, asked) in self.pedals.iter_mut().zip(asked) {
            let down = if *pedal < TAP { TAP / PRESSES[0] } else { (1.0 - TAP) / PRESSES[1] };
            *pedal += (asked.clamp(0.0, 1.0) - *pedal).clamp(-dt / RISES, down * dt);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 1.0 / 240.0;

    /// 540° a second of the wheel is 33.75° of road wheel; at 100 km/h 160° is 10°; at 200 km/h it is 140°. A pedal is 30 %
    /// down after 0.07 s and on the floor after 0.16.
    #[test]
    fn keys_move_the_wheel_and_the_pedals_as_hands_and_feet_do() {
        let turned = |speed: f64| (column(0.0, 1.0, speed, (0.0, 1e4), DT) * GEAR / DT).to_degrees();
        assert!((turned(0.0) - 540.0).abs() < 0.1, "{}", turned(0.0));
        assert!((turned(27.78) - 160.0).abs() < 1.0, "{}", turned(27.78));
        assert!((turned(55.6) - 140.0).abs() < 0.1, "{}", turned(55.6));
        let mut feet = Cockpit::default();
        let mut after = |n: u32, asked: [f64; 2]| {
            for _ in 0..n {
                feet.press(asked, DT);
            }
            feet.pedals
        };
        let [tap, _] = after(17, [1.0, 0.0]);
        assert!((tap - 0.3).abs() < 0.03, "{tap}");
        let [floor, _] = after(23, [1.0, 0.0]);
        assert!((floor - 1.0).abs() < 1e-9, "{floor}");
        assert_eq!(after(30, [0.0, 0.0]), [0.0, 0.0]);
    }

    /// Let go standing still, friction holds the column against 10 N·m of the tyres' twist at the kingpins.
    #[test]
    fn a_free_column_stays_put_under_its_friction() {
        assert!((column(0.2, 0.0, 0.0, (-10.0, 2.8e4), DT) - 0.2).abs() < 1e-15);
        assert!(column(0.2, 0.0, 20.0, (-100.0, 2.8e4), DT) < 0.2);
    }
}
