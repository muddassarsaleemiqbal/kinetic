//! Hydropneumatic struts: a cylinder standing on oil, its spring the gas in an accumulator and its damper the orifice between
//! them, as under a mobile crane's axles (`catalogue/suspension-steering.md`, `hydropneumatic_strut`) and, as an oleo leg, under an
//! aeroplane's nose (`catalogue/aero.md`, `landing_gear`).

use core::f64::consts::PI;

use kn_units::{CubicMeters, Meters, MetersPerSecond, Newtons, Pascals, Seconds, SquareMeters};

use crate::Push;

const AIR: f64 = 101_325.0;
/// Hydraulic oil's density, kg/m³, and how hard it is squeezed, Pa.
const DENSITY: f64 = 870.0;
const BULK: f64 = 1.4e9;
const JET: f64 = 0.6;

/// A strut and what stands in it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Strut {
    /// Its bore.
    pub bore: Meters,
    /// Its stroke.
    pub stroke: Meters,
    /// Its accumulator's gas's pressure over a vacuum with no oil in it.
    pub precharge: Pascals,
    /// Its volume then.
    pub gas: CubicMeters,
    /// The orifice between the two.
    pub orifice: SquareMeters,
    /// The oil in the accumulator with the strut all the way out: what a levelling valve lets in and out.
    pub oil: CubicMeters,
    /// Locked, how far in it stood when it was: its own oil carries it.
    pub locked: Option<Meters>,
}

impl Strut {
    fn area(&self) -> f64 {
        0.25 * PI * self.bore.value() * self.bore.value()
    }

    /// Its gas pushed in by `squeezed` from all the way out: its pressure, and how fast that rises, Pa/m. Its gas gets no
    /// heat from its shell within a bounce, `p V^1.4`.
    fn charge(&self, squeezed: f64) -> (f64, f64) {
        let (area, room) = (self.area(), self.gas.value());
        let oil = self.oil.value() + area * squeezed;
        // An accumulator with no oil left holds its bag on its own foot: the strut hangs free.
        if oil <= 0.0 {
            return (AIR, 0.0);
        }
        let left = (room - oil).max(0.02 * room);
        let pressure = self.precharge.value() * libm::pow(room / left, 1.4);
        (pressure, 1.4 * pressure * area / left)
    }

    /// Its push, squeezed by `squeezed` from all the way out and closing at `closing`.
    #[must_use]
    pub fn push(&self, squeezed: Meters, closing: MetersPerSecond) -> Push {
        let area = self.area();
        let (x, v) = (squeezed.value(), closing.value());
        if let Some(at) = self.locked {
            // The column of oil under its piston carries it, about where it was shut in.
            let (held, _) = self.charge(at.value());
            let column = (self.stroke.value() - at.value()).max(0.1 * self.stroke.value());
            let stiffness = BULK * area / column;
            let force = ((held - AIR) * area + stiffness * (x - at.value())).max(-AIR * area);
            return Push { force, stiffness, damping: 0.0 };
        }
        let (pressure, rises) = self.charge(x);
        let through = area * v.abs() / (JET * self.orifice.value());
        let drop = 0.5 * DENSITY * through * through;
        // Out faster than its oil follows, it pulls no harder than a vacuum.
        let held = if v > 0.0 { drop } else { -drop.min(pressure) };
        let damping = if v <= 0.0 && drop > pressure { 0.0 } else { 2.0 * drop / v.abs().max(1e-3) * area };
        Push { force: (pressure - AIR + held) * area, stiffness: rises * area, damping }
    }

    /// Settles it on a tyre of `tyre`, N/m, that `pressed` of squeeze is shared with, `was` how far in it stood a step of `step` before: how far
    /// in it stands now, and what the two carry. All the way in or out, the tyre has the rest to itself.
    #[must_use]
    pub fn settles(&self, was: Meters, pressed: Meters, tyre: f64, step: Seconds) -> (Meters, Newtons) {
        let (was, pressed, dt) = (was.value(), pressed.value(), step.value().max(1e-9));
        let on = |x: f64| tyre * (pressed - x).max(0.0);
        let (mut low, mut high) = (0.0, self.stroke.value());
        for _ in 0..40 {
            let mid = 0.5 * (low + high);
            if self.push(Meters::new(mid), MetersPerSecond::new((mid - was) / dt)).force < on(mid) {
                low = mid;
            } else {
                high = mid;
            }
        }
        (Meters::new(low), Newtons::new(on(low)))
    }

    /// Locks it where it stands, `squeezed` from all the way out, or lets it go.
    pub fn lock(&mut self, at: Option<Meters>) {
        self.locked = at;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_strut_is_soft_on_its_gas_and_stands_when_locked() {
        // 100 mm on 1.5 l at 50 bar, half in: 0.0015 / (0.0015 − 0.7854e-3)^1.4.
        let mut s = Strut {
            bore: Meters::new(0.1),
            stroke: Meters::new(0.2),
            precharge: Pascals::new(5e6),
            gas: CubicMeters::new(1.5e-3),
            orifice: SquareMeters::new(6e-5),
            oil: CubicMeters::new(0.0),
            locked: None,
        };
        let (half, still) = (Meters::new(0.1), MetersPerSecond::new(0.0));
        let p = s.push(half, still);
        let pressure = 5e6 * libm::pow(1.5 / 0.7146, 1.4);
        assert!((p.force / ((pressure - 101_325.0) * 7.854e-3) - 1.0).abs() < 1e-3, "{}", p.force);
        let by = 1e-5;
        let slope =
            (s.push(Meters::new(0.1 + by), still).force - s.push(Meters::new(0.1 - by), still).force) / (2.0 * by);
        assert!((slope / p.stiffness - 1.0).abs() < 1e-4);
        // Its orifice at 0.1 m/s: ½ ρ (A v / (C_d A_o))² = 207 kPa on its bore, 1.63 kN either way.
        let held = [0.1, -0.1].map(|v| s.push(half, MetersPerSecond::new(v)).force - p.force);
        assert!((held[0] - 1_626.0).abs() < 5.0 && (held[1] + held[0]).abs() < 1e-6, "{held:?}");
        // Locked it stands where it stood, a hundred times as stiff.
        s.lock(Some(half));
        let l = s.push(half, still);
        assert!(
            (l.force - p.force).abs() < 1e-6 && l.stiffness > 50.0 * p.stiffness,
            "{} {}",
            l.stiffness,
            p.stiffness
        );
        // Pulled out faster than its oil follows, it pulls no harder than a vacuum.
        s.lock(None);
        assert!((s.push(half, MetersPerSecond::new(-5.0)).force + 101_325.0 * 7.854e-3).abs() < 1.0);
    }

    /// An oleo leg of 64 mm at 3.1 bar over a tyre of 120 kN/m, 250 kg dropped on it at 2 m/s. With an orifice too wide to hold it back it is a
    /// spring: at its deepest the gas's work and the tyre's hold all the fall's, by hand from `p V^1.4`. With its own it stops far short of
    /// that, bounces a third as high at most, and stands where its gas carries the 250 kg.
    #[test]
    fn an_oleo_leg_takes_a_landing_in_its_gas_and_its_orifice() {
        let leg = Strut {
            bore: Meters::new(0.064),
            stroke: Meters::new(0.2),
            precharge: Pascals::new(4.1e5),
            gas: CubicMeters::new(8.5e-4),
            orifice: SquareMeters::new(6.7e-5),
            oil: CubicMeters::new(0.0),
            locked: None,
        };
        let (mass, tyre, dt) = (250.0, 1.2e5, 1.0 / 2400.0);
        let drop = |leg: &Strut, seconds: f64| {
            let (mut x, mut v, mut inside, mut out) = (0.0_f64, 2.0_f64, Meters::new(0.0), Vec::new());
            let mut t = 0.0;
            while t < seconds {
                let (now, force) = leg.settles(inside, Meters::new(x.max(0.0)), tyre, Seconds::new(dt));
                inside = now;
                v += (9.806_65 - force.value() / mass) * dt;
                x += v * dt;
                t += dt;
                out.push((x, inside.value(), force.value()));
            }
            out
        };
        let deepest = |run: &[(f64, f64, f64)]| run.iter().fold((0.0, 0.0, 0.0), |a, b| if b.0 > a.0 { *b } else { a });
        let open = drop(&Strut { orifice: SquareMeters::new(1.0), ..leg }, 0.5);
        let (x, inside, force) = deepest(&open);
        let left = 1.0 - leg.area() * inside / 8.5e-4;
        let gas = 4.1e5 * 8.5e-4 / 0.4 * (libm::pow(left, -0.4) - 1.0) - AIR * leg.area() * inside;
        let (held, fallen) = (gas + 0.5 * force * force / tyre, 0.5 * mass * 4.0 + mass * 9.806_65 * x);
        println!("{x} m, {inside} of it the leg's, {force} N: {held} J of {fallen}");
        assert!((held / fallen - 1.0).abs() < 0.02, "{held} J of {fallen}");

        let run = drop(&leg, 3.0);
        let (damped, ..) = deepest(&run);
        let low = run.iter().position(|r| r.0 >= damped).unwrap_or(0);
        let up = run.iter().skip(low).map(|r| r.0).fold(f64::INFINITY, f64::min);
        let (rests, stands, force) = run.last().copied().unwrap_or_default();
        println!("{damped} m deep, back to {up}, rests at {rests}, {stands} the leg's, on {force} N");
        assert!(damped < 0.9 * x && up > -0.07, "{damped} m deep, back to {up}");
        let carries = leg.push(Meters::new(stands), MetersPerSecond::new(0.0)).force;
        // The last of its swing dies slowly, its orifice holding by the square of its speed.
        assert!(
            (carries - mass * 9.806_65).abs() < 100.0 && (force - carries).abs() < 100.0,
            "{carries} and {force} N"
        );
    }
}
