//! A spring brake: a truck's service chamber ([`Diaphragm`]) with a parking chamber behind it on the same pushrod, whose
//! power spring puts the brake on when its air is let out, by the driver or by a burst line (Limpert, *Brake Design and
//! Safety*, 3rd ed., ch. 6; 49 CFR §571.121 S5.6). Air holds the spring back; so a vehicle that has lost its air is
//! braked, not free.
//!
//! The spring's piston pushes the rod where the spring is stronger than the air on it, and stands off it where it is
//! not. The rod's stroke `x` is where all of it balances:
//!
//! `p_s A_s + max(S₀ − k x − p_h A_h, 0) = F₀ + k_r x + k_b max(x − x_c, 0)`, held to `0 ≤ x ≤ stroke`,
//!
//! `p_s` the service air and `p_h` the hold-off air. Both ways add: a driver who parks with a foot on the pedal loads the
//! drum with the two together (compounding). The piston's own place is the rod's where it pushes it, and else where the
//! spring and the air on it balance, and the hold-off volume follows it.

use kn_net_core::stamp::{add, at};
use kn_net_core::{Ctx, Element, Node};
use kn_units::{Kelvin, Meters, Newtons, Pascals, SquareMeters};

use super::air::Gas;
use super::chamber::Diaphragm;
use super::receiver::Walls;
use super::space::Space;

/// A parking chamber's piston and power spring.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PowerSpring {
    /// The piston's area, on which the hold-off air pushes.
    pub area: SquareMeters,
    /// The spring's force fully caged, and what it loses a metre as it opens.
    pub spring: (Newtons, f64),
}

impl PowerSpring {
    /// One behind a type 30 chamber (a 30/30): 9.5 kN caged and 64 N/mm, on 30 square inches, so 4.9 bar holds it off and
    /// it parks with 7 kN at 39 mm (typical figures, not one maker's).
    #[must_use]
    pub fn of_type(size: f64) -> Self {
        let share = size / 30.0;
        Self { area: SquareMeters::new(size * 0.0254 * 0.0254), spring: (Newtons::new(9_500.0 * share), 64e3 * share) }
    }

    /// The air pressure that just holds the spring caged.
    #[must_use]
    pub fn hold_off(&self) -> Pascals {
        Pascals::new(self.spring.0.value() / self.area.value())
    }
}

/// Where a spring brake's rod and piston stand at two pressures, and how they move with them.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
struct Stand {
    /// The rod's stroke, m, and its slopes in the service and hold-off pressures.
    rod: [f64; 3],
    /// The spring piston's travel and slopes, the same.
    piston: [f64; 3],
}

/// A spring brake at two nodes: its service chamber's and its hold-off chamber's.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SpringBrake {
    terminals: [Node; 2],
    service: Diaphragm,
    parking: PowerSpring,
    /// The two chambers' volumes at their smallest, m³.
    dead: [f64; 2],
    space: [Space; 2],
    pressure: [f64; 2],
    stroke: f64,
}

impl SpringBrake {
    /// A spring brake of `service` and `parking`, its service air at one node and its hold-off air at the other, both at
    /// the atmosphere, so parked; its `gas` behind `walls` at `around`. Each chamber's smallest volume is a centimetre
    /// of its area.
    #[must_use]
    pub fn new(
        [service_air, hold_off]: [Node; 2],
        (service, parking): (Diaphragm, PowerSpring),
        gas: Gas,
        walls: Walls,
        around: Kelvin,
    ) -> Self {
        let dead = [0.01 * service.area.value(), 0.01 * parking.area.value()];
        let mut brake = Self {
            terminals: [service_air, hold_off],
            service,
            parking,
            dead,
            space: dead.map(|v| Space::new(v, gas, walls, around.value())),
            pressure: [0.0; 2],
            stroke: 0.0,
        };
        let stand = brake.stand([0.0; 2]);
        brake.stroke = stand.rod[0];
        let volumes = brake.volumes(&stand).map(|v| v[0]);
        for (space, v) in brake.space.iter_mut().zip(volumes) {
            space.place(v);
        }
        brake
    }

    /// Its pushrod's stroke at the last commit.
    #[must_use]
    pub fn stroke(&self) -> Meters {
        Meters::new(self.stroke)
    }

    /// The force its pushrod puts on the slack adjuster at the last commit.
    #[must_use]
    pub fn push(&self) -> Newtons {
        Newtons::new(self.service.push(self.stroke))
    }

    /// Its service and hold-off gauge pressures at the last commit.
    #[must_use]
    pub fn pressures(&self) -> [Pascals; 2] {
        self.pressure.map(Pascals::new)
    }

    /// Where it stands at service and hold-off gauge pressures: along the pieces of its balance, which falls steadily
    /// with the stroke, to the one it crosses nothing on.
    fn stand(&self, [ps, ph]: [f64; 2]) -> Stand {
        let (s, p) = (&self.service, &self.parking);
        let (a, held) = (s.area.value(), p.area.value());
        let (stroke, clear) = (s.stroke.value(), s.clearance.value());
        let ((preload, rate), (caged, k)) = (s.spring, p.spring);
        // Where the spring alone would stand against its air, and its slope in the air.
        let alone = (caged.value() - ph * held) / k;
        let mut x = 0.0;
        let mut slopes = [0.0; 2];
        // At most three pieces: the linings meet the drum, the spring runs out.
        for _ in 0..3 {
            let (pushes, touches) = (x < alone, x >= clear);
            let stiff = rate + if touches { s.foundation } else { 0.0 } + if pushes { k } else { 0.0 };
            let spring = if pushes { caged.value() - ph * held } else { 0.0 };
            let drum = if touches { s.foundation * clear } else { 0.0 };
            let to = (ps * a + spring - preload.value() + drum) / stiff;
            slopes = [a / stiff, if pushes { -held / stiff } else { 0.0 }];
            // The piece's end: the first of the drum and the spring's own reach still ahead.
            let end = [(!touches).then_some(clear), pushes.then_some(alone)]
                .into_iter()
                .flatten()
                .fold(f64::INFINITY, kn_math::det::min);
            if to <= x {
                if x <= 0.0 {
                    slopes = [0.0; 2];
                }
                break;
            }
            if to <= end {
                x = to;
                break;
            }
            x = end;
        }
        if x >= stroke {
            (x, slopes) = (stroke, [0.0; 2]);
        }
        let rod = [x, slopes[0], slopes[1]];
        let piston = if alone >= x {
            rod
        } else if alone > 0.0 {
            [alone, 0.0, -held / k]
        } else {
            [0.0; 3]
        };
        Stand { rod, piston }
    }

    /// The two chambers' volumes, and their slopes in the two pressures.
    fn volumes(&self, stand: &Stand) -> [[f64; 3]; 2] {
        let (a, held) = (self.service.area.value(), self.parking.area.value());
        let reach = self.service.stroke.value();
        let [x, xs, xh] = stand.rod;
        let [y, ys, yh] = stand.piston;
        [[self.dead[0] + a * x, a * xs, a * xh], [self.dead[1] + held * (reach - y), -held * ys, -held * yh]]
    }
}

impl Element<f64> for SpringBrake {
    fn terminals(&self) -> &[Node] {
        &self.terminals
    }

    fn nonlinear(&self) -> bool {
        true
    }

    fn stores(&self) -> bool {
        true
    }

    fn eval(&self, ctx: &Ctx, v: &[f64], flows: &mut [f64], jac: &mut [f64]) {
        let p = [at(v, 0), at(v, 1)];
        let volumes = self.volumes(&self.stand(p));
        for (i, ((space, [volume, by_service, by_hold]), &pressure)) in
            self.space.iter().zip(volumes).zip(&p).enumerate()
        {
            let (m, by_pressure, by_volume) = space.flow(pressure, volume, ctx.dt.value());
            add(flows, i, m);
            add(jac, 2 * i, by_volume * by_service);
            add(jac, 2 * i + 1, by_volume * by_hold);
            add(jac, 3 * i, by_pressure);
        }
    }

    fn commit(&mut self, ctx: &Ctx, v: &[f64]) {
        self.pressure = [at(v, 0), at(v, 1)];
        let stand = self.stand(self.pressure);
        self.stroke = stand.rod[0];
        let volumes = self.volumes(&stand);
        for ((space, volume), &p) in self.space.iter_mut().zip(volumes).zip(&self.pressure) {
            space.commit(p, volume[0], ctx.dt.value());
        }
    }
}
