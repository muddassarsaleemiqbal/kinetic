//! A motor from its rating plate and its catalogue line (`machines-electric.md` §3.1; `PLAN.md` §24.1, "real data in, real behaviour
//! out"): the double-cage circuit that runs at the plate's speed with its efficiency and power factor, and starts and pulls out
//! with its current and torques.
//!
//! **What follows at once.** The rated current from the power, the efficiency and the power factor; the losses from the
//! efficiency; the rotor's from the slip. What is left of them is the stator's copper and what the motor loses whatever it does
//! (its core, its bearings and its fan), and the magnetising reactance is what the power factor leaves for it.
//!
//! **What is searched for.** The stator's leakage, both cages and how that rest of the losses is split: six numbers against
//! four (the rated torque, the pull-out torque, the locked-rotor current and torque). The two over are held near what motors
//! have by a weak pull: the stator leaks 7 % of its rated impedance, the outer cage as much and the inner one twice that. Pedra and Córcoles
//! ("Estimation of induction motor double-cage model parameters from manufacturer data", *IEEE Trans. Energy Conversion*
//! 19(2), 2004) set the first as an equality and tie the stator's resistance to the cage's; Newton's method then fails for most
//! catalogue motors. Here Levenberg and Marquardt's damped least squares works on the numbers' logarithms, so none turns
//! negative, and a plate that no such circuit has (a small motor's, whose iron saturates as it starts) gets the nearest one
//! and [`FittedMotor::miss`] says how near.

use kn_math::Complex;
use kn_math::det::{exp, ln, max, sqrt};
use kn_units::{Amps, Hertz, Kelvin, NewtonMeters, Ohms, RadiansPerSecond, Volts, Watts};

use super::{Cage, InductionMotor, MotorCircuit, cage_factor, copper_factor};
use kn_net_core::Node;

/// The share of its losses at full load that its bearings and fan take (estimate; with [`STATOR`] it gives twelve catalogue
/// motors' efficiency at half and three-quarter load within a point).
const DRAG: f64 = 0.05;
/// Its stator copper's share of what the drag and the cage leave of the losses, where the search starts, and its bounds.
const STATOR: f64 = 0.75;
const SHARES: (f64, f64) = (0.65, 0.95);
/// The stator's leakage reactance over the rated impedance, where the search starts.
const LEAKS: f64 = 0.07;
/// How weakly the stator's leakage is pulled to [`LEAKS`], the outer cage's to the stator's, the inner one's to twice that, and
/// the share to [`STATOR`]: a factor of e in one counts as much as this error in a torque.
const PULLS: [f64; 4] = [0.01, 0.003, 0.003, 0.01];
/// The numbers searched for, and the errors they are judged by.
const UNKNOWNS: usize = 6;
const ERRORS: usize = 8;

/// What a motor's plate and its maker's catalogue say of it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MotorPlate {
    /// Its rated power at the shaft.
    pub power: Watts,
    /// Its voltage, line to line.
    pub volts: Volts,
    /// The supply's frequency.
    pub frequency: Hertz,
    /// Its speed at full load.
    pub speed: RadiansPerSecond,
    /// Its efficiency at full load, 0 to 1.
    pub efficiency: f64,
    /// Its power factor at full load, 0 to 1.
    pub power_factor: f64,
    /// The current it draws with its rotor locked, over its rated current (`I_s/I_n`).
    pub start_current: f64,
    /// Its torque with its rotor locked, over its rated torque (`T_l/T_n`).
    pub start_torque: f64,
    /// Its most torque, over its rated torque (`T_b/T_n`).
    pub peak_torque: f64,
}

/// A motor found from its plate.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FittedMotor {
    /// Its star-equivalent circuit per phase ([`MotorCircuit::delta_from_star`] for a delta).
    pub circuit: MotorCircuit,
    /// What its bearings and its fan hold back at its rated speed, which the circuit's air-gap torque has in it.
    pub drag: NewtonMeters,
    /// Its stator copper's, its cages' and its core's loss at full load, which with the drag's are all of them.
    pub losses: [Watts; 3],
    /// The furthest of its torque at the plate's speed, its most torque, its starting current and its starting torque from the
    /// plate's, as a share.
    pub miss: f64,
}

/// What it does at one slip.
#[derive(Clone, Copy, Debug)]
struct Point {
    /// The current, A.
    current: f64,
    /// The air-gap torque, N·m.
    torque: f64,
}

/// The plate worked through as far as it goes without a search.
#[derive(Clone, Copy, Debug)]
struct Known {
    plate: MotorPlate,
    /// The phase voltage and the rated current's phasor against it.
    volts: f64,
    rated: Complex,
    /// The field's speed, rad/s, and the slip at full load.
    field: f64,
    slip: f64,
    /// Pole pairs.
    pairs: u8,
    /// The rated and the drag's torque, N·m.
    torque: f64,
    drag: f64,
    /// The losses left for the stator's copper and the core, W.
    left: f64,
    /// The resistances' factors at the temperature the plate holds at.
    hot: (f64, f64),
}

impl MotorPlate {
    /// Its rated current.
    #[must_use]
    pub fn current(&self) -> Amps {
        Amps::new(self.power.value() / (self.efficiency * sqrt(3.0) * self.volts.value() * self.power_factor))
    }

    /// The motor that runs as the plate says with its windings and its cage at `at` (a plate's figures are a warm motor's:
    /// some 80 to 100 °C). `None` for a plate that contradicts itself: a number that cannot be, a speed no field gives, or an
    /// efficiency its own slip already rules out.
    #[must_use]
    pub fn fit(&self, at: Kelvin) -> Option<FittedMotor> {
        let known = Known::of(self, at)?;
        // Per unit of its rated impedance, from three guesses at the stator's leakage.
        let whole = known.volts / known.rated.abs();
        let cage = known.slip * whole;
        let (low, high) = SHARES;
        let split = (STATOR - low) / (high - low);
        let best = [LEAKS, 0.04, 0.12]
            .into_iter()
            .map(|leaks| {
                let x = leaks * whole;
                let from = [x, 1.1 * cage, 2.0 * x, 6.0 * cage, x, split / (1.0 - split)].map(ln);
                known.search(from)
            })
            .min_by(|a, b| a.1.total_cmp(&b.1))?
            .0;
        let circuit = known.circuit(&best)?;
        let [a, b, c, d] = known.misses(&circuit);
        let miss = [a, b, c, d].into_iter().map(|e| (exp(e) - 1.0).abs()).fold(0.0, max);
        let cage = known.slip * (known.torque + known.drag) * known.field;
        let copper = 3.0 * known.rated.norm_sqr() * circuit.r1.value() * known.hot.0;
        let losses = [copper, cage, known.left - copper].map(Watts::new);
        Some(FittedMotor { circuit, drag: NewtonMeters::new(known.drag), losses, miss })
    }
}

impl Known {
    fn of(plate: &MotorPlate, at: Kelvin) -> Option<Self> {
        let share = |x: f64| x > 0.0 && x < 1.0;
        let (power, speed) = (plate.power.value(), plate.speed.value());
        let more = [plate.start_current, plate.start_torque, plate.peak_torque, power, speed, plate.volts.value()];
        if !(share(plate.efficiency) && share(plate.power_factor)) || more.iter().any(|x| !(*x > 0.0 && x.is_finite()))
        {
            return None;
        }
        // The most pole pairs whose field still leads the shaft.
        let electrical = core::f64::consts::TAU * plate.frequency.value();
        let pairs = (1_u8..=60).rev().find(|p| electrical / f64::from(*p) > speed)?;
        let field = electrical / f64::from(pairs);
        let slip = 1.0 - speed / field;
        let volts = plate.volts.value() / sqrt(3.0);
        let current = plate.current().value();
        let lags = sqrt(1.0 - plate.power_factor * plate.power_factor);
        let lost = power / plate.efficiency - power;
        let drag = DRAG * lost;
        let left = lost - drag - slip * (power + drag) / (1.0 - slip);
        (left > 0.0).then(|| Self {
            plate: *plate,
            volts,
            rated: Complex::new(plate.power_factor, -lags).scale(current),
            field,
            slip,
            pairs,
            torque: power / speed,
            drag: drag / speed,
            left,
            hot: (copper_factor(at), cage_factor(at)),
        })
    }

    /// The circuit the numbers `x` stand for, with the core loss and the magnetising reactance the plate then leaves; `None` if it
    /// leaves none.
    fn circuit(&self, x: &[f64; UNKNOWNS]) -> Option<MotorCircuit> {
        let [x1, ri, xi, ro, xo, odds] = x.map(exp);
        let (low, high) = SHARES;
        let copper = (low + (high - low) * odds / (1.0 + odds)) * self.left;
        let r1 = copper / (3.0 * self.rated.norm_sqr());
        let ohms = |o: f64| Ohms::new(o);
        let mut circuit = MotorCircuit {
            r1: ohms(r1 / self.hot.0),
            x1: ohms(x1),
            r2: ohms(ri / self.hot.1),
            x2: ohms(xi),
            outer: Some(Cage { r: ohms(ro / self.hot.1), x: ohms(xo) }),
            xm: ohms(1.0),
            rc: None,
            poles: 2 * self.pairs,
            rated: RadiansPerSecond::new(self.field * f64::from(self.pairs)),
        };
        // At full load: the air gap's voltage, and what of its current is neither the core's nor the rotor's.
        let gap = Complex::real(self.volts) - self.rated * Complex::new(r1, x1);
        let square = gap.norm_sqr();
        let (r, xs) = circuit.rotor(self.slip, self.hot.1);
        let rotor = Complex::real(self.slip) / Complex::new(r, self.slip * xs);
        let field = (gap * self.rated.conj()).im / square + rotor.im;
        circuit.rc = Some(ohms(3.0 * square / (self.left - copper)));
        circuit.xm = ohms(1.0 / field);
        (field > 0.0 && circuit.xm.value().is_finite()).then_some(circuit)
    }

    /// What `motor` does at `slip` on the plate's supply.
    fn at(&self, motor: &InductionMotor, slip: f64) -> Point {
        let s = motor.sequence(slip, motor.circuit.rated.value());
        let gap = (s.gap.scale(self.volts)).norm_sqr();
        Point { current: self.volts * s.y.abs(), torque: 3.0 * gap * s.rotor.re / self.field }
    }

    fn motor(&self, circuit: &MotorCircuit) -> InductionMotor {
        let mut motor = InductionMotor::new([Node::REFERENCE; 6], *circuit);
        (motor.hot, motor.hot_cage) = self.hot;
        motor
    }

    /// The logarithms of its rated torque, its most torque, its starting current and its starting torque over the plate's.
    fn misses(&self, circuit: &MotorCircuit) -> [f64; 4] {
        let motor = self.motor(circuit);
        let locked = self.at(&motor, 1.0);
        let shaft = |torque: f64| max(torque - self.drag, 1e-3 * self.torque) / self.torque;
        [
            ln(shaft(self.at(&motor, self.slip).torque)),
            ln(shaft(self.most(&motor)) / self.plate.peak_torque),
            ln(locked.current / (self.plate.start_current * self.rated.abs())),
            // Standing still its bearings and fan take nothing.
            ln(locked.torque / (self.plate.start_torque * self.torque)),
        ]
    }

    /// The most torque it has between full load's slip and standstill: the best of a row of slips, closed in on by golden
    /// sections.
    fn most(&self, motor: &InductionMotor) -> f64 {
        const ROW: u8 = 24;
        const GOLDEN: f64 = 0.618_033_988_749_894_8;
        let span = -ln(self.slip);
        let torque = |x: f64| self.at(motor, exp(-span * x)).torque;
        let step = 1.0 / f64::from(ROW);
        let row = (0..=ROW).map(|k| f64::from(k) * step);
        let best = row.fold((0.0, 0.0), |b, x| if torque(x) > b.1 { (x, torque(x)) } else { b });
        let (mut low, mut high) = (max(best.0 - step, 0.0), (best.0 + step).min(1.0));
        for _ in 0..24 {
            let (a, b) = (high - GOLDEN * (high - low), low + GOLDEN * (high - low));
            if torque(a) > torque(b) { high = b } else { low = a }
        }
        max(best.1, torque(0.5 * (low + high)))
    }

    /// The errors at `x`, the pulls' last.
    fn errors(&self, x: &[f64; UNKNOWNS]) -> Option<[f64; ERRORS]> {
        let [a, b, c, d] = self.misses(&self.circuit(x)?);
        let [x1, _, xi, _, xo, odds] = *x;
        let [stator, outer, inner, share] = PULLS;
        let (low, high) = SHARES;
        let split = (STATOR - low) / (high - low);
        let usual = ln(LEAKS * self.volts / self.rated.abs());
        let all = [
            a,
            b,
            c,
            d,
            stator * (x1 - usual),
            outer * (xo - x1),
            inner * (xi - x1 - ln(2.0)),
            share * (odds - ln(split / (1.0 - split))),
        ];
        all.iter().all(|e| e.is_finite()).then_some(all)
    }

    /// Levenberg and Marquardt's search from `x`: where it ends and the errors' square there.
    fn search(&self, mut x: [f64; UNKNOWNS]) -> ([f64; UNKNOWNS], f64) {
        const STEP: f64 = 1e-6;
        let square = |e: &[f64; ERRORS]| e.iter().map(|e| e * e).sum::<f64>();
        let Some(mut errors) = self.errors(&x) else {
            return (x, f64::INFINITY);
        };
        let mut damping = 1e-3;
        for _ in 0..200 {
            let slopes: [[f64; ERRORS]; UNKNOWNS] = core::array::from_fn(|k| {
                let moved = core::array::from_fn(|j| if j == k { STEP } else { 0.0 });
                self.errors(&plus(&x, &moved)).map_or([0.0; ERRORS], |e| {
                    let mut both = e.iter().zip(&errors);
                    core::array::from_fn(|_| both.next().map_or(0.0, |(e, was)| (e - was) / STEP))
                })
            });
            let dot = |a: &[f64; ERRORS], b: &[f64; ERRORS]| a.iter().zip(b).map(|(a, b)| a * b).sum::<f64>();
            let step = solve(
                slopes.map(|row| {
                    let mut out = [0.0; UNKNOWNS + 1];
                    let sides = slopes.iter().map(|s| dot(&row, s)).chain([-dot(&row, &errors)]);
                    out.iter_mut().zip(sides).for_each(|(o, s)| *o = s);
                    out
                }),
                damping,
            );
            let next = plus(&x, &step);
            let before = square(&errors);
            match self.errors(&next).filter(|e| square(e) < before) {
                Some(e) => {
                    (x, errors) = (next, e);
                    damping = max(0.2 * damping, 1e-12);
                    if before - square(&e) < 1e-14 {
                        break;
                    }
                }
                None if damping > 1e8 => break,
                None => damping *= 5.0,
            }
        }
        (x, square(&errors))
    }
}

fn plus(x: &[f64; UNKNOWNS], step: &[f64; UNKNOWNS]) -> [f64; UNKNOWNS] {
    let mut both = x.iter().zip(step);
    // No number moves by more than e² at once.
    core::array::from_fn(|_| both.next().map_or(0.0, |(x, s)| x + s.clamp(-2.0, 2.0)))
}

/// Solves a symmetric positive system, its right-hand side each row's last entry, its diagonal raised by `damping`.
fn solve(mut rows: [[f64; UNKNOWNS + 1]; UNKNOWNS], damping: f64) -> [f64; UNKNOWNS] {
    for (k, row) in rows.iter_mut().enumerate() {
        if let Some(d) = row.get_mut(k) {
            *d += damping * (*d + 1e-9) + 1e-18;
        }
    }
    for k in 0..UNKNOWNS {
        let Some((pivot, below)) = rows.get_mut(k..).and_then(<[_]>::split_first_mut) else {
            break;
        };
        let head = pivot.get(k).copied().unwrap_or(1.0);
        for row in below {
            let share = row.get(k).copied().unwrap_or(0.0) / head;
            row.iter_mut().zip(pivot.iter()).for_each(|(r, p)| *r -= share * p);
        }
    }
    let mut x = [0.0; UNKNOWNS];
    for (k, row) in rows.iter().enumerate().rev() {
        let [.., side] = *row;
        let known: f64 = row.iter().zip(&x).skip(k + 1).map(|(a, x)| a * x).sum();
        let head = row.get(k).copied().unwrap_or(1.0);
        if let Some(out) = x.get_mut(k) {
            *out = (side - known) / head;
        }
    }
    x
}

#[cfg(test)]
mod tests;
