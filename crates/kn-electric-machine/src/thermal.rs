//! A machine's heat: a lumped network of one to three bodies (winding, frame and core, rotor or magnets) heated by
//! its losses and cooled to the air or a coolant, with the insulation's limits and its ageing.
//!
//! - **Network** (Mellor, Roberts & Turner, "Lumped parameter thermal model for electrical machines of TEFC design",
//!   *IEE Proc. B* 138(5), 1991, reduced to its three main bodies): copper loss heats the winding, which passes it to
//!   the frame through the slot insulation (`G_wf`); core, friction and windage losses heat the frame, which loses
//!   heat to the air (`G_cool`); a permanent-magnet or cage rotor is a third body joined to both across the air gap
//!   (`G_gap`). A machine with one body (IEC 60034-1's single time constant, `validation.md` THM-04) puts every loss
//!   in its winding and cools it alone.
//! - **Cooling.** A totally enclosed fan-cooled machine (IC411, IEC 60034-6) is cooled by its own shaft fan, so
//!   `G_cool = G_nat + G_fan (|ω| / ω_rated)^0.8`, the turbulent forced-convection exponent of a heat-transfer
//!   coefficient on the air's speed (Incropera & DeWitt, *Fundamentals of Heat and Mass Transfer*, 6th ed., §7.2,
//!   `Nu ∝ Re^0.8`); a machine on a VFD at low frequency loses most of its cooling. A separately ventilated (IC416)
//!   or liquid-cooled machine has `G_fan = 0` and its frame's coolant temperature set from outside.
//! - **Stepping:** backward Euler on the bodies together (the network's rule, `kn-net-heat`), stable at any step.
//! - **Limits** (IEC 60034-1:2022 Table 7, by resistance, machines 1 kW to 5 MW; IEC 60085 thermal classes):
//!   class 130 (B) 80 K, 155 (F) 105 K, 180 (H) 125 K over a 40 °C ambient. A machine insulated to one class and
//!   designed to another's rise (an IE3 motor's "F insulation, B rise") warns past its rise and alarms past its
//!   insulation's class temperature.
//! - **Ageing:** Montsinger's rule, the insulation's life halving for every 10 K above its class temperature
//!   (Montsinger, "Loading transformers by temperature", *Trans. AIEE* 49, 1930; IEC 60085 Annex A treats it as the
//!   Arrhenius line's slope near the class temperature), so the rate is `2^((T_w − T_class) / 10 K)` class-hours
//!   an hour. The winding fails once it passes its class temperature by 30 K (`machines-electric.md` §6: the design's
//!   figure, no public source).

use kn_units::{DeltaKelvin, JoulesPerKelvin, Kelvin, RadiansPerSecond, Seconds, Watts, WattsPerKelvin};

/// Copper's temperature coefficient of resistance at 20 °C, /K (IEC 60028, annealed copper).
pub const COPPER_ALPHA: f64 = 0.003_93;

/// A winding's resistance at `temperature` as a multiple of its resistance at 20 °C (IEC 60028).
#[must_use]
pub fn copper_factor(temperature: Kelvin) -> f64 {
    1.0 + COPPER_ALPHA * (temperature.to_celsius() - 20.0)
}

/// An insulation system's thermal class (IEC 60085).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum InsulationClass {
    /// Class 130 (B).
    B,
    /// Class 155 (F).
    F,
    /// Class 180 (H).
    H,
}

impl InsulationClass {
    /// Its class temperature, °C.
    #[must_use]
    pub const fn celsius(self) -> f64 {
        match self {
            Self::B => 130.0,
            Self::F => 155.0,
            Self::H => 180.0,
        }
    }

    /// The winding's permitted rise by resistance over a 40 °C ambient (IEC 60034-1 Table 7).
    #[must_use]
    pub const fn permitted_rise(self) -> DeltaKelvin {
        DeltaKelvin::new(match self {
            Self::B => 80.0,
            Self::F => 105.0,
            Self::H => 125.0,
        })
    }
}

/// The reference ambient of IEC 60034-1's rise limits, °C.
const REFERENCE_AMBIENT_C: f64 = 40.0;
/// How far past its class temperature a winding fails, K (`machines-electric.md` §6; no public source).
const FAILURE_MARGIN: f64 = 30.0;

/// Where a winding's temperature stands against its insulation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, serde::Serialize, serde::Deserialize)]
pub enum Status {
    /// Within its rated rise.
    Normal,
    /// Past its rated rise (the class it was designed to), not yet past its insulation's class temperature.
    Warning,
    /// Past its insulation's class temperature: ageing fast.
    Alarm,
    /// Past its class temperature by 30 K: its insulation has broken down.
    Failed,
}

/// How a machine is cooled.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cooling {
    /// The conductance to the air with the shaft still (natural convection and radiation), or a separate blower's
    /// or a coolant jacket's whole conductance.
    pub natural: WattsPerKelvin,
    /// What its shaft fan adds at rated speed (zero without one).
    pub fan: WattsPerKelvin,
    /// The rated speed its fan's share is quoted at.
    pub rated_speed: RadiansPerSecond,
}

impl Cooling {
    /// The conductance at shaft speed `speed`: `G_nat + G_fan (|ω| / ω_rated)^0.8`.
    #[must_use]
    pub fn conductance(&self, speed: RadiansPerSecond) -> f64 {
        let rated = kn_math::det::max(self.rated_speed.value().abs(), 1e-9);
        let ratio = speed.value().abs() / rated;
        let fan = if ratio > 0.0 { self.fan.value() * kn_math::det::pow(ratio, 0.8) } else { 0.0 };
        self.natural.value() + fan
    }
}

/// A machine's losses over a step, by where they arise.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Losses {
    /// Stator copper (`I² R`).
    pub copper: Watts,
    /// Core (hysteresis and eddy), friction and windage, into the frame.
    pub core: Watts,
    /// Rotor copper or magnet eddy loss, into the rotor.
    pub rotor: Watts,
}

impl Losses {
    /// Their sum.
    #[must_use]
    pub fn total(&self) -> Watts {
        Watts::new(self.copper.value() + self.core.value() + self.rotor.value())
    }
}

/// The bodies of a machine's thermal network, by their parameters.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bodies {
    /// The winding's heat capacity.
    pub winding: JoulesPerKelvin,
    /// The frame and core's, with its conductance from the winding; `None` for a single-body machine.
    pub frame: Option<(JoulesPerKelvin, WattsPerKelvin)>,
    /// The rotor's, with its air-gap conductance to the winding and to the frame; `None` without a rotor body.
    pub rotor: Option<(JoulesPerKelvin, WattsPerKelvin)>,
}

/// A machine's thermal state.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct MachineHeat {
    bodies: Bodies,
    cooling: Cooling,
    insulation: InsulationClass,
    rise: InsulationClass,
    /// The air (or coolant) the frame loses heat to.
    pub ambient: Kelvin,
    /// Winding, frame, rotor (K); an absent body reads as the body its losses go to.
    temperatures: [f64; 3],
    /// Ageing so far, in hours at the class temperature.
    aged: f64,
    failed: bool,
}

/// A 4 kW, four-pole enclosed fan-cooled motor's heat as measured (Boglietti, Mandrile, Carpaneto, Popescu, Rubino & Staton,
/// *Energies* 14, 2021, 6578, Table 2): its winding's heat capacity and its laminations', frame's and rotor's together, J/K;
/// and the conductances from the winding to the laminations and from the frame to still air, W/K.
const MEASURED: ([f64; 2], [f64; 2]) = ([1_708.2, 10_857.0], [1.0 / 0.07, 1.0 / 0.382]);

/// One body's row of the backward-Euler system: its diagonal and right-hand side.
struct Row {
    a: [f64; 3],
    b: f64,
}

impl MachineHeat {
    /// A machine of `bodies` cooled by `cooling`, insulated to `insulation` and designed to `rise`'s permitted rise,
    /// starting at `ambient` throughout.
    #[must_use]
    pub fn new(
        bodies: Bodies,
        cooling: Cooling,
        insulation: InsulationClass,
        rise: InsulationClass,
        ambient: Kelvin,
    ) -> Self {
        let t = ambient.value();
        Self { bodies, cooling, insulation, rise, ambient, temperatures: [t; 3], aged: 0.0, failed: false }
    }

    /// An enclosed fan-cooled motor `size` times as heavy as the 4 kW one measured ([`MEASURED`]), of the same shape: heat
    /// capacities go with its mass and conductances with its surface. Its fan is what holds its winding at the rise it is
    /// designed to while it loses `rated` at `speed`, as its maker sizes it.
    #[must_use]
    pub fn enclosed(
        size: f64,
        (rated, speed): (&Losses, RadiansPerSecond),
        (insulation, rise): (InsulationClass, InsulationClass),
        ambient: Kelvin,
    ) -> Self {
        let ([winding, frame], [inner, still]) = MEASURED;
        let surface = kn_math::det::pow(size, 2.0 / 3.0);
        let (inner, still) = (inner * surface, still * surface);
        let frame_rise = kn_math::det::max(rise.permitted_rise().value() - rated.copper.value() / inner, 1.0);
        let cooling = Cooling {
            natural: WattsPerKelvin::new(still),
            fan: WattsPerKelvin::new(kn_math::det::max(rated.total().value() / frame_rise - still, 0.0)),
            rated_speed: speed,
        };
        let bodies = Bodies {
            winding: JoulesPerKelvin::new(winding * size),
            frame: Some((JoulesPerKelvin::new(frame * size), WattsPerKelvin::new(inner))),
            rotor: None,
        };
        Self::new(bodies, cooling, insulation, rise, ambient)
    }

    /// The heat it gives the air round it at shaft speed `speed`.
    #[must_use]
    pub fn gives(&self, speed: RadiansPerSecond) -> Watts {
        Watts::new(self.cooling.conductance(speed) * (self.frame().value() - self.ambient.value()))
    }

    /// The winding's temperature.
    #[must_use]
    pub fn winding(&self) -> Kelvin {
        let [w, _, _] = self.temperatures;
        Kelvin::new(w).unwrap_or(self.ambient)
    }

    /// The frame's temperature (the winding's, for a single-body machine).
    #[must_use]
    pub fn frame(&self) -> Kelvin {
        let [_, f, _] = self.temperatures;
        Kelvin::new(f).unwrap_or(self.ambient)
    }

    /// The rotor's or magnets' temperature (the frame's, without a rotor body).
    #[must_use]
    pub fn rotor(&self) -> Kelvin {
        let [_, _, r] = self.temperatures;
        Kelvin::new(r).unwrap_or(self.ambient)
    }

    /// Ageing so far, in hours at its insulation's class temperature.
    #[must_use]
    pub fn aged_hours(&self) -> f64 {
        self.aged
    }

    /// The insulation's ageing rate now, class-hours an hour (Montsinger).
    #[must_use]
    pub fn ageing_rate(&self) -> f64 {
        kn_math::det::pow(2.0, (self.winding().to_celsius() - self.insulation.celsius()) / 10.0)
    }

    /// Where the winding stands against its limits.
    #[must_use]
    pub fn status(&self) -> Status {
        let t = self.winding().to_celsius();
        if self.failed {
            Status::Failed
        } else if t > self.insulation.celsius() {
            Status::Alarm
        } else if t > REFERENCE_AMBIENT_C + self.rise.permitted_rise().value() {
            Status::Warning
        } else {
            Status::Normal
        }
    }

    /// Advances the bodies over `dt` with `losses` at shaft speed `speed`.
    pub fn step(&mut self, losses: &Losses, speed: RadiansPerSecond, dt: Seconds) {
        let h = kn_math::det::max(dt.value(), 1e-9);
        let [w0, f0, r0] = self.temperatures;
        let cool = self.cooling.conductance(speed);
        let amb = self.ambient.value();
        let (pc, pf, pr) = (losses.copper.value(), losses.core.value(), losses.rotor.value());
        let cw = self.bodies.winding.value() / h;
        let solved = match (self.bodies.frame, self.bodies.rotor) {
            (None, _) => {
                // One body: every loss in the winding, cooled alone.
                let w = (cw * w0 + pc + pf + pr + cool * amb) / (cw + cool);
                [w, w, w]
            }
            (Some((cf, gwf)), rotor) => {
                let (cf, gwf) = (cf.value() / h, gwf.value());
                let (cr, gap, r_rhs) = match rotor {
                    Some((cr, gap)) => (cr.value() / h, gap.value(), pr),
                    None => (1.0, 0.0, r0),
                };
                // The rotor's loss goes to the frame when there is no rotor body.
                let frame_loss = if rotor.is_some() { pf } else { pf + pr };
                let rows = [
                    Row { a: [cw + gwf + gap, -gwf, -gap], b: cw * w0 + pc },
                    Row { a: [-gwf, cf + gwf + cool + gap, -gap], b: cf * f0 + frame_loss + cool * amb },
                    Row { a: [-gap, -gap, cr + 2.0 * gap], b: if rotor.is_some() { cr * r0 + r_rhs } else { r_rhs } },
                ];
                let [w, f, r] = solve3(&rows).unwrap_or(self.temperatures);
                if rotor.is_some() { [w, f, r] } else { [w, f, f] }
            }
        };
        self.temperatures = solved;
        self.aged += self.ageing_rate() * h / 3600.0;
        if self.winding().to_celsius() > self.insulation.celsius() + FAILURE_MARGIN {
            self.failed = true;
        }
    }
}

/// Solves a 3×3 system by Cramer's rule; `None` if it is singular.
fn solve3(rows: &[Row; 3]) -> Option<[f64; 3]> {
    let [r0, r1, r2] = rows;
    let det = |c0: [f64; 3], c1: [f64; 3], c2: [f64; 3]| {
        let [a, d, g] = c0;
        let [b, e, h] = c1;
        let [c, f, i] = c2;
        a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)
    };
    let col = |k: usize| -> [f64; 3] { [r0.a, r1.a, r2.a].map(|a| a.get(k).copied().unwrap_or(0.0)) };
    let rhs = [r0.b, r1.b, r2.b];
    let (c0, c1, c2) = (col(0), col(1), col(2));
    let d = det(c0, c1, c2);
    if d.abs() < 1e-300 || !d.is_finite() {
        return None;
    }
    Some([det(rhs, c1, c2) / d, det(c0, rhs, c2) / d, det(c0, c1, rhs) / d])
}

#[cfg(test)]
#[path = "thermal_tests.rs"]
mod tests;
