//! Water hammer in a long liquid line (`docs/catalogue/fluids.md`, `tube`, `valve_line`): the surge a valve makes
//! when it is shut on moving water, worked out the way the textbooks do it, by characteristics.
//!
//! Water is nearly but not quite stiff, and the pipe gives a little too, so a change at the valve runs back up the
//! line as a wave at
//!
//! `a = sqrt(K / ρ) / sqrt(1 + K D / (E e))`
//!
//! which is about 1,355 m/s in a 100 mm steel main of 6 mm wall (Wylie and Streeter, *Fluid Transients in Systems*,
//! 1993, §1.3). Shut the valve faster than the wave can go to the reservoir and back, `2 L / a`, and the whole of
//! the flow is stopped against the water behind it: the rise is Joukowsky's `Δp = ρ a Δv`, 27 bar for 2 m/s in that
//! main, whatever the line's length. Shut it slower and only part of the column is caught, and the rise falls
//! towards Michaud's `ρ L Δv / t`.
//!
//! The line is solved as `REACHES` reaches by the method of characteristics on its own fixed step, the one every
//! textbook sets out, with the Darcy friction of each reach: a reservoir at the top, a valve at the foot whose
//! opening is `τ`, and the wave running up and down at `4 L / a` a cycle until friction has eaten it. Two things
//! besides come out of it: where the pressure falls to the water's vapour pressure the column parts, and what it slams with when it
//! comes back together can pass the first surge; and an air vessel at the valve, a volume of gas on the line, takes the surge out of it.
//!
//! A hollow is Wylie and Streeter's discrete one (chapter 8): it stands at a node at the vapour pressure, so the water either side goes its own
//! way, `Q_in = (C⁺ − H_v)/B` and `Q_out = (H_v − C⁻)/B`, and it grows by the difference. Once it is filled again the two columns meet and the node
//! is an ordinary one.

use kn_units::{Meters, MetersPerSecond, Pascals, Seconds};

/// The reaches the line is cut into.
const REACHES: usize = 16;
/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// Water: its density, kg/m³, its bulk modulus, Pa, and its vapour pressure at 20 °C, Pa absolute.
const WATER: (f64, f64, f64) = (998.2, 2.15e9, 2_340.0);
/// The exponent of a vessel's air: between one that keeps its heat, 1.4, and one that stays at the same temperature, 1 (Wylie and Streeter's 1.2).
const GAS: f64 = 1.2;

/// A pipe's make.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PipeSpec {
    /// Its bore.
    pub bore: Meters,
    /// Its wall.
    pub wall: Meters,
    /// How long it runs.
    pub length: Meters,
    /// Its material's Young's modulus.
    pub youngs: Pascals,
    /// Darcy's friction factor for it.
    pub friction: f64,
    /// What it is rated to hold.
    pub rating: Pascals,
}

impl PipeSpec {
    /// A 100 mm steel water main, 6 mm in the wall, 200 m long, rated at 16 bar (PN 16).
    pub const MAIN: Self = Self {
        bore: Meters::new(0.100),
        wall: Meters::new(0.006),
        length: Meters::new(200.0),
        youngs: Pascals::new(210.0e9),
        friction: 0.018,
        rating: Pascals::new(16.0e5),
    };

    /// The speed a change runs along it at, m/s.
    #[must_use]
    pub fn wave(&self) -> MetersPerSecond {
        let (rho, k, _) = WATER;
        let give = k * self.bore.value() / (self.youngs.value() * self.wall.value());
        MetersPerSecond::new(libm::sqrt(k / rho) / libm::sqrt(1.0 + give))
    }

    /// How long a change takes to reach the far end and come back, s: shutting a valve inside this traps the whole
    /// column and costs the full Joukowsky rise.
    #[must_use]
    pub fn there_and_back(&self) -> Seconds {
        Seconds::new(2.0 * self.length.value() / self.wave().value())
    }

    /// Joukowsky's rise for stopping `speed` dead, Pa.
    #[must_use]
    pub fn joukowsky(&self, speed: MetersPerSecond) -> Pascals {
        Pascals::new(WATER.0 * self.wave().value() * speed.value().abs())
    }

    /// Its bore's area, m².
    fn area(&self) -> f64 {
        0.25 * core::f64::consts::PI * self.bore.value() * self.bore.value()
    }
}

/// What the line is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Surged {
    /// Time since the valve began to shut, s.
    pub time: f64,
    /// How far the valve still stands open, 1 full and 0 shut.
    pub open: f64,
    /// The water's speed at the valve, m/s.
    pub speed: f64,
    /// The pressure at the valve, Pa gauge.
    pub pressure: f64,
    /// The highest it has been since the valve began to shut.
    pub highest: f64,
    /// The lowest it has been since then.
    pub lowest: f64,
    /// Whether the column has parted anywhere.
    pub parted: bool,
    /// Whether the pipe has burst.
    pub burst: bool,
    /// What an air vessel on the line holds now, m³ (zero where there is none).
    pub vessel: f64,
}

/// The water at one place along the line.
#[derive(Clone, Copy, Debug)]
struct Place {
    /// Its head, m.
    head: f64,
    /// The flow that comes to it from above and the flow that leaves it below, m³/s: the same but where the column has parted.
    comes: f64,
    leaves: f64,
    /// The hollow there, m³.
    hollow: f64,
}

impl Place {
    /// Unbroken water at `head` going by at `flow`.
    const fn whole(head: f64, flow: f64) -> Self {
        Self { head, comes: flow, leaves: flow, hollow: 0.0 }
    }
}

/// A line from a reservoir to a valve, solved by characteristics.
#[derive(Clone, Debug)]
pub struct Surge {
    spec: PipeSpec,
    /// The head the reservoir stands at above the valve, m.
    head: f64,
    /// The line from its reservoir to its valve.
    nodes: Vec<Place>,
    /// The time step the reaches set, s, and `B = a / (g A)`.
    step: f64,
    b: f64,
    /// `R = f Δx / (2 g D A²)`, the friction of one reach.
    r: f64,
    /// The flow the line ran at before the valve moved, m³/s.
    was: f64,
    /// How long the valve takes to shut, s, once it has been told to; none while it stands open.
    shuts: Option<f64>,
    open: f64,
    /// The head the valve itself took when the line ran steady, m.
    across: f64,
    /// An air vessel at the valve: the gas it holds now, m³, and the pressure that gas stood at with its volume.
    vessel: Option<(f64, f64)>,
    reading: Surged,
}

impl Surge {
    /// A line of `spec` fed from a reservoir `head` m above the valve and running at `speed`, the valve at its foot
    /// throttling whatever head the line's own friction has not taken. `None` where the friction alone would not
    /// let the water go that fast.
    #[must_use]
    pub fn new(spec: PipeSpec, head: Meters, speed: MetersPerSecond) -> Option<Self> {
        let (a, area) = (spec.wave().value(), spec.area());
        let reaches = f64::from(u32::try_from(REACHES).unwrap_or(u32::MAX));
        let dx = spec.length.value() / reaches;
        let step = dx / a;
        let b = a / (G * area);
        let r = spec.friction * dx / (2.0 * G * spec.bore.value() * area * area);
        let (head, flow) = (head.value(), speed.value().abs() * area);
        // The line's own friction takes some of the head; what is left is the valve's to throttle.
        let rubs = reaches * r * flow * flow;
        if rubs >= head {
            return None;
        }
        let nodes = (0..=REACHES)
            .map(|i| {
                let share = f64::from(u32::try_from(i).unwrap_or(u32::MAX)) / reaches;
                Place::whole(head - share * rubs, flow)
            })
            .collect();
        let mut out = Self {
            spec,
            head,
            nodes,
            step,
            b,
            r,
            was: flow,
            shuts: None,
            open: 1.0,
            across: head - rubs,
            vessel: None,
            reading: Surged::default(),
        };
        out.observe();
        Some(out)
    }

    /// Puts an air vessel holding `volume` m³ of gas on the line at the valve, its gas at the line's own pressure.
    pub fn vessel(&mut self, volume: f64) {
        let volume = volume.max(1e-6);
        let p = self.at_valve().head * G * WATER.0 + 101_325.0;
        self.vessel = Some((volume, p * libm::pow(volume, GAS)));
    }

    /// Shuts the valve over `seconds`; zero shuts it dead.
    pub fn shut(&mut self, seconds: Seconds) {
        self.shuts = Some(seconds.value().max(0.0));
        self.reading.time = 0.0;
        self.reading.highest = self.reading.pressure;
        self.reading.lowest = self.reading.pressure;
    }

    /// The step the reaches set, s: the line is stepped by that and no other.
    #[must_use]
    pub const fn beat(&self) -> Seconds {
        Seconds::new(self.step)
    }

    /// Its make.
    #[must_use]
    pub const fn spec(&self) -> &PipeSpec {
        &self.spec
    }

    /// The last reading.
    #[must_use]
    pub const fn reading(&self) -> Surged {
        self.reading
    }

    /// The water at the valve.
    fn at_valve(&self) -> Place {
        self.nodes.last().copied().unwrap_or(Place::whole(self.head, 0.0))
    }
}

impl Surge {
    /// One step of the characteristics, the step the reaches set.
    pub fn step(&mut self) {
        let was = self.nodes.clone();
        let (b, r) = (self.b, self.r);
        // The characteristic brought down from the node above, and up from the one below.
        let down = |i: usize| was.get(i - 1).map_or(0.0, |p| p.head + b * p.leaves - r * p.leaves.abs() * p.leaves);
        let up = |i: usize| was.get(i + 1).map_or(0.0, |p| p.head - b * p.comes + r * p.comes.abs() * p.comes);
        let mut parted = false;
        for i in 1..REACHES {
            let (cp, cm) = (down(i), up(i));
            let whole = Place::whole(0.5 * (cp + cm), (cp - cm) / (2.0 * b));
            let vapour = self.vapour();
            if let Some(n) = self.nodes.get_mut(i) {
                *n = Self::hollowed(n.hollow, whole, (vapour, (cp - vapour) / b, (vapour - cm) / b), self.step);
                parted |= n.hollow > 0.0;
            }
        }
        // The reservoir holds its head.
        if let Some(n) = self.nodes.first_mut() {
            *n = Place::whole(self.head, (self.head - up(0)) / b);
        }
        parted |= self.valve(down(REACHES));
        self.advance(parted);
    }

    /// The vapour pressure as a head on the valve, m.
    fn vapour(&self) -> f64 {
        (WATER.2 - 101_325.0) / (WATER.0 * G)
    }

    /// A node that had a hollow of `hollow` after a step of `dt`: at the vapour's head, with what comes to it and what leaves it there, while that
    /// leaves any of it, and `whole` once the water has met again.
    fn hollowed(hollow: f64, whole: Place, (head, comes, leaves): (f64, f64, f64), dt: f64) -> Place {
        if hollow <= 0.0 && whole.head >= head {
            return whole;
        }
        let hollow = hollow + (leaves - comes) * dt;
        if hollow > 0.0 { Place { head, comes, leaves, hollow } } else { whole }
    }

    /// The valve at the foot, with its air vessel if it has one: what it passes at the head the line brings it. Whether the water has parted there.
    fn valve(&mut self, cp: f64) -> bool {
        let k = (self.was * self.open).powi(2) / (2.0 * self.across.max(1e-9));
        let least = self.vapour();
        let was = self.at_valve().hollow;
        let now = match self.vessel {
            // The gas it holds sets the head at the valve; the line's flow goes partly into the vessel.
            Some((gas, constant)) => {
                let p = constant / libm::pow(gas.max(1e-6), GAS);
                let head = (p - 101_325.0) / (WATER.0 * G);
                let line = (cp - head) / self.b;
                let out = if k > 0.0 { b_root(0.0, k, head) } else { 0.0 };
                let gas = (gas - (line - out) * self.step).clamp(1e-6, 1e3);
                self.vessel = Some((gas, constant));
                Place::whole(head.max(least), line)
            }
            None => {
                let flow = if k > 0.0 { b_root(self.b, k, cp) } else { 0.0 };
                let whole = Place::whole(cp - self.b * flow, flow);
                // Under the air's pressure the valve lets nothing out, and it is taken to let no air in.
                Self::hollowed(was, whole, (least, (cp - least) / self.b, 0.0), self.step)
            }
        };
        if let Some(n) = self.nodes.last_mut() {
            *n = now;
        }
        now.hollow > 0.0
    }

    /// Moves the valve on and writes the reading.
    fn advance(&mut self, parted: bool) {
        self.reading.time += self.step;
        self.open = match self.shuts {
            None => 1.0,
            Some(over) if over > 0.0 => (1.0 - self.reading.time / over).clamp(0.0, 1.0),
            Some(_) => 0.0,
        };
        self.reading.parted |= parted;
        self.observe();
    }

    /// Writes what the line is doing.
    fn observe(&mut self) {
        let Place { head, comes: flow, .. } = self.at_valve();
        let pressure = head * WATER.0 * G;
        let (highest, lowest) = if self.shuts.is_some() {
            (self.reading.highest.max(pressure), self.reading.lowest.min(pressure))
        } else {
            (pressure, pressure)
        };
        self.reading = Surged {
            time: self.reading.time,
            open: self.open,
            speed: flow / self.spec.area(),
            pressure,
            highest,
            lowest,
            parted: self.reading.parted,
            burst: self.reading.burst || highest > self.spec.rating.value(),
            vessel: self.vessel.map_or(0.0, |(gas, _)| gas),
        };
    }
}

/// The flow an orifice of coefficient `k` passes against a line of impedance `b` brought a head `cp`, m³/s: the
/// root of `Q² / (2 k) = cp − b Q` that is the way the water is going.
fn b_root(b: f64, k: f64, cp: f64) -> f64 {
    let bk = b * k;
    -bk + libm::sqrt(bk * bk + 2.0 * k * cp.max(0.0))
}

#[cfg(test)]
mod tests;
