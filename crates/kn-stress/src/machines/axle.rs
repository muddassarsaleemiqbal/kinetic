//! Bench 3's e-axle (`machines.md` §6.2; EM-05 coupled): EM-05's interior PMSM and its traction inverter
//! (`kn-electric-machine`'s `TractionDrive`) on a 1 mF DC link fed by the EV pack (`kn-storage`), driving an inertia
//! dyno that stands for a car through its reduction: the car's mass as the rotor's inertia and its road load as a
//! torque (SAE J2264's road-load form, `F = A + C v²`, with `A` the rolling resistance and `C` the drag).
//!
//! The pack feeds the link as a battery behind its Thevenin line over the step (`Pack::companion`), which the link
//! holds implicitly (`DcLink`'s backward Euler); after the step the pack advances with the current that line carried,
//! `(E − v)/R`, so its terminal voltage is the link's. Its contactors pre-charge the link through their resistor
//! first, and the inverter is enabled once they have closed. Opening them leaves the link unfed: braking then charges its capacitor to the trip (EM-05's case).
//!
//! The accelerator asks a share of [`PEAK`]; the controller gives the least current for it or the envelope where it
//! asks more (`pmsm::foc`): maximum torque per ampere below base speed, field weakening above it, maximum torque per
//! volt far above. No torque is asked above the rotor's [`TOP`] speed.

use core::f64::consts::PI;

use kn_couple_machines::{PackMeter, PackReading, PowerBalance};
use kn_electric_machine::drive::dc_link::{DcLink, Feed};
use kn_electric_machine::pmsm::{Foc, Point, TractionDrive};
use kn_storage::pack::{Contactors, Pack};
use kn_units::{Amps, Farads, NewtonMeters, RadiansPerSecond, Seconds, Volts, Watts};

use super::specs::{em05, ev_pack, traction_inverter};

const DT: f64 = 1.0 / 240.0;
/// The torque the accelerator's full travel asks, N·m (above EM-05's machine's most, so full travel is its envelope).
pub const PEAK: f64 = 300.0;
/// The rotor's top speed, rpm (an estimate for a machine of this size).
pub const TOP: f64 = 12_000.0;
/// The car (estimates of a compact car's): its mass, kg, wheel radius, m, the e-axle's reduction, its rolling
/// resistance coefficient and its drag area, m²; the air at ISA sea level, kg/m³; the rotor's own inertia, kg·m².
const MASS: f64 = 1_600.0;
const WHEEL: f64 = 0.33;
const REDUCTION: f64 = 9.0;
const ROLLING: f64 = 0.010;
const DRAG_AREA: f64 = 0.65;
const RHO: f64 = 1.225;
const ROTOR: f64 = 0.05;
/// The link: 1 mF, tripping at 500 V (EM-05's).
const LINK: f64 = 1e-3;
const TRIP: f64 = 500.0;
/// The pack's state of charge at the start (an estimate: room to regenerate).
const CHARGE: f64 = 0.8;

/// Where the machine works.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Region {
    /// No current.
    Idle,
    /// Below base speed: maximum torque per ampere.
    Mtpa,
    /// Above base speed at the current limit, along the voltage limit.
    FieldWeakening,
    /// Far above base speed, the voltage limit's most torque inside the current limit.
    Mtpv,
    /// Its inverter tripped on the link's overvoltage.
    Tripped,
}

impl Region {
    /// Its name on a panel.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::Mtpa => "MTPA",
            Self::FieldWeakening => "field weakening",
            Self::Mtpv => "MTPV",
            Self::Tripped => "tripped",
        }
    }
}

/// What the bench shows each step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct AxleReading {
    /// Time, s.
    pub time: f64,
    /// The rotor's speed, rpm.
    pub rpm: f64,
    /// The car's speed, km/h.
    pub kmh: f64,
    /// The torque asked, N·m.
    pub demand: f64,
    /// The torque the machine gave, N·m (negative braking).
    pub torque: f64,
    /// Where it works.
    pub region: Region,
    /// Its current in the rotor's frame, A (phase peaks).
    pub current: Point,
    /// The link's voltage, V.
    pub link: f64,
    /// The pack's current, A (discharge positive).
    pub amps: f64,
    /// The pack's lowest and highest cell state of charge.
    pub charge: (f64, f64),
    /// The power the inverter drew from the link, W (negative returned).
    pub dc_power: f64,
    /// The machine's copper and the inverter's losses, W.
    pub losses: f64,
    /// Whether the pack's contactors are closed.
    pub connected: bool,
}

/// The e-axle bench.
pub struct Axle {
    drive: TractionDrive,
    foc: Foc,
    link: DcLink,
    pack: Pack,
    meter: PackMeter,
    balance: PowerBalance,
    share: f64,
    /// Whether the inverter is enabled: once the pack's contactors have closed (the link pre-charged).
    ready: bool,
    omega: f64,
    time: f64,
    reading: AxleReading,
}

/// The car's inertia at the rotor, kg·m²: `m r² / G²` and the rotor's own.
fn inertia() -> f64 {
    MASS * WHEEL * WHEEL / (REDUCTION * REDUCTION) + ROTOR
}

/// The road load at rotor speed `omega` (rad/s), N·m at the rotor: rolling and drag, against the motion.
fn road(omega: f64) -> f64 {
    let v = omega * WHEEL / REDUCTION;
    let force = MASS * 9.81 * ROLLING + 0.5 * RHO * DRAG_AREA * v * v;
    if omega.abs() < 1e-9 { 0.0 } else { force.copysign(v) * WHEEL / REDUCTION }
}

impl Axle {
    /// The bench at rest, the pack at 80 % charge and its contactors closing. `None` if the pack cannot be built.
    #[must_use]
    pub fn new() -> Option<Self> {
        let mut pack = ev_pack()?;
        let spec = pack.spec().clone();
        for c in pack.cells_mut() {
            c.set_state_of_charge(&spec, CHARGE);
        }
        let link = DcLink::new(Farads::new(LINK), Feed::None, Volts::new(TRIP), Volts::ZERO);
        let reading = AxleReading {
            time: 0.0,
            rpm: 0.0,
            kmh: 0.0,
            demand: 0.0,
            torque: 0.0,
            region: Region::Idle,
            current: Point::default(),
            link: 0.0,
            amps: 0.0,
            charge: (CHARGE, CHARGE),
            dc_power: 0.0,
            losses: 0.0,
            connected: false,
        };
        Some(Self {
            drive: TractionDrive::new(Foc::new(em05()), traction_inverter()),
            foc: Foc::new(em05()),
            link,
            pack,
            meter: PackMeter::new(),
            balance: PowerBalance::default(),
            share: 0.0,
            ready: false,
            omega: 0.0,
            time: 0.0,
            reading,
        })
    }

    /// The accelerator's share, −1 (full regeneration) to 1.
    pub const fn set_demand(&mut self, share: f64) {
        self.share = share.clamp(-1.0, 1.0);
    }

    /// The accelerator's share.
    #[must_use]
    pub const fn demand(&self) -> f64 {
        self.share
    }

    /// Opens the pack's contactors (the battery disconnected).
    pub fn disconnect(&mut self) {
        if let Some(b) = self.pack.bms_mut() {
            b.open();
        }
    }

    /// The last step's reading.
    #[must_use]
    pub const fn reading(&self) -> AxleReading {
        self.reading
    }

    /// The pack, to read.
    #[must_use]
    pub const fn pack(&self) -> &Pack {
        &self.pack
    }

    /// The pack's power balance over the last whole second.
    #[must_use]
    pub const fn balance(&self) -> PowerBalance {
        self.balance
    }

    /// The step, s.
    #[must_use]
    pub const fn dt() -> f64 {
        DT
    }

    /// One 240 Hz step.
    pub fn step(&mut self) {
        let dt = Seconds::new(DT);
        let line = self.pack.companion(dt);
        self.link.feed = line.map_or(Feed::None, |(e, r)| Feed::Battery(e, r));
        let rpm = self.omega * 30.0 / PI;
        // No drive past the rotor's top speed, and no braking torque at a crawl (it would drive the car backwards).
        let held = (rpm >= TOP && self.share > 0.0) || (rpm <= 10.0 && self.share < 0.0);
        let demand = if held { 0.0 } else { PEAK * self.share };
        let vdc = self.link.voltage().value();
        let speed = RadiansPerSecond::new(self.omega);
        self.ready |= self.pack.bms().is_some_and(|b| b.contactors() == Contactors::Closed);
        let torque = if self.ready {
            self.drive.step(NewtonMeters::new(demand), speed, &mut self.link, dt).value()
        } else {
            self.link.step(Watts::ZERO, dt);
            0.0
        };
        let v = self.link.voltage().value();
        let amps = line.map_or(0.0, |(e, r)| (e.value() - v) / r.value().max(1e-12));
        let amps = if amps.is_finite() { amps } else { 0.0 };
        let voltage = self.pack.advance(Amps::new(amps), dt);
        let reading = PackReading { current: Amps::new(amps), voltage, network: Volts::new(v) };
        self.meter.record(&self.pack, &reading, dt);
        if self.meter.time().value() >= 1.0 - 0.5 * DT {
            self.balance = self.meter.balance();
            self.meter = PackMeter::new();
        }
        let j = inertia();
        let next = self.omega + DT * (torque - road(self.omega)) / j;
        // The car does not roll backwards on its own: its road load stops it.
        self.omega = if self.omega > 0.0 && next < 0.0 && torque >= 0.0 { 0.0 } else { next };
        self.time += DT;
        self.read(demand, torque, vdc, amps);
    }

    fn read(&mut self, demand: f64, torque: f64, vdc: f64, amps: f64) {
        let params = em05();
        let psi = params.flux_at(20.0);
        let we = f64::from(params.pole_pairs) * self.omega.abs();
        let vmax = vdc / libm::sqrt(3.0);
        let point = self.drive.point();
        let region = if self.link.tripped() {
            Region::Tripped
        } else if point.magnitude() < 1e-9 {
            Region::Idle
        } else if we <= self.foc.base_speed(vmax, psi) {
            Region::Mtpa
        } else if self.foc.envelope(we, vmax, psi).magnitude() < params.current.value() * (1.0 - 1e-9) {
            Region::Mtpv
        } else {
            Region::FieldWeakening
        };
        let socs = self.pack.cells().iter().map(kn_storage::cell::Cell::state_of_charge);
        let charge = socs.fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), z| (lo.min(z), hi.max(z)));
        let r = &mut self.reading;
        r.time = self.time;
        r.rpm = self.omega * 30.0 / PI;
        r.kmh = self.omega * WHEEL / REDUCTION * 3.6;
        r.demand = demand;
        r.torque = torque;
        r.region = region;
        r.current = point;
        r.link = self.link.voltage().value();
        r.amps = amps;
        r.charge = charge;
        r.dc_power = self.drive.dc_power().value();
        r.losses = self.drive.losses().value();
        r.connected = self.pack.companion(Seconds::new(DT)).is_some();
    }

    /// Runs `seconds` more.
    pub fn run(&mut self, seconds: f64) {
        let end = self.time + seconds;
        while self.time < end - 0.5 * DT {
            self.step();
        }
    }
}

#[cfg(test)]
mod tests;
