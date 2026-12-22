//! C3's air brake: one pneumatic network for the whole train.
//!
//! Each vehicle carries its length of 32 mm brake pipe as one volume, a P distributor (`kn-net-fluid`'s, its chokes
//! sized for UIC 540's windows, as `kn-couple-traction`'s hose case sizes them), a 150 L auxiliary and a 9 L control
//! reservoir and its two bogies' 8 L brake cylinders as one 16 L volume, all charged to 5 bar with the cylinders empty.
//! Neighbouring vehicles' pipes are joined by a pipe from one's middle to the other's through their hoses, which part
//! when their knuckle does and vent through their open ends. The driver's emergency valve opens the leading
//! vehicle's pipe to the air through the same 32 mm bore.
//!
//! Each bogie's cylinder works its own rigging: a 254 mm piston against a 1.5 kN spring, levers putting 17.8 kN on
//! each of four cast-iron blocks a wheelset at 3.8 bar (`kn-couple-traction`'s rigging case, a lever ratio of four
//! for each wheelset it brakes), the blocks' friction falling with speed by Karwatzki's formula
//! and their work heating the wheels' rims.

use core::f64::consts::PI;

use kn_couple_traction::{Coupler, Hose, Lining, Rigging, Rubbed, Wheelset};
use kn_net::fluid::{AIR, Distributor, Graduation, Pipe, Receiver, Valve, Walls};
use kn_net::{Domain, Handle, Network, Node, Settings};
use kn_units::{
    CubicMeters, CubicMetersPerSecondPascal, Kelvin, Meters, MetersPerSecond, Newtons, Pascals, Seconds, SquareMeters,
};

use super::profile::RADIUS;
use super::vehicle::Design;
use crate::save::part;

/// The brake pipe's bore.
const BORE: f64 = 0.032;
/// The pipe's charge, Pa over the atmosphere.
const CHARGE: f64 = 5.0e5;

/// The open end of a 32 mm bore as an ideal nozzle: `ṁ = A p √(γ / (R T)) (2 / (γ + 1))^((γ + 1) / (2 (γ − 1)))`,
/// which is ISO 6358's `ρ₀ C p` at its reference temperature.
fn vent() -> CubicMetersPerSecondPascal {
    let area = PI * BORE * BORE / 4.0;
    let gamma: f64 = 1.4;
    let factor = libm::pow(2.0 / (gamma + 1.0), (gamma + 1.0) / (2.0 * (gamma - 1.0)));
    CubicMetersPerSecondPascal::new(area * libm::sqrt(gamma / (287.05 * 293.15)) * factor / 1.185)
}

/// UIC 540's P distributor as `kn-couple-traction`'s hose case grades it.
fn graduation() -> Graduation {
    let c = CubicMetersPerSecondPascal::new;
    Graduation {
        ratio: 3.8 / 1.5,
        full: Pascals::new(3.8e5),
        chokes: [c(2.0e-9), c(2.0e-9), c(1.31e-8), c(5.79e-9)],
        critical: 0.35,
    }
}

/// A bogie's rigging over `wheelsets` wheelsets.
fn rigging(wheelsets: u32) -> Rigging {
    Rigging {
        piston: SquareMeters::new(PI * 0.254 * 0.254 / 4.0),
        spring: Newtons::new(1_500.0),
        leverage: 4.0 * f64::from(wheelsets),
        blocks: 4,
        wheelsets,
        lining: Lining::CastIron,
        radius: Meters::new(RADIUS),
    }
}

/// One vehicle's brake.
struct Brake {
    /// The rims of each of its wheelsets, its bogies' in turn.
    rims: Vec<Rubbed>,
    pipe: Node,
    pipe_volume: Handle<Receiver>,
    cylinder: Handle<Receiver>,
    rigging: Rigging,
}

/// An air brake's save: its network's, its hoses and every wheelset's rims, by vehicle. The rest is its design, the same
/// in every train of these vehicles.
#[derive(serde::Serialize, serde::Deserialize)]
pub(crate) struct Kept {
    net: Vec<u8>,
    hoses: Vec<Hose>,
    rims: Vec<Vec<Rubbed>>,
}

/// The train's air brake.
pub struct Air {
    net: Network<f64>,
    brakes: Vec<Brake>,
    hoses: Vec<Hose>,
    emergency: Handle<Valve>,
    /// The network's step, s.
    dt: f64,
}

impl Air {
    /// The brake of a train of `designs`, front first, charged and released. `None` if the network refuses a part.
    #[must_use]
    pub fn new(designs: &[Design], dt: f64) -> Option<Self> {
        let mut net = Network::<f64>::new(Settings::default());
        let ambient = Kelvin::STANDARD_AMBIENT;
        let mut brakes = Vec::new();
        for d in designs {
            let mut tank = |volume: f64, pressure: f64| {
                let node = net.node(Domain::Pneumatic);
                let r = Receiver::new(node, CubicMeters::new(volume), AIR, Walls::Isothermal, ambient);
                (node, net.add(r.charged(Pascals::new(pressure))))
            };
            let (pipe, pipe_volume) = tank(PI * BORE * BORE / 4.0 * d.length, CHARGE);
            let (auxiliary, _) = tank(0.150, CHARGE);
            let (control, _) = tank(0.009, CHARGE);
            let (cylinder_node, cylinder) = tank(0.016, 0.0);
            net.add(Distributor::new(pipe, auxiliary, cylinder_node, control, graduation()));
            let rigging = rigging(d.axles);
            let rims = (0..2 * d.axles).map(|_| Rubbed::rims(rigging.lining, rigging.radius, ambient)).collect();
            brakes.push(Brake { rims, pipe, pipe_volume, cylinder, rigging });
        }
        let mut hoses = Vec::new();
        for (pair, lengths) in brakes.windows(2).zip(designs.windows(2)) {
            let ([a, b], [da, db]) = (pair, lengths) else { return None };
            let run = (Meters::new(BORE), Meters::new(0.5 * (da.length + db.length)));
            let pipe = net.add(Pipe::new(a.pipe, b.pipe, run, AIR, ambient));
            hoses.push(Hose::new(&mut net, pipe, [a.pipe, b.pipe], vent()));
        }
        let front = brakes.first()?.pipe;
        let mut valve = Valve::new(front, Node::REFERENCE, vent(), 0.5283);
        valve.set_opening(0.0);
        let emergency = net.add(valve);
        Some(Self { net, brakes, hoses, emergency, dt })
    }

    /// Opens the driver's emergency valve.
    pub fn emergency(&mut self) {
        if let Some(v) = self.net.get_mut(self.emergency) {
            v.set_opening(1.0);
        }
    }

    /// Parts the hoses whose knuckle has parted (`couplers` in the hoses' order), then steps the network. False if
    /// its solve failed.
    pub fn step(&mut self, couplers: &[Coupler]) -> bool {
        let mut fine = true;
        for (hose, coupler) in self.hoses.iter_mut().zip(couplers) {
            fine &= hose.follow(coupler, &mut self.net);
        }
        fine && self.net.step(Seconds::new(self.dt)).is_ok()
    }

    /// Sets the brakes of every wheelset of a vehicle (`sets`, its bogies' in turn) from its cylinder, vehicle `k`, and
    /// heats its rims by their last step's work.
    pub fn apply(&mut self, k: usize, sets: &mut [Wheelset]) {
        let Some(b) = self.brakes.get_mut(k) else { return };
        let pressure = self.net.get(b.cylinder).map_or(Pascals::new(0.0), Receiver::pressure);
        let time = Seconds::new(self.dt);
        for (set, rims) in sets.iter_mut().zip(&mut b.rims) {
            let speed = MetersPerSecond::new(set.speed().value().abs());
            rims.step(set.brake_heat(), (speed, Kelvin::STANDARD_AMBIENT), time);
            set.set_brake(b.rigging.torque(pressure, speed, rims.temperature));
        }
    }

    /// Its state, to be read back into the brake of a train of the same vehicles.
    pub(crate) fn save(&self) -> Result<Kept, String> {
        Ok(Kept {
            net: self.net.save().map_err(|e| format!("saving the brake network: {e}"))?,
            hoses: self.hoses.clone(),
            rims: self.brakes.iter().map(|b| b.rims.clone()).collect(),
        })
    }

    /// Reads [`Air::save`]'s back into the brake of a train of the same vehicles.
    pub(crate) fn load(&mut self, kept: Kept) -> Result<(), String> {
        let Kept { net, hoses, rims } = kept;
        part::same("the hoses", hoses.len(), self.hoses.len())?;
        part::same("the braked vehicles", rims.len(), self.brakes.len())?;
        self.net.load(&net).map_err(|e| format!("reading the brake network: {e}"))?;
        self.hoses = hoses;
        for (brake, rims) in self.brakes.iter_mut().zip(rims) {
            part::same("the braked wheelsets", rims.len(), brake.rims.len())?;
            brake.rims = rims;
        }
        Ok(())
    }

    /// Vehicle `k`'s brake pipe and cylinder pressures, Pa over the atmosphere.
    #[must_use]
    pub fn pressures(&self, k: usize) -> Option<(f64, f64)> {
        let b = self.brakes.get(k)?;
        let pipe = self.net.get(b.pipe_volume)?.pressure().value();
        let cylinder = self.net.get(b.cylinder)?.pressure().value();
        Some((pipe, cylinder))
    }

    /// The network, for hashing.
    #[must_use]
    pub const fn net(&self) -> &Network<f64> {
        &self.net
    }

    /// Whether any hose has parted.
    #[must_use]
    pub fn parted(&self) -> bool {
        self.hoses.iter().any(Hose::parted)
    }
}
