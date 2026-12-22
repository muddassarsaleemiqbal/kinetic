//! The ship's power (`air-water.md` §5.1): two 250 kVA diesel sets on one 400 V bus ([`crate::machines::farm`]), the ship's own load and its
//! cranes on them, and two bilge pumps on 15 kW motors.
//!
//! - **The pumps** draw from any compartment through the bilge main's valves: each goes to the wettest room whose float wants it, and
//!   stays until that room is dry. SOLAS's least bilge main (chapter II-1, regulation 35-1: `d = 25 + 1.68 √(L (B + D))` mm, its water at 2 m/s
//!   at least) is 129 mm on 120 m by 20 m by 12 m, 94 m³ an hour a pump; these give 100 at 18 m of head, 7 m of it lost in the main.
//! - **What the cranes and the ship draw** is switched in tenths of the sets' rating. When the bus falls under 80 % of its voltage or 45 Hz
//!   everything is let go, which saves sets that too much load would stall: the pumps' contactors drop out and the cranes stop on their brakes. Once
//!   it holds its voltage and speed again the load comes back a tenth a second, up to what the sets still on the bus are rated for: the ship's own
//!   first, then the pumps, and the cranes last, which want both sets.

use kn_couple_air_water::bilge::{Impeller, Place, SumpPump};
use kn_flood::Flooding;
use kn_math::{DQuat, DVec3, det};
use kn_net::ac::{Contactor, InductionMotor};
use kn_net::{Domain, Handle, Node, PortDrive};
use kn_units::{
    CubicMetersPerSecond, KilogramMetersSquared, KilogramsPerCubicMeter, Meters, MetersPerSecondSquared,
    RadiansPerSecond, Seconds,
};

use super::super::boat::{GRAVITY, SEA};
use crate::machines::farm::{Farm, FarmReading, Sharing};
use crate::machines::specs::{Genset, ac04};
use crate::save::part;

/// The ship's own load, W: its lights, fans, heating and pumps for its engines (an estimate for a ship of its size).
const SHIP: f64 = 120e3;
/// The bus's voltage, per unit, and frequency, Hz, under which its loads are let go, and over which they come back.
const SHEDS: (f64, f64) = (0.8, 45.0);
const HOLDS: (f64, f64) = (0.95, 49.0);
/// How fast load comes back, a share of the sets' rating a second, and how much of it is back before the pumps start and the cranes work.
const RETURNS: f64 = 0.1;
const PUMPS: f64 = 0.4;
/// How much of a room's water its float wants out, m deep.
const FLOAT: f64 = 0.1;
/// A bilge pump at its design point, on a four-pole motor.
const PUMP: Impeller = Impeller {
    speed: RadiansPerSecond::new(152.7),
    flow: CubicMetersPerSecond::new(100.0 / 3600.0),
    head: Meters::new(18.0),
    efficiency: 0.7,
    hose: Meters::new(7.0),
    inertia: KilogramMetersSquared::new(0.12),
};

/// One bilge pump, its motor and its starter.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Bilge {
    pump: SumpPump,
    motor: Handle<InductionMotor>,
    starter: Handle<Contactor>,
}

/// The ship's sets and what runs on them.
pub struct Plant {
    farm: Farm,
    pumps: Vec<Bilge>,
    /// How much load is let on, a share of the sets' rating.
    let_on: f64,
}

impl Plant {
    /// Two sets sharing the ship's load, and two pumps for the rooms of `flooding`, their hoses out at `outlets` in the hull's axes. `None`
    /// if a set cannot be built.
    #[must_use]
    pub fn new(flooding: &Flooding, outlets: [DVec3; 2]) -> Option<Self> {
        let mut farm = Farm::fleet_of(Genset::TwoFifty, 2)?;
        farm.set_sharing(Sharing::Line);
        let (net, bus) = farm.wiring();
        let pumps = outlets
            .into_iter()
            .map(|outlet| {
                let [a, b, c, star]: [Node; 4] = core::array::from_fn(|_| net.node(Domain::Electric));
                let starter = net.add(Contactor::new([bus[0], bus[1], bus[2], a, b, c]));
                let motor = net.add(InductionMotor::star([a, b, c, star], ac04()));
                let place = Place { room: 0, sump: sump(flooding, 0), float: Meters::new(FLOAT), outlet, check: true };
                Bilge { pump: SumpPump::new(PUMP, place), motor, starter }
            })
            .collect();
        Some(Self { farm, pumps, let_on: 0.0 })
    }

    /// Whether the cranes may work.
    #[must_use]
    pub const fn powered(&self) -> bool {
        self.let_on >= 1.0
    }

    /// Lets load go or back on over `dt` seconds by how the bus stands.
    fn share_out(&mut self, dt: f64) {
        let FarmReading { volts, hertz, .. } = self.farm.reading();
        let over = |(v, hz): (f64, f64)| volts > v && hertz > hz;
        // No more than the sets on the bus are rated for.
        let sets = self.farm.sets();
        let closed: f64 = sets.iter().map(|s| if s.reading().closed { 1.0 } else { 0.0 }).sum();
        let most = closed / sets.iter().map(|_| 1.0).sum::<f64>();
        if self.let_on > 0.0 && !over(SHEDS) {
            self.let_on = 0.0;
        } else if self.let_on > 0.0 || over(HOLDS) {
            self.let_on = det::min(self.let_on + RETURNS * dt, most);
        }
    }

    /// Runs it for the farm's step, 1/240 s, with the cranes drawing `cranes` W: its sets, and its pumps on the rooms of
    /// `flooding` in a hull at `pose` with the sea at `sea` around it.
    pub fn run(&mut self, flooding: &mut Flooding, pose: (DVec3, DQuat), sea: Meters, cranes: f64) {
        let rating = 2.0 * 0.8 * Genset::TwoFifty.alternator().rating.value();
        self.share_out(Farm::dt());
        self.farm.set_load(det::min((SHIP + cranes) / rating, self.let_on));
        let powered = self.let_on > PUMPS;
        let mut taken: Vec<usize> = Vec::with_capacity(self.pumps.len());
        for k in 0..self.pumps.len() {
            let (net, _) = self.farm.wiring();
            let Some(b) = self.pumps.get_mut(k) else { continue };
            let on = net.get(b.starter).is_some_and(Contactor::closed);
            let mut wanted = b.pump.wanted(on, flooding, pose) && !taken.contains(&b.pump.place.room);
            if !wanted && let Some(room) = wettest(flooding, &taken) {
                b.pump.place.room = room;
                b.pump.place.sump = sump(flooding, room);
                wanted = b.pump.wanted(false, flooding, pose);
            }
            if wanted {
                taken.push(b.pump.place.room);
            }
            if let Some(c) = net.get_mut(b.starter) {
                if wanted && powered {
                    c.close();
                } else {
                    c.open();
                }
            }
            net.set_motion(b.motor, b.pump.motion());
        }
        let motors: Vec<_> = self.pumps.iter().map(|b| b.motor).collect();
        let mut lines = Vec::with_capacity(motors.len());
        self.farm.step_with(|net| lines.extend(motors.iter().map(|&m| net.drive(m))));
        let around = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY), sea);
        for (b, line) in self.pumps.iter_mut().zip(lines) {
            let Some(PortDrive::Torque { torque, damping }) = line else { continue };
            let damping = damping.value();
            let torque = torque.value() - damping * b.pump.speed().value();
            b.pump.turn(flooding, pose, around, (torque, damping), Seconds::new(Farm::dt()));
        }
    }

    /// What the bus reads.
    #[must_use]
    pub const fn bus(&self) -> FarmReading {
        self.farm.reading()
    }

    /// Its sets, to command.
    pub fn sets_mut(&mut self) -> &mut [crate::machines::farm::Set] {
        self.farm.sets_mut()
    }

    /// What its sets give, W.
    #[must_use]
    pub fn power(&self) -> f64 {
        self.farm.sets().iter().map(|s| s.reading().power).sum()
    }

    /// What its pumps move overboard, m³/s.
    #[must_use]
    pub fn pumped(&self) -> f64 {
        self.pumps.iter().map(|b| b.pump.flow().value()).sum()
    }

    /// Its save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        part::write(&(self.farm.save()?, &self.pumps, self.let_on), "the ship's power")
    }

    /// Reads [`Self::save`]'s bytes back.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save; what was read before the error is then kept, and it is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (farm, pumps, let_on): (Vec<u8>, Vec<Bilge>, f64) = part::read(bytes, "the ship's power")?;
        part::same("the bilge pumps", pumps.len(), self.pumps.len())?;
        self.farm.load(&farm)?;
        (self.pumps, self.let_on) = (pumps, let_on);
        Ok(())
    }
}

/// The room of `flooding` with the most water that is not `taken`.
fn wettest(flooding: &Flooding, taken: &[usize]) -> Option<usize> {
    let rooms =
        flooding.compartments().iter().enumerate().filter(|(k, r)| !taken.contains(k) && r.water().value() > 0.0);
    rooms.max_by(|(_, a), (_, b)| a.water().value().total_cmp(&b.water().value())).map(|(k, _)| k)
}

/// The middle of a room's floor, the hull's axes.
fn sump(flooding: &Flooding, room: usize) -> DVec3 {
    let Some(room) = flooding.compartments().get(room) else { return DVec3::ZERO };
    let corners = room.shell().vertices();
    let floor = corners.iter().map(|v| v.y).fold(f64::INFINITY, f64::min);
    let low = corners.iter().filter(|v| v.y < floor + 1e-6);
    let (sum, count) = low.fold((DVec3::ZERO, 0.0), |(s, n), v| (s + *v, n + 1.0));
    if count > 0.0 { sum / count } else { DVec3::ZERO }
}
