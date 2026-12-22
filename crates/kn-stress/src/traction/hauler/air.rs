//! The hauler's brakes: a drum on every wheel worked by compressed air, in two service circuits and a parking one, as a
//! heavy vehicle's are (49 CFR §571.121; UN ECE Regulation 13).
//!
//! Its compressor fills a wet tank through the governor; the protection valve shares the air among the front circuit, the
//! rear one and the parking brakes'. The pedal is two self-lapping valves on one treadle. The front one fills the
//! front axle's chambers through a quick-release valve; the rear one a pilot line, whose relay fills the bogies' from the
//! rear tank beside them. The bogies' brakes are spring brakes: their hand valve holds the springs off with the
//! parking circuit's air, and a hauler that has lost it stands, or stops.
//!
//! The compressor's air is as damp as the day's ([`WetAir`]). With its dryer spent, a frosty night shuts the valves that the damp has gathered in: a wheel whose
//! brake was off then stays unbraked, and one whose brake was on drags.

use kn_couple_machines::{Crossed, Outside, WetAir};
use kn_couple_traction::{GroundTyre, SCam};
use kn_net::fluid::{
    AIR, ATMOSPHERE, BrakeChamber, Diaphragm, Dryer, Governor, Overflow, PilotRelay, PowerSpring, ProtectionValve,
    QuickRelease, Receiver, Relay, SpringBrake, Supply, Walls,
};
use kn_net::{Domain, Handle, Network, Node, Settings};
use kn_units::{
    CubicMeters, CubicMetersPerSecondPascal, Kelvin, Kilograms, KilogramsPerSecond, Meters, Newtons, Pascals, Seconds,
};

use crate::save::part;

/// The system's working pressure, and what the pedal's valves give hard down, bar over the atmosphere.
const FULL: f64 = 8.0;
const PEDAL: f64 = 7.0;
/// What the pedal gives before the linings meet their drums, bar: the return springs' and the relay's.
const BITE: f64 = 0.5;
/// The governor's cut-in and cut-out, bar.
const CUT: [f64; 2] = [7.2, 8.3];
/// The compressor's delivery, kg/s: 600 L/min of free air.
const DELIVERY: f64 = 0.012;
/// The tanks, L: the wet one, the front, rear and parking circuits'.
const TANKS: [f64; 4] = [20.0, 60.0, 60.0, 30.0];
/// The lines from a valve to its brakes, L: a few metres of 10 mm hose.
const LINE: f64 = 0.3;
/// The valves' sonic conductances, m³/(s·Pa): the pedal's, a relay's and a quick release's feed and exhaust, and the
/// protection valve's.
const TREADLE: f64 = 0.6e-7;
const FEED: f64 = 1.9e-7;
const EXHAUST: f64 = 3.6e-7;
const SHARE: f64 = 1.0e-7;
/// Their critical pressure ratio.
const CRITICAL: f64 = 0.35;
/// The drums: 26 inches on a 7 inch adjuster.
const DRUM: (f64, f64) = (0.660, 0.178);

/// The water its dryer's beads hold, and the dried air it keeps to blow back through them, kg: a cartridge of 1 kg of beads and a 5 L tank at 8 bar.
const BEADS: f64 = 0.2;
const PURGE: f64 = 0.05;

/// The parts of a hauler's air system, by where they are in its network.
pub(super) struct Air {
    net: Network<f64>,
    /// The pedal's front and rear valves, and the hand brake's.
    pedal: [Handle<Relay>; 2],
    hand: Handle<Relay>,
    front: [Handle<BrakeChamber>; 2],
    rear: [Handle<SpringBrake>; 4],
    tanks: [Handle<Receiver>; 4],
    /// The circuits' lines, to burst: the front's, the rear's and the parking brakes'.
    #[cfg(test)]
    circuits: [Node; 3],
    drum: SCam,
    governor: Handle<Governor>,
    share: Handle<ProtectionValve>,
    pilot: Handle<PilotRelay>,
    /// The water in it, and the day.
    wet: WetAir,
    outside: Outside,
}

fn sonic(c: f64) -> CubicMetersPerSecondPascal {
    CubicMetersPerSecondPascal::new(c)
}

impl Air {
    /// The system charged, its springs held off and its pedal up. `None` where a part of it cannot be built.
    pub(super) fn new() -> Option<Self> {
        let mut net = Network::<f64>::new(Settings::default());
        let around = Kelvin::STANDARD_AMBIENT;
        let mut volume = |litres: f64, bar: f64| {
            let node = net.node(Domain::Pneumatic);
            let r = Receiver::new(node, CubicMeters::new(litres * 1e-3), AIR, Walls::Isothermal, around);
            (node, net.add(r.charged(Pascals::from_bar(bar))))
        };
        let (compressor, _) = volume(1.0, FULL);
        let [wet, front, rear, parking] = TANKS.map(|litres| volume(litres, FULL));
        let [treadle, steer, signal, bogie] = [(); 4].map(|()| volume(LINE, 0.0).0);
        let springs = volume(LINE, FULL).0;
        net.add(Supply::new(compressor, KilogramsPerSecond::new(DELIVERY)));
        let ways = [sonic(FEED), sonic(EXHAUST)];
        let governor = net.add(Governor::new(compressor, wet.0, CUT.map(Pascals::from_bar), ways, CRITICAL));
        let overflow = |check| Overflow { closing: Pascals::from_bar(5.5), opening: Pascals::from_bar(7.0), check };
        let circuits = [(front.0, overflow(false)), (rear.0, overflow(false)), (parking.0, overflow(true))];
        let share = net.add(ProtectionValve::new(wet.0, &circuits, sonic(SHARE), CRITICAL));
        let mut lap = |from: Node, to: Node, ports: f64, bar: f64| {
            let mut relay = Relay::new(from, to, (sonic(ports), sonic(2.0 * ports)), CRITICAL);
            relay.set_target(Pascals::from_bar(bar));
            net.add(relay)
        };
        let pedal = [lap(front.0, treadle, TREADLE, 0.0), lap(rear.0, signal, TREADLE, 0.0)];
        let hand = lap(parking.0, springs, FEED, FULL);
        let ports = (sonic(FEED), sonic(EXHAUST));
        net.add(QuickRelease::new(treadle, steer, ports, CRITICAL, Pascals::new(1e4)));
        let pilot = net.add(PilotRelay::new([rear.0, bogie, signal], ports, CRITICAL, Pascals::new(2e4)));
        let size = Diaphragm::of_type(24.0);
        let front_brakes = [(); 2].map(|()| net.add(BrakeChamber::new(steer, size, AIR, Walls::Isothermal, around)));
        let both = (Diaphragm::of_type(30.0), PowerSpring::of_type(30.0));
        let rear_brakes =
            [(); 4].map(|()| net.add(SpringBrake::new([bogie, springs], both, AIR, Walls::Isothermal, around)));
        Some(Self {
            net,
            pedal,
            hand,
            front: front_brakes,
            rear: rear_brakes,
            tanks: [wet.1, front.1, rear.1, parking.1],
            #[cfg(test)]
            circuits: [front.0, rear.0, springs],
            drum: SCam::of_drum(Meters::new(DRUM.0), Meters::new(DRUM.1)),
            governor,
            share,
            pilot,
            wet: WetAir::new(3, Some(Dryer::new(Kilograms::new(BEADS))), Kilograms::new(PURGE)),
            outside: Outside { pressure: ATMOSPHERE, temperature: around, humidity: 0.5 },
        })
    }

    /// Puts the pedal `share` down and the hand brake on or off, steps the air by `dt` seconds and sets the wheels'
    /// brakes from its chambers: the front axle's two, then the bogies' four. False if its solve failed.
    pub(super) fn step(&mut self, (share, parked): (f64, bool), tyres: &mut [GroundTyre], dt: f64) -> bool {
        for (relay, bar) in self
            .pedal
            .into_iter()
            .zip([PEDAL * share.clamp(0.0, 1.0); 2])
            .chain(core::iter::once((self.hand, if parked { 0.0 } else { FULL })))
        {
            if let Some(r) = self.net.get_mut(relay) {
                r.set_target(Pascals::from_bar(bar));
            }
        }
        let fine = self.net.step(Seconds::new(dt)).is_ok_and(|r| r.converged);
        self.damp(dt);
        for (tyre, push) in tyres.iter_mut().zip(self.pushes()) {
            tyre.tyre_mut().set_brake(self.drum.torque(push));
        }
        fine
    }

    /// Moves the air's water by what crossed each place over the last `dt`, and shuts its valves by the ice in them.
    fn damp(&mut self, dt: f64) {
        let kg = |rate: KilogramsPerSecond| Kilograms::new(rate.value().max(0.0) * dt);
        let made = self.net.get(self.governor).map_or(Kilograms::ZERO, |g| kg(g.flows().0));
        let unloaded = self.net.get(self.governor).is_some_and(Governor::unloaded);
        let mut came = [Kilograms::ZERO; 3];
        if let Some(v) = self.net.get(self.share) {
            came.iter_mut().zip(v.flows()).for_each(|(c, q)| *c = kg(q));
        }
        let feeds = |h: Handle<Relay>| self.net.get(h).map_or(Kilograms::ZERO, |r| kg(r.flows().0));
        let [front, signal] = self.pedal.map(feeds);
        let rear = self.net.get(self.pilot).map_or(Kilograms::ZERO, |r| kg(r.flows().0));
        let went = [front, rear + signal, feeds(self.hand)];
        let mass = |bar: f64, litres: f64| {
            Kilograms::new(
                (bar * 1e5 + self.outside.pressure.value()) * litres * 1e-3
                    / (287.05 * self.outside.temperature.value()),
            )
        };
        let [full, at_front, at_rear, at_parking] = self.tanks();
        let [wet, front, rear, parking] = TANKS;
        let wet = mass(full, wet);
        let [a, b, c] = came;
        let [x, y, z] = went;
        let crossed = Crossed {
            made,
            circuits: &[[a, x], [b, y], [c, z]],
            wet,
            held: &[mass(at_front, front), mass(at_rear, rear), mass(at_parking, parking)],
            pressure: Pascals::from_bar(full),
            unloaded,
        };
        self.wet.step(&crossed, &self.outside, Seconds::new(dt));
        let clear = [0, 1, 2].map(|k| self.wet.clear(k));
        for (valve, share) in [(self.pedal[0], clear[0]), (self.hand, clear[2])] {
            if let Some(v) = self.net.get_mut(valve) {
                v.set_clear(share);
            }
        }
        if let Some(v) = self.net.get_mut(self.pilot) {
            v.set_clear(clear[1]);
        }
    }

    /// The water in it and the day it stands in, to change.
    #[cfg(test)]
    pub(super) const fn weather(&mut self) -> (&mut WetAir, &mut Outside) {
        (&mut self.wet, &mut self.outside)
    }

    /// Each brake's push on its slack adjuster, the front axle's and then the bogies'.
    fn pushes(&self) -> [Newtons; 6] {
        let front = self.front.map(|b| self.net.get(b).map_or(Newtons::ZERO, BrakeChamber::push));
        let rear = self.rear.map(|b| self.net.get(b).map_or(Newtons::ZERO, SpringBrake::push));
        let ([a, b], [c, d, e, f]) = (front, rear);
        [a, b, c, d, e, f]
    }

    /// How far down the pedal goes for the wheels to be braked with `torque` together, N·m.
    pub(super) fn pedal_for(&self, torque: f64) -> f64 {
        let area = 2.0 * Diaphragm::of_type(24.0).area.value() + 4.0 * Diaphragm::of_type(30.0).area.value();
        let a_bar = self.drum.torque(Newtons::new(1e5 * area)).value();
        (BITE + torque.max(0.0) / a_bar) / PEDAL
    }

    /// The most the wheels' brakes hold together now, N·m.
    pub(super) fn torque(&self) -> f64 {
        self.pushes().into_iter().map(|p| self.drum.torque(p).value()).sum()
    }

    /// The tanks' pressures, bar: the wet one's, the front, rear and parking circuits'.
    pub(super) fn tanks(&self) -> [f64; 4] {
        self.tanks.map(|t| self.net.get(t).map_or(0.0, |r| r.pressure().value() / 1e5))
    }

    /// Bursts circuit `k`: 0 the front's, 1 the rear's, 2 the parking brakes' line.
    #[cfg(test)]
    pub(super) fn burst(&mut self, k: usize) {
        let hole = CubicMetersPerSecondPascal::new(4.0e-7);
        let valve = kn_net::fluid::Valve::new(self.circuits[k], Node::REFERENCE, hole, CRITICAL);
        self.net.add(valve);
    }

    /// Its state as saved; the rest is its design.
    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let net = self.net.save().map_err(|e| format!("saving a hauler's air: {e}"))?;
        let Outside { pressure, temperature, humidity } = self.outside;
        part::write(&(net, &self.wet, (pressure, temperature, humidity)), "a hauler's air")
    }

    /// Reads [`Air::save`]'s back.
    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (net, wet, day): (Vec<u8>, WetAir, (Pascals, Kelvin, f64)) = part::read(bytes, "a hauler's air")?;
        self.net.load(&net).map_err(|e| format!("reading a hauler's air: {e}"))?;
        self.wet = wet;
        self.outside = Outside { pressure: day.0, temperature: day.1, humidity: day.2 };
        Ok(())
    }
}
