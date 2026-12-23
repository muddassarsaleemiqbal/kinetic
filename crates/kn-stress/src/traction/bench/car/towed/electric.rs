//! A trailer's electric brakes (`docs/catalogue/towing.md`, `brake_controller_electric`): a controller in the car that feels it slow, a wire down to the
//! trailer, and in each drum a magnet that the drum drags round and that so spreads the shoes.

use kn_couple_traction::{BrakeLead, Controller, Magnet, MagnetSpec, Shoes, Stands};
use kn_math::{DVec3, det};
use kn_net_core::{Domain, Network, Node};
use kn_net_dc::Battery;
use kn_physics::{BodyId, World};
use kn_units::{Coulombs, Meters, MetersPerSecondSquared, NewtonMeters, Ohms, Radians, Seconds, SquareMeters};

/// The car's battery with its alternator up (estimates: 70 A·h, 8 mΩ).
const BATTERY: (f64, f64) = (70.0, 0.008);
/// The wire: how long from the controller to the axle, m, and its copper's section as it should be, and as bell wire, m².
const WIRE: (f64, [f64; 2]) = (8.0, [2.5e-6, 0.5e-6]);
/// The drum, m, and its linings' and its face's friction.
const DRUM: f64 = 0.254;
const RUBS: f64 = 0.4;
/// How hard its brakes stop the trailer by itself at full voltage, in g, which its driver sets the controller's gain by.
const STRONG: f64 = 1.0;

/// The brakes of a trailer's one axle.
pub(super) struct Electric {
    net: Network<f64>,
    lead: BrakeLead,
    control: Controller,
    shoes: Shoes,
    magnets: [Magnet; 2],
    turned: [f64; 2],
    /// The car's speed along itself at the last step, m/s.
    speed: Option<f64>,
    /// The share of the battery's voltage it gives now.
    pub duty: f64,
}

impl Electric {
    /// On a wire as it should be, or a `thin` one.
    pub fn new(thin: bool) -> Self {
        let mut net = Network::default();
        let supply = net.node(Domain::Electric);
        let (holds, inside) = BATTERY;
        let battery =
            Battery::lead_acid(supply, Node::REFERENCE, 6, Ohms::new(inside), Coulombs::from_amp_hours(holds));
        net.add(battery);
        let (length, [stout, bell]) = WIRE;
        let wire = (Meters::new(length), SquareMeters::new(if thin { bell } else { stout }));
        let spec = MagnetSpec::twelve_inch();
        let lead = BrakeLead::lay(&mut net, supply, wire, (spec, 2));
        Self {
            net,
            lead,
            control: Controller::matched(STRONG),
            shoes: Shoes::car(Meters::new(DRUM), Stands::Linked),
            magnets: [Magnet::new(spec); 2],
            turned: [0.0; 2],
            speed: None,
            duty: 0.0,
        }
    }

    /// A step of `dt` behind `car`, whose brake lamps are `lit`, its wheels `turned` so far forward, rad: what each brake holds its wheel with.
    pub fn step(&mut self, world: &World, car: BodyId, lit: bool, turned: [f64; 2], dt: Seconds) -> [NewtonMeters; 2] {
        let nose = world.pose(car).map_or(DVec3::X, |p| p.rotation * DVec3::X);
        let speed = world.velocity(car).map_or(0.0, |v| v.0.dot(nose));
        let along = (speed - self.speed.unwrap_or(speed)) / dt.value();
        self.speed = Some(speed);
        let up = Radians::new(libm::asin(det::clamp(nose.y, -1.0, 1.0)));
        self.duty = self.control.duty((lit, 0.0), MetersPerSecondSquared::new(along), up, dt);
        self.lead.set(&mut self.net, self.duty, true);
        let _ = self.net.step(dt);
        let mut out = [NewtonMeters::ZERO; 2];
        for (n, magnet) in self.magnets.iter_mut().enumerate() {
            let (Some(now), Some(was), Some(out)) = (turned.get(n), self.turned.get_mut(n), out.get_mut(n)) else {
                continue;
            };
            magnet.turn(Radians::new(now - *was), self.lead.current(&self.net, n), RUBS);
            *was = *now;
            // One that grabs holds its wheel as hard as any tyre can ask.
            *out = NewtonMeters::new(det::min(magnet.torque(&self.shoes, RUBS).value(), 1e4));
        }
        out
    }

    /// What its magnets take together, A.
    pub fn amps(&self) -> f64 {
        [0, 1].map(|n| self.lead.current(&self.net, n).value()).iter().sum()
    }
}
