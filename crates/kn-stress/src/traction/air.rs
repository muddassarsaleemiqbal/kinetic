//! Air a vehicle rides on ([`kn_couple_traction::Aired`]): springs hung in pairs across it, each kept at its height by a valve of its
//! own from one main reservoir. [`Kit`] is what a kind of vehicle has: a coach's springs have tanks beside them, and a duplex check
//! between a bogie's two, so that neither can stand alone when the other bursts.

use kn_couple_traction::{Aired, Hitch, Rates};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_fluid::{AIR, AirSpring, BellowsSpec, DuplexCheck, LevellingValve, Pipe, Receiver, Valve, Walls};
use kn_physics::World;
use kn_units::{CubicMeters, CubicMetersPerSecondPascal, Kelvin, Meters, Newtons, Pascals};

/// What a kind of vehicle rides on.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Kit {
    /// Each of its springs.
    pub spring: BellowsSpec,
    /// The tank beside each, m³, and the bore and length of the pipe to it, m.
    pub tank: Option<[f64; 3]>,
    /// Its main reservoir, m³, and what that is kept at, bar.
    pub main: [f64; 2],
    /// A levelling valve's passage, m³/(s·Pa), its slack and the height past that at which it is wide open, m.
    pub levelling: [f64; 3],
    /// The passage of the duplex check between each two of its springs, and what opens it, bar.
    pub duplex: Option<[f64; 2]>,
}

impl Kit {
    /// A coach's: Docquier's spring, tank and pipe, and a check that opens at 1.47 bar (Prado and others, 2011). Its main reservoir,
    /// of the 8 to 10 bar its line is kept at, and its valves, for a full coach taken up within a station stop, are estimates.
    pub const COACH: Self = Self {
        spring: BellowsSpec::COACH,
        tank: Some([0.027, 0.018, 1.0]),
        main: [0.5, 9.0],
        levelling: [1e-8, 0.004, 0.03],
        duplex: Some([5e-8, 1.47]),
    };

    /// A lorry's drive axle on four bellows, two a side, from a reservoir of 60 L at 9 bar: estimates of the class.
    pub const LORRY: Self = Self {
        spring: BellowsSpec::TRAILER.beside(2.0),
        tank: None,
        main: [0.06, 9.0],
        levelling: [5e-9, 0.004, 0.03],
        duplex: None,
    };
}

/// A split bellows' passage: half the choked flow through a hole of 60 mm. A lobe that is split lets go within a second.
const SPLIT: f64 = 2.8e-6;
/// A valve's critical pressure ratio.
const CRITICAL: f64 = 0.3;

/// A vehicle's air and what rides on it. Saved as the network's state and put back into one plumbed the same way.
#[derive(serde::Deserialize)]
#[serde(try_from = "Kept")]
pub struct Air {
    kit: Kit,
    net: Network<f64>,
    main: Node,
    /// Each spring's body and what it stands on, in the order they were hung.
    bags: Vec<(Aired, Node, Handle<Valve>)>,
    /// The pressure they are charged to, Pa.
    charge: f64,
}

/// A vehicle's air as it is saved: its network's state, what rides on it, and what it was charged to.
#[derive(serde::Serialize, serde::Deserialize)]
struct Kept {
    kit: Kit,
    state: Vec<u8>,
    riding: Vec<Aired>,
    charge: f64,
}

impl serde::Serialize for Air {
    fn serialize<S: serde::Serializer>(&self, out: S) -> Result<S::Ok, S::Error> {
        let state = self.net.save().map_err(serde::ser::Error::custom)?;
        Kept { kit: self.kit, state, riding: self.bags.iter().map(|b| b.0).collect(), charge: self.charge }
            .serialize(out)
    }
}

impl TryFrom<Kept> for Air {
    type Error = kn_save::Error;

    fn try_from(kept: Kept) -> Result<Self, Self::Error> {
        let mut air = Self::charged(kept.kit, kept.charge);
        for riding in kept.riding {
            let (.., bag, split) = air.plumb();
            air.bags.push((riding, bag, split));
        }
        air.net.load(&kept.state)?;
        Ok(air)
    }
}

impl Air {
    /// `kit`'s main reservoir charged, for springs that each carry `load`.
    #[must_use]
    pub fn new(kit: Kit, load: Newtons) -> Self {
        Self::charged(kit, load.value() / kit.spring.area.value())
    }

    /// The main reservoir charged, for springs charged to `charge` Pa.
    fn charged(kit: Kit, charge: f64) -> Self {
        let mut net = Network::default();
        let main = net.node(Domain::Pneumatic);
        let [volume, bar] = kit.main;
        let bar = Pascals::from_bar(bar);
        net.add(tank(main, volume, Walls::Isothermal).charged(bar));
        net.set_potential(main, bar.value());
        Self { kit, net, main, bags: Vec::new(), charge }
    }

    /// Hangs a spring between a point of the body `over` it and one of the bogie or carrier `under` it; every second one shares the
    /// kit's duplex check with the one before. `None` where the world refuses it.
    pub fn hang(&mut self, world: &mut World, ends: (Hitch, Hitch), rubber: Rates) -> Option<()> {
        let (spring, levels, bag, split) = self.plumb();
        let aired = Aired::new(world, ends, rubber, spring, Some((levels, self.kit.spring.height))).ok()?;
        self.bags.push((aired, bag, split));
        Some(())
    }

    /// One more spring's air: the spring, its valve, its node and its split.
    fn plumb(&mut self) -> (Handle<AirSpring>, Handle<LevellingValve>, Node, Handle<Valve>) {
        let passage = CubicMetersPerSecondPascal::new;
        let bar = Pascals::new(self.charge);
        let bag = self.net.node(Domain::Pneumatic);
        self.net.set_potential(bag, bar.value());
        if let Some([volume, bore, length]) = self.kit.tank {
            let beside = self.net.node(Domain::Pneumatic);
            self.net.set_potential(beside, bar.value());
            self.net.add(tank(beside, volume, Walls::Insulated).charged(bar));
            let pipe = (Meters::new(bore), Meters::new(length));
            self.net.add(Pipe::new(bag, beside, pipe, AIR, Kelvin::STANDARD_AMBIENT));
        }
        let spring = AirSpring::new(bag, self.kit.spring, AIR, Walls::Insulated, Kelvin::STANDARD_AMBIENT).charged(bar);
        let spring = self.net.add(spring);
        let [c, slack, wide] = self.kit.levelling;
        let levels = LevellingValve::new([self.main, bag], passage(c), Meters::new(slack), Meters::new(wide));
        let levels = self.net.add(levels);
        let mut split = Valve::new(bag, Node::REFERENCE, passage(SPLIT), CRITICAL);
        split.set_opening(0.0);
        let split = self.net.add(split);
        if self.bags.len() % 2 == 1
            && let (Some((_, other, _)), Some([c, opens])) = (self.bags.last(), self.kit.duplex)
        {
            self.net.add(DuplexCheck::new([*other, bag], passage(c), Pascals::from_bar(opens)));
        }
        (spring, levels, bag, split)
    }

    /// Solves its air for a coming step and sets its springs. False where it does not solve or the world refused a row.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let net = &mut self.net;
        self.bags.iter_mut().all(|(b, ..)| b.sense(world, net))
            && net.solve(world.settings().step).is_ok()
            && self.bags.iter_mut().all(|(b, ..)| b.push(world, net))
    }

    /// Takes it on after the world's step.
    pub fn finish(&mut self, world: &World) {
        for (bag, ..) in &self.bags {
            bag.finish(world, &mut self.net, world.settings().step);
        }
        self.net.commit();
    }

    /// Splits the spring hung `k`th.
    pub fn split(&mut self, k: usize) {
        if let Some(split) = self.bags.get(k).and_then(|(.., split)| self.net.get_mut(*split)) {
            split.set_opening(1.0);
        }
    }

    /// What it is built of.
    #[must_use]
    pub const fn kit(&self) -> &Kit {
        &self.kit
    }

    /// Each spring's gauge pressure and how high it stands.
    pub fn bags(&self, world: &World) -> impl Iterator<Item = (Pascals, Meters)> {
        self.bags.iter().map(|(bag, node, _)| {
            let stands = bag.height(world).map_or(Meters::new(0.0), |h| h.0);
            (Pascals::new(self.net.potential(*node)), stands)
        })
    }

    /// The main reservoir's gauge pressure.
    #[must_use]
    pub fn main(&self) -> Pascals {
        Pascals::new(self.net.potential(self.main))
    }
}

/// `volume` m³ of air at rest at `node`.
fn tank(node: Node, volume: f64, walls: Walls) -> Receiver {
    Receiver::new(node, CubicMeters::new(volume), AIR, walls, Kelvin::STANDARD_AMBIENT)
}
