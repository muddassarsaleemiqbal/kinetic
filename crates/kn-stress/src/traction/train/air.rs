//! A coach's air: a spring with its tank either side of each bogie ([`kn_couple_traction::Aired`]), each kept at its height by a
//! valve of its own from the main reservoir, and a duplex check between a bogie's two, so that neither can stand alone when the
//! other bursts.

use kn_couple_traction::{Aired, Hitch, Rates};
use kn_net_core::{Domain, Handle, Network, Node};
use kn_net_fluid::{AIR, AirSpring, BellowsSpec, DuplexCheck, LevellingValve, Pipe, Receiver, Valve, Walls};
use kn_physics::World;
use kn_units::{CubicMeters, CubicMetersPerSecondPascal, Kelvin, Meters, Newtons, Pascals};

/// Each spring, and its tank and the pipe between them, m³ and m: Docquier's.
const SPRING: BellowsSpec = BellowsSpec::COACH;
const TANK: f64 = 0.027;
const PIPE: (Meters, Meters) = (Meters::new(0.018), Meters::new(1.0));
/// The main reservoir and its pressure, m³ and bar: a coach's, of the 8 to 10 its line is kept at (estimates).
const MAIN: (f64, f64) = (0.5, 9.0);
/// A levelling valve's passage, m³/(s·Pa), its slack and the height past that at which it is wide open, m: estimates, for a full
/// coach taken up within a station stop.
const LEVELLING: (f64, f64, f64) = (1e-8, 0.004, 0.03);
/// The duplex check's passage, and what opens it, bar (Prado and others, 2011).
const DUPLEX: (f64, f64) = (5e-8, 1.47);
/// A split bellows' passage: half the choked flow through a hole of 60 mm. A lobe that is split lets go within a second.
const SPLIT: f64 = 2.8e-6;
/// A valve's critical pressure ratio.
const CRITICAL: f64 = 0.3;

/// How high its springs stand.
pub const fn height() -> Meters {
    SPRING.height
}

/// A coach's air and what rides on it. Saved as the network's state and put back into one plumbed the same way.
#[derive(serde::Deserialize)]
#[serde(try_from = "Kept")]
pub struct Air {
    net: Network<f64>,
    main: Node,
    /// Each spring's body and what it stands on, in the order they were hung.
    bags: Vec<(Aired, Node, Handle<Valve>)>,
    /// The pressure they are charged to, Pa.
    charge: f64,
}

/// A coach's air as it is saved: its network's state, what rides on it, and what it was charged to.
#[derive(serde::Serialize, serde::Deserialize)]
struct Kept {
    state: Vec<u8>,
    riding: Vec<Aired>,
    charge: f64,
}

impl serde::Serialize for Air {
    fn serialize<S: serde::Serializer>(&self, out: S) -> Result<S::Ok, S::Error> {
        let state = self.net.save().map_err(serde::ser::Error::custom)?;
        Kept { state, riding: self.bags.iter().map(|b| b.0).collect(), charge: self.charge }.serialize(out)
    }
}

impl TryFrom<Kept> for Air {
    type Error = kn_save::Error;

    fn try_from(kept: Kept) -> Result<Self, Self::Error> {
        let mut air = Self::charged(kept.charge);
        for riding in kept.riding {
            let (.., bag, split) = air.plumb();
            air.bags.push((riding, bag, split));
        }
        air.net.load(&kept.state)?;
        Ok(air)
    }
}

impl Air {
    /// The main reservoir charged, for springs that each carry `load`.
    #[must_use]
    pub fn new(load: Newtons) -> Self {
        Self::charged(load.value() / SPRING.area.value())
    }

    /// The main reservoir charged, for springs charged to `charge` Pa.
    fn charged(charge: f64) -> Self {
        let mut net = Network::default();
        let main = net.node(Domain::Pneumatic);
        let (volume, bar) = MAIN;
        let bar = Pascals::from_bar(bar);
        net.add(tank(main, volume, Walls::Isothermal).charged(bar));
        net.set_potential(main, bar.value());
        Self { net, main, bags: Vec::new(), charge }
    }

    /// Hangs a spring between a point of the body `over` it and one of the bogie `under` it; every second one shares a duplex check
    /// with the one before. `None` where the world refuses it.
    pub fn hang(&mut self, world: &mut World, ends: (Hitch, Hitch), rubber: Rates) -> Option<()> {
        let (spring, levels, bag, split) = self.plumb();
        let aired = Aired::new(world, ends, rubber, spring, Some((levels, SPRING.height))).ok()?;
        self.bags.push((aired, bag, split));
        Some(())
    }

    /// One more spring's air: the spring, its valve, its node and its split.
    fn plumb(&mut self) -> (Handle<AirSpring>, Handle<LevellingValve>, Node, Handle<Valve>) {
        let passage = CubicMetersPerSecondPascal::new;
        let bar = Pascals::new(self.charge);
        let [bag, beside] = [(); 2].map(|()| self.net.node(Domain::Pneumatic));
        self.net.add(tank(beside, TANK, Walls::Insulated).charged(bar));
        self.net.add(Pipe::new(bag, beside, PIPE, AIR, Kelvin::STANDARD_AMBIENT));
        let spring = AirSpring::new(bag, SPRING, AIR, Walls::Insulated, Kelvin::STANDARD_AMBIENT).charged(bar);
        let spring = self.net.add(spring);
        let (c, slack, wide) = LEVELLING;
        let levels = LevellingValve::new([self.main, bag], passage(c), Meters::new(slack), Meters::new(wide));
        let levels = self.net.add(levels);
        let mut split = Valve::new(bag, Node::REFERENCE, passage(SPLIT), CRITICAL);
        split.set_opening(0.0);
        let split = self.net.add(split);
        for node in [bag, beside] {
            self.net.set_potential(node, bar.value());
        }
        if self.bags.len() % 2 == 1
            && let Some((_, other, _)) = self.bags.last()
        {
            let (c, opens) = DUPLEX;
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
