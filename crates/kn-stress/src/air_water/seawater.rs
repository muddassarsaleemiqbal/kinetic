//! A boat whose engine is cooled by the sea (`docs/catalogue/marine.md`, `through_hull`): the planing workboat of [`super::boat`], her
//! starboard engine's cooling a circuit of its own ([`Cooling`]) that gives its heat to sea water ([`RawWater`]), drawn in by a brass fitting
//! through her bottom ([`SkinFitting`]).
//!
//! What stops the water boils the engine: a bag over the strainer at speed, though not at an idle, or a seacock left shut, which also burns
//! the vanes off the pump, so that opening it again does not help. And the fitting, eaten through its thread by the sea, breaks off when
//! somebody leans on it and lets the sea into her engine room, and then her bilge pump has all it can do.
//!
//! Her shaft comes in through a packed gland ([`Gland`]) that ought to drip: nipped up until it is dry it burns, and backed off it runs into her bilge.

use kn_couple_air_water::bilge::{Impeller, Place, Rating};
use kn_couple_air_water::{BilgePump, Hold, Swell};
use kn_couple_machines::{Cooling, CoolingInputs, CoolingSpec, RawWater, RawWaterSpec, SkinFitting};
use kn_flood::{Compartment, Flooding, Opening, Room};
use kn_hydro::gland::Gland;
use kn_math::DVec3;
use kn_net_core::{Domain, Network, Node};
use kn_net_dc::Battery;
use kn_physics::{BodyId, World};
use kn_units::{
    Amps, Coulombs, CubicMeters, CubicMetersPerSecond, Henries, Kelvin, KilogramMetersSquared, KilogramsPerCubicMeter,
    Meters, MetersPerSecond, MetersPerSecondSquared, NewtonMeters, Ohms, PascalSeconds, Pascals, RadiansPerSecond,
    Seconds, SquareMeters, VoltSecondsPerRadian, Watts,
};

use super::boat::{Boat, Class, GRAVITY, SEA};
use super::crew::Scene;
use super::fleet::{PER_FRAME, STEPS};
use super::seen::Seen;
use super::shell::compartments_at;

/// The sea's temperature and what the engine starts at, °C.
const WARMTH: [f64; 2] = [15.0, 80.0];
/// The heat her engine gives its water and its oil's cooler at full load, W, and its rated speed, rad/s.
const ENGINE: (f64, f64) = (45e3, 230.4);
/// The fitting's place in her bottom, by her engines, m, and its bore, m.
const FITTING: DVec3 = DVec3::new(-2.6, -0.62, 1.0);
const BORE: f64 = 0.038;
/// How long it has been in the sea when somebody leans on it, days, and how hard they lean, N·m.
const LEANS: (f64, f64) = (1_000.0, 100.0);
/// Her gland's place, m, its nut as it should be, turns from slack, nipped dry, and backed off; and sea water's thickness at 15 °C, Pa·s.
const GLAND: DVec3 = DVec3::new(-3.4, -0.6, 1.0);
const NUT: [f64; 3] = [1.5, 3.5, 0.0];
const THIN: PascalSeconds = PascalSeconds::new(1.22e-3);
/// How much of the strainer the bag covers.
const BAG: f64 = 0.985;

/// What is done to her.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Trouble {
    /// Nothing.
    #[default]
    Sound,
    /// Her gland is nipped up until it does not drip.
    Nipped,
    /// It is backed right off.
    Slack,
    /// A bag is drawn over the strainer.
    Bagged,
    /// Her seacock is shut, the strainer clean.
    Shut,
    /// It is opened again.
    Opened,
    /// The fitting breaks off.
    Parted,
}

/// How she does.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cooled {
    /// Her speed, m/s.
    pub speed: f64,
    /// Her engine's speed, rad/s.
    pub engine: f64,
    /// Its block's temperature and its coolant's, °C.
    pub block: [f64; 2],
    /// The sea water through its exchanger, kg/s.
    pub flow: f64,
    /// Its pump's rubber, °C, and the share of its vanes left.
    pub rubber: (f64, f64),
    /// Her gland's drip, drops a minute, how warm it is, °C, and how deep it has scored the shaft, mm.
    pub gland: [f64; 3],
    /// The water in her, m³, and what her bilge pump throws out, m³/s.
    pub bilge: [f64; 2],
}

/// The bench.
pub struct SeaWater {
    scene: Scene,
    boat: Option<Boat>,
    circuit: Option<(Network<f64>, Cooling)>,
    /// Her sea water's way in and its pump.
    pub raw: Option<RawWater>,
    /// Her fitting.
    pub fitting: SkinFitting,
    /// Her starboard shaft's gland, and its room.
    pub gland: Gland,
    room: usize,
    battery: Network<f64>,
    pump: BilgePump,
    /// What is done to her.
    pub trouble: Trouble,
}

impl Default for SeaWater {
    fn default() -> Self {
        Self::new()
    }
}

impl SeaWater {
    /// Her at rest, about to go.
    #[must_use]
    pub fn new() -> Self {
        let mut scene = Scene::new(None);
        let class = Class::Workboat;
        let mut boat = Boat::launch(scene.world_mut(), class, DVec3::ZERO, 0.0, false).ok();
        let rooms: Vec<Compartment> = compartments_at(class.size(), class.compartments(), class.amidships())
            .into_iter()
            .map(|s| Compartment::new(s, CubicMeters::ZERO))
            .collect();
        let engines = rooms.iter().position(|r| r.shell().vertices().iter().any(|v| v.x < FITTING.x));
        let room = engines.unwrap_or(0);
        let hole = Opening {
            area: SquareMeters::ZERO,
            ..Opening::round(FITTING, Meters::new(BORE), [Room::Sea, Room::Compartment(room)]).facing(DVec3::NEG_Y)
        };
        if let Some(boat) = &mut boat {
            boat.hold = Some(Hold::new(Flooding::new(rooms, vec![hole])));
        }
        let start = Kelvin::from_celsius(WARMTH[1]);
        let circuit = start.and_then(|start| {
            let spec = CoolingSpec::diesel(Watts::new(ENGINE.0), RadiansPerSecond::new(ENGINE.1))?;
            let mut net = Network::default();
            let cooling = Cooling::lay(&mut net, &spec, start);
            Some((net, cooling))
        });
        let mut battery = Network::default();
        let supply = battery.node(Domain::Electric);
        let charge = Coulombs::from_amp_hours(110.0);
        battery.add(Battery::lead_acid(supply, Node::REFERENCE, 6, Ohms::new(0.006), charge));
        let place = Place {
            room,
            sump: DVec3::new(-3.9, -0.87, 0.0),
            float: Meters::new(0.04),
            outlet: DVec3::new(-3.0, 0.5, 1.6),
            check: true,
        };
        let pump = BilgePump::new(&mut battery, supply, rating(), place);
        let raw =
            RawWaterSpec::diesel().zip(Kelvin::from_celsius(WARMTH[0])).map(|(spec, sea)| RawWater::new(spec, sea));
        let fitting = SkinFitting::brass(Meters::new(BORE));
        let gland = Gland::new(NUT[0], Kelvin::from_celsius(WARMTH[0]).unwrap_or(Kelvin::STANDARD_AMBIENT));
        Self { scene, boat, circuit, raw, fitting, gland, room, battery, pump, trouble: Trouble::Sound }
    }

    /// The bench's one act: the next trouble; after the last, a new boat.
    pub fn act(&mut self) {
        self.trouble = match self.trouble {
            Trouble::Sound => Trouble::Nipped,
            Trouble::Nipped => Trouble::Slack,
            Trouble::Slack => Trouble::Bagged,
            Trouble::Bagged => Trouble::Shut,
            Trouble::Shut => Trouble::Opened,
            Trouble::Opened => Trouble::Parted,
            Trouble::Parted => return *self = Self::new(),
        };
        let [right, nipped, slack] = NUT;
        let nut = match self.trouble {
            Trouble::Nipped => nipped,
            Trouble::Slack => slack,
            _ => right,
        };
        self.gland.nip(nut - self.gland.turns());
        if let Some(raw) = &mut self.raw {
            raw.covered = if self.trouble == Trouble::Bagged { BAG } else { 0.0 };
            raw.seacock = if self.trouble == Trouble::Shut { 0.0 } else { 1.0 };
        }
        if self.trouble == Trouble::Parted {
            self.fitting.stand(Seconds::from_hours(24.0 * LEANS.0));
            self.lean(NewtonMeters::new(LEANS.1));
        }
    }

    /// Somebody leans on the fitting with `moment`: it holds, or it is off and the sea comes in by its bore.
    pub fn lean(&mut self, moment: NewtonMeters) {
        let hold = self.boat.as_mut().and_then(|b| b.hold.as_mut());
        if moment.value() >= self.fitting.bears().value()
            && let Some(hole) = hold.and_then(|h| h.flooding.openings_mut().first_mut())
        {
            hole.area = SquareMeters::new(core::f64::consts::FRAC_PI_4 * BORE * BORE);
        }
    }

    /// One 60 fps frame.
    pub fn frame(&mut self) {
        let dt = Seconds::new(1.0 / f64::from(STEPS));
        for _ in 0..PER_FRAME {
            self.cool(dt);
            self.drip(dt);
            self.empty(dt);
            let world = &mut self.scene.world;
            if let Some(boat) = &mut self.boat {
                let _ = boat.load(world, &|_| Meters::ZERO, Swell::CALM, dt);
            }
            let _ = self.scene.step();
        }
    }

    /// Whether the sea still gets to her pump: not by a fitting that is off, nor one out of the water.
    fn draws(&self) -> bool {
        let boat = self.boat.as_ref();
        let whole =
            boat.and_then(|b| b.hold.as_ref()?.flooding.openings().first()).is_some_and(|o| o.area.value() <= 0.0);
        let pose = boat.and_then(|b| self.scene.world().pose(b.body()));
        whole && pose.is_some_and(|p| p.transform_point(FITTING).y < 0.0)
    }

    /// Her sea water's pump and her engine's circuit.
    fn cool(&mut self, dt: Seconds) {
        let sea = self.draws().then(|| Kelvin::from_celsius(WARMTH[0])).flatten();
        let Some((net, cooling)) = &mut self.circuit else { return };
        let Some(drive) = self.boat.as_mut().and_then(|b| b.drives.last_mut()) else { return };
        let (Some(raw), Some(air)) = (&mut self.raw, Kelvin::from_celsius(WARMTH[0])) else { return };
        let omega = drive.speed();
        let flow = raw.turn(RadiansPerSecond::new(omega), sea.map(|t| (KilogramsPerCubicMeter::new(SEA), t)), dt);
        cooling.sea(Some((flow, air)));
        let inputs = CoolingInputs {
            omega,
            heat: drive.heat,
            cooler: drive.oil,
            gas: 0.0,
            air: (DVec3::ZERO, KilogramsPerCubicMeter::new(1.225), air),
        };
        cooling.drive(net, &inputs, dt);
        if net.step(dt).is_ok() {
            drive.coolant = cooling.block(net);
        }
    }

    /// Her gland, and what it lets in.
    fn drip(&mut self, dt: Seconds) {
        let Some(boat) = &mut self.boat else { return };
        let Some(pose) = self.scene.world().pose(boat.body()) else { return };
        let turns = boat.drives.last().map_or(0.0, |d| d.turning().1);
        let over = Pascals::new(SEA * GRAVITY * kn_math::det::max(-pose.transform_point(GLAND).y, 0.0));
        let sea = Kelvin::from_celsius(WARMTH[0]).unwrap_or(Kelvin::STANDARD_AMBIENT);
        self.gland.step(MetersPerSecond::new(0.5 * self.gland.shaft.value() * turns), (sea, over), THIN, dt);
        if let Some(hold) = &mut boat.hold {
            let _ = hold.flooding.pour(self.room, self.gland.leaks(over, THIN) * dt);
        }
    }

    /// Her bilge pump, on its float.
    fn empty(&mut self, dt: Seconds) {
        let world: &World = &self.scene.world;
        let Some(boat) = &mut self.boat else { return };
        let (Some(pose), Some(hold)) = (world.pose(boat.hull.body), &mut boat.hold) else { return };
        let placed = (pose.position, pose.rotation);
        self.pump.ask(&mut self.battery, &hold.flooding, placed);
        if self.battery.step(dt).is_ok() {
            let around = (KilogramsPerCubicMeter::new(SEA), MetersPerSecondSquared::new(GRAVITY), Meters::ZERO);
            let _ = self.pump.turn(&self.battery, &mut hold.flooding, placed, around, dt);
        }
    }

    /// The world.
    #[must_use]
    pub const fn world(&self) -> &World {
        self.scene.world()
    }

    /// Where she is.
    #[must_use]
    pub fn place(&self) -> Option<DVec3> {
        Some(self.world().pose(self.boat.as_ref()?.body())?.position)
    }

    /// Her body, whose shell is drawn for it.
    #[must_use]
    pub fn body(&self) -> Option<BodyId> {
        self.boat.as_ref().map(Boat::body)
    }

    /// Her hull's shell where it is, as triangles, to draw.
    #[must_use]
    pub fn hull(&self) -> Vec<[DVec3; 3]> {
        self.boat.as_ref().map(|b| b.faces(self.world())).unwrap_or_default()
    }

    /// Her screws and rudders, to draw.
    #[must_use]
    pub fn seen(&self) -> Seen {
        let mut out = Seen::default();
        if let Some(boat) = &self.boat {
            boat.show(self.world(), &mut out);
        }
        out
    }

    /// How she does.
    #[must_use]
    pub fn cooled(&self) -> Option<Cooled> {
        let boat = self.boat.as_ref()?;
        let ((net, cooling), raw) = (self.circuit.as_ref()?, self.raw.as_ref()?);
        let (v, _) = self.world().velocity(boat.body())?;
        let deep = -self.world().pose(boat.body())?.transform_point(GLAND).y;
        let over = Pascals::new(SEA * GRAVITY * kn_math::det::max(deep, 0.0));
        Some(Cooled {
            speed: v.length(),
            engine: boat.drives.last()?.speed(),
            block: [cooling.block(net), cooling.coolant(net)].map(|t| t - 273.15),
            flow: raw.flow().value(),
            rubber: (raw.rubber.to_celsius(), raw.vanes),
            gland: [self.gland.drops(over, THIN), self.gland.own().to_celsius(), 1e3 * self.gland.scored().value()],
            bilge: [boat.flooded(), self.pump.pump.flow().value()],
        })
    }
}

/// Her bilge pump: 2 L/s against 1.5 m and half a metre of hose at 300 rad/s, 9 A at 12 V.
fn rating() -> Rating {
    Rating {
        impeller: Impeller {
            speed: RadiansPerSecond::new(300.0),
            flow: CubicMetersPerSecond::new(2.0e-3),
            head: Meters::new(2.0),
            efficiency: 0.4,
            hose: Meters::new(0.5),
            inertia: KilogramMetersSquared::new(2e-4),
        },
        motor: VoltSecondsPerRadian::new(0.036),
        armature: (Ohms::new(0.14), Henries::new(1e-4)),
        fuse: Amps::new(25.0),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Runs her for `seconds`; how she does at the end.
    fn runs(boat: &mut SeaWater, seconds: u32) -> Cooled {
        for _ in 0..60 * seconds {
            boat.frame();
        }
        let out = boat.cooled().unwrap();
        println!("{:?} {out:.2?}", boat.trouble);
        out
    }

    /// Sound, 1.65 kg/s holds the block under 90 °C and her gland drips; nipped up it stops and warms, backed off it runs. Through a bag 0.07 kg/s carries less than the 20 kW it is given, and it warms by some
    /// 3 °C a minute. With the seacock shut it boils in three minutes, the pump's vanes gone, so that opening it sends nothing. Then the
    /// fitting goes, 38 mm of sea at some 2 L/s, and the bilge pump runs.
    #[test]
    fn it_boils_burns_its_pump_and_floods() {
        let mut boat = SeaWater::new();
        let sound = runs(&mut boat, 60);
        assert!((1.6..1.7).contains(&sound.flow) && sound.block[0] < 90.0);
        boat.act();
        let nipped = runs(&mut boat, 60);
        assert!(nipped.gland[0] < 1.0 && nipped.gland[1] > sound.gland[1] + 15.0);
        boat.act();
        let slack = runs(&mut boat, 5);
        assert!((2.0..60.0).contains(&sound.gland[0]) && slack.gland[0] > 50.0 * sound.gland[0]);
        boat.act();
        let slight = runs(&mut boat, 30);
        let bagged = runs(&mut boat, 60);
        assert!((0.05..0.09).contains(&bagged.flow) && (2.0..5.0).contains(&(bagged.block[0] - slight.block[0])));
        boat.act();
        let _ = runs(&mut boat, 30);
        let shut = runs(&mut boat, 160);
        assert!(shut.block[0] > 120.0 && shut.rubber.1 == 0.0 && shut.flow == 0.0);
        boat.act();
        let opened = runs(&mut boat, 10);
        assert_eq!(opened.flow, 0.0);
        boat.act();
        let entering = runs(&mut boat, 30);
        let kept = runs(&mut boat, 120);
        assert!((0.04..0.08).contains(&entering.bilge[0]), "{entering:?}");
        assert!(kept.bilge[1] > 1e-3 && kept.bilge[0] < 0.2, "{kept:?}");
    }
}
