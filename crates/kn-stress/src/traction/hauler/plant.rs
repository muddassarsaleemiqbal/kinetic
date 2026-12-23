//! The hauler as a whole machine (`docs/catalogue/coverage-machines.md`, ADT; decisions §1120 to §1122), in place of a force at its wheels and drums
//! full of air.
//!
//! - **Its engine** is a 250 kW six on its own circuits. It drives all six wheels through a converter, a powershift box and a transfer case whose
//!   differential gives the front axle a third of the torque and lets it run at its own speed round a bend; the bogie's two axles share a shaft.
//! - **It folds** by two rams between its front frame and the joint's yoke. A steering unit meters their oil by the turning of its wheel. With
//!   the engine dead a second pump, on the box's output, feeds it for as long as the truck rolls.
//! - **Its body** goes up on two rams on the same pump ([`super::bed`]), once the steering has what it wants.
//! - **Its brakes** are discs in oil on stored oil ([`Brakes`]). Each axle's heat its own oil ([`OilDiscs`]): on a long hill down that is what
//!   gives out first.
//! - **Its retarder** sits on the box's output and brakes with no wear. What it takes goes into the engine's water, and its control lets go of the
//!   truck as that nears its boil.

use kn_couple_traction::GroundTyre;
use kn_math::DVec3;
use kn_net::fluid::{SensingPump, SteeringSpec, Unloader};
use kn_net::{Handle, Network, Settings};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, JointId, JointKind, RowSide, World};
use kn_units::{Joules, JoulesPerKelvin, Kelvin, NewtonMeters, Pascals, Seconds, WattsPerKelvin};
use kn_wear::{OilDiscSpec, OilDiscs};

use super::bed::Bed;
use super::build::{FOLD, MASS, Wheel};
use crate::Coupled;
use crate::machines::bank::{Bank, Section, Size, Work};
use crate::machines::powertrain::{Gears, HAULER, Motor, Powertrain};
use crate::machines::wet_brakes::{BrakeGauge, BrakeSpec, Brakes, BrakesKept, pistons};
use crate::rig::Rig;
use crate::save::part;
use crate::scenes::machine::{Act, pinned};
use crate::traction::crawler::body;

/// Its axles' and hubs' gears after the box, and the front axle's share of the torque.
const FINAL: f64 = 4.75;
const SHARE: f64 = 1.0 / 3.0;
/// How fast the engine turns when its box goes up a group, rad/s, 1,750 rpm, how fast it would have to turn in the group below for the box to go
/// back down, and the least time between two steps, s.
const TURNS: [f64; 2] = [183.0, 160.0];
const HOLDS: f64 = 0.8;
/// Its engine's rated speed, rad/s, and its pump for the steering and the body: 200 cm³ a turn.
const RATED: f64 = 1900.0 * core::f64::consts::PI / 30.0;
const PUMP: Size = Size { pump: 200.0, rated: RATED, torque: 900.0, margin: 20.0, highest: 250.0, relief: 380.0 };
/// The tipping rams' flow at full lever, L/min: up in a quarter of a minute.
const TIPS: f64 = 350.0;
/// The share of its rated speed he runs the engine at to tip.
const REVS: f64 = 0.9;
/// The second pump that steers it with the engine dead, cm³ for a turn of the box's output, and its relief valve, bar.
const SECOND: (f64, f64) = (250.0, 140.0);
/// Its steering unit: 500 cm³ a turn, amplified four times, for 170 L/min: four and a half turns from stop to stop.
const UNIT: (f64, f64, f64) = (500.0, 170.0, 4.0);
/// The steering rams: bore, rod, stroke and hose, m, their length shut, and where they are pinned either side: on the front frame and on the yoke,
/// ahead of the joint and out from the middle.
const RAMS: (f64, f64, f64, f64) = (0.100, 0.050, 0.68, 2.0);
const SHUT: f64 = 0.84;
const PINS: [[f64; 2]; 2] = [[0.95, 0.40], [-0.30, 0.45]];
/// The steering wheel: its mass, kg, its inertia, kg m², how hard and how fast a hand turns it, N·m and rad/s, and how many turns he gives for a
/// radian of fold missed, 1/s.
const HELM: (f64, f64) = (2.5, 0.06);
const HAND: (f64, f64, f64) = (60.0, 9.4, 40.0);
/// Its brakes. Each wheel has 100 cm² that beat 5 kN of springs over the 1.6 mm of eight gaps, eight faces 0.16 m out at 0.1 in oil and five to
/// one after them in the hub. Two dry calipers park the transfer case's output, 0.22 m out at 0.35, on springs of 60 kN.
const BRAKES: BrakeSpec = BrakeSpec {
    pump: 14.0,
    gas: 1.0e-3,
    lands: 6e-6,
    circuits: [(pistons(0.02, 1.0e4, 1.6e-3, 8e8), REACH), (pistons(0.04, 2.0e4, 1.6e-3, 1.6e9), REACH)],
    parks: (pistons(0.011, 6.0e4, 1.5e-3, 8e8), 4.0 * 0.22 * 0.35),
};
const REACH: f64 = 8.0 * 0.16 * 0.1 * 5.0;
/// An axle's discs: 40 kg of plates, 35 L of oil with the iron that it wets, and what they pass, the last through its housing alone
/// (estimates).
const DISCS: OilDiscSpec = OilDiscSpec {
    steel: JoulesPerKelvin::new(20e3),
    oil: JoulesPerKelvin::new(110e3),
    passes: WattsPerKelvin::new(9e3),
    cools: WattsPerKelvin::new(150.0),
};
/// The retarder's torque, N·m, from which speed of the box's output it has it, rad/s, and the water's temperatures its control begins to let go at
/// and has let go at, K (as `machines/truck`'s).
const RETARDER: (f64, f64) = (6_500.0, 25.0);
const LETS_GO: [f64; 2] = [373.15, 381.15];
/// The most he brakes with, m/s², the share of it he asks for each m/s over the speed wanted, its build-up, 1/s, and the speed over it that he
/// lets go by.
const HARD: f64 = 3.0;
const FOOT: (f64, f64) = (0.12, 0.25);

/// What its driver does.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hands {
    /// The speed he holds, m/s: up a hill with the engine, down one with the retarder and the brakes.
    pub speed: f64,
    /// Whether he has the retarder on, the parking brake on, and the engine's key off.
    pub retards: bool,
    /// The parking brake.
    pub parks: bool,
    /// The key.
    pub off: bool,
    /// The body's lever, from −1, down, to 1, up.
    pub tips: f64,
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Panel {
    /// Its engine, rpm.
    pub rpm: f64,
    /// Its water, °C.
    pub water: f64,
    /// Its brakes, and each axle's oil and faces, °C: the front, the bogie's two.
    pub brakes: BrakeGauge,
    /// The axles' oil.
    pub oil: [f64; 3],
    /// Their faces.
    pub faces: [f64; 3],
    /// How far its crank and its shafts to the axles have turned, rad, and how fast, rad/s.
    pub turns: [(f64, f64); 2],
    /// Whether the cab warns of the axles' oil.
    pub warns: bool,
    /// Its retarder's heat, kW, and its brakes', kW.
    pub retarder: f64,
    /// The brakes'.
    pub braked: f64,
    /// How far its body is up, degrees, and the pressure under its rams, bar.
    pub body: (f64, f64),
    /// What its load weighed when the body last went up, t.
    pub weighed: Option<f64>,
    /// How hard his hand turns the wheel, N·m.
    pub hand: f64,
    /// Whether the second pump has to steer it.
    pub second: bool,
    /// Network steps that failed or did not converge.
    pub unsolved: u32,
}

/// What a save keeps besides the networks and the powertrain.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
struct Kept {
    hands: Hands,
    discs: [OilDiscs; 3],
    /// What his foot has built up, 0 to 1, and the heat the brakes made over the last step, W.
    built: f64,
    braked: f64,
    /// The box's group, and how long it has been in it, s.
    gear: (usize, f64),
}

/// A save's parts: its own, its steering's network, its brakes' and its powertrain's.
type Saved = (Kept, [Vec<u8>; 2], (BrakesKept, [Vec<u8>; 2]), Vec<u8>);

/// The machinery.
pub(crate) struct Plant {
    power: Powertrain,
    oil: Coupled<f64>,
    /// The tipping rams' section of the bank, its pump, and the valve that lets the second pump's oil go round.
    tips: Section,
    pumps: (Handle<SensingPump>, Handle<Unloader>),
    brakes: Brakes,
    /// The steering wheel's shaft and the hand's row on it.
    helm: (JointId, ExternalRowId),
    /// Its bodies that a drawing shows: the steering wheel.
    pub wheel: BodyId,
    kept: Kept,
}

/// The box's lowest group whose engine turns no faster than `turns` at `speed`, m/s, on wheels of `radius`.
fn group(speed: f64, radius: f64, turns: f64) -> usize {
    let (groups, range) = HAULER;
    groups.iter().position(|g| g * range * FINAL * speed / radius <= turns).unwrap_or(groups.len() - 1)
}

impl Plant {
    /// The machinery of a hauler numbered `id` whose `front` frame, `yoke` and `wheels` stand in `world`, its discs `warm`. `None` for a part
    /// refused.
    pub(super) fn new(
        world: &mut World,
        (id, [front, yoke]): (u32, [BodyId; 2]),
        (wheels, hoists): (&[Wheel], &[Act]),
        (tank, warm, speed): ((kn_storage::tank::TankSpec, f64), Kelvin, f64),
    ) -> Option<Self> {
        let hub = |k: usize| wheels.get(k).map(|w| w.hub);
        let hubs = [[hub(2)?, hub(4)?], [hub(0)?, hub(1)?], [hub(3)?, hub(5)?]];
        let r = wheels.first()?.radius;
        let gears = Gears {
            motor: Motor::Hauler,
            gear: (group(speed, r, TURNS[0]), 0),
            finals: [FINAL; 2],
            radii: [r; 2],
            locked: false,
        };
        let power = Powertrain::six(world, (front, id), hubs, (gears, SHARE), speed)?;
        let power = power.retarder(RETARDER.0, RETARDER.1).plumbed(tank.0, tank.1)?;
        let pose = world.pose(yoke)?;
        let (up, joint) = (pose.rotation * DVec3::Y, pose.position);
        let (mass, spin) = HELM;
        let seat = kn_physics::Pose::new(pose.transform_point(DVec3::new(1.6, 1.6, 0.0)), pose.rotation);
        let wheel = body(world, (mass, DVec3::new(0.4, 0.05, 0.4)), [0.6 * spin, spin, 0.6 * spin], seat, id)?;
        let mut rig = Rig::new(world, id);
        rig.going = pose.rotation * DVec3::X * speed;
        let shaft = rig.joint(JointKind::Hinge { limits: None }, front, wheel, seat.position, up)?;
        let mut rams = Vec::new();
        for side in [-1.0, 1.0] {
            let at = |[x, z]: [f64; 2]| joint + pose.rotation * DVec3::new(x, 0.0, side * z);
            let (p, q) = (at(PINS[0]), at(PINS[1]));
            pinned(&mut rig, &mut rams, (front, yoke), (p, q, up), RAMS, (q - p).length() - SHUT)?;
        }
        let mut oil = Coupled::new(Network::<f64>::new(Settings::default()));
        let tank = oil.net.add_store(0.12, 1.0);
        let spec = SteeringSpec::sized(UNIT.0, UNIT.1, UNIT.2);
        let [left, right] = *rams.first_chunk::<2>()?;
        let (bank, steering) = Bank::steered(&mut oil, power.shaft()?, tank, &PUMP, (spec, &[left, right]))?;
        oil.link(shaft, steering.unit);
        let second = bank.second(&mut oil, power.drives()?, &steering, SECOND);
        let tips = bank.section(&mut oil, &Work::Rams(hoists), TIPS)?;
        let brakes = Brakes::new(world, BRAKES, [power.shaft()?, power.drives()?])?;
        let turn = [RowSide::Joint { joint: shaft, j: DVec3::X }];
        let hand = ExternalKind::Bounded { cap: HAND.0, slope: 0.0, rate: 0.0 };
        let row = world.add_external_row(&turn, hand).ok()?;
        let hands = Hands { speed, retards: true, ..Hands::default() };
        let gear = (group(speed, r, TURNS[0]), 0.0);
        let kept = Kept { hands, discs: [OilDiscs::new(DISCS, warm); 3], built: 0.0, braked: 0.0, gear };
        Some(Self { power, oil, tips, pumps: (bank.pump, second), brakes, helm: (shaft, row), wheel, kept })
    }

    /// What its driver does from the next step on.
    pub(crate) const fn take(&mut self, hands: Hands) {
        self.kept.hands = hands;
    }

    /// What its driver does.
    pub(crate) const fn hands(&self) -> Hands {
        self.kept.hands
    }

    /// Shears the coupling of the pump on its crank, or mends it.
    pub(crate) fn shear(&mut self, sheared: bool) {
        if let Some(pump) = self.oil.net.get_mut(self.pumps.0) {
            pump.shear(sheared);
        }
    }

    /// Loses the second pump: its relief valve stuck open.
    #[cfg(test)]
    pub(super) fn lose_second(&mut self) {
        if let Some(v) = self.oil.net.get_mut(self.pumps.1) {
            v.hold(true);
        }
    }

    /// Whether that coupling has sheared.
    pub(crate) fn sheared(&self) -> bool {
        self.oil.net.get(self.pumps.0).is_some_and(SensingPump::sheared)
    }

    /// The bodies of the shafts that turn inside its front frame.
    pub(crate) fn shafts(&self, world: &World) -> Vec<BodyId> {
        self.power.shafts(world)
    }

    /// His hand on the wheel, turning it for the `fold` he wants with the truck folded by `now`, rad, left positive.
    fn steer(&self, world: &mut World, (fold, now): (f64, f64)) -> bool {
        let (cap, spin, eye) = HAND;
        let rate = (eye * (fold.clamp(-FOLD, FOLD) - now)).clamp(-spin, spin);
        let turn = [RowSide::Joint { joint: self.helm.0, j: DVec3::X }];
        world.set_external_row_sides(self.helm.1, &turn)
            && world.set_external_row(self.helm.1, ExternalKind::Bounded { cap, slope: 0.0, rate })
    }

    /// His feet and the retarder's lever, the truck going at `going`, m/s: what he brakes with, N·m at the wheels, once the retarder has what it
    /// can, and whether he slows it at all: with the engine off nothing fills it. He goes for the speed he holds by what it misses and by what has built up.
    fn brake(&mut self, going: f64, radius: f64, h: f64) -> (f64, bool) {
        let Hands { speed, retards, off, .. } = self.kept.hands;
        let (hard, builds) = FOOT;
        let over = going - speed;
        self.kept.built = (self.kept.built + builds * hard * over * h).clamp(0.0, 1.0);
        let foot = if speed > 0.0 { (self.kept.built + hard * over).clamp(0.0, 1.0) } else { 0.6 };
        let most = MASS * HARD * radius;
        let [begins, gone] = LETS_GO;
        let lets = if retards && !off { ((gone - self.water()) / (gone - begins)).clamp(0.0, 1.0) } else { 0.0 };
        let share = (foot * most / (RETARDER.0 * FINAL)).min(lets);
        self.power.retard(share);
        ((foot * most - share * RETARDER.0 * FINAL).max(0.0), foot > 0.0)
    }

    /// The box, which shifts itself by how fast the truck is `going`: up once the engine has turned its most, and down again only where it would turn a good
    /// deal less than that there.
    fn shift(&mut self, going: f64, radius: f64, h: f64) {
        let (now, since) = &mut self.kept.gear;
        *since += h;
        let (up, down) = (group(going, radius, TURNS[0]), group(going, radius, TURNS[1]));
        let next = if up > *now {
            *now + 1
        } else if down < *now {
            *now - 1
        } else {
            *now
        };
        if next != *now && *since > HOLDS {
            (*now, *since) = (next, 0.0);
            self.power.shift(next);
        }
    }

    /// The engine's water, K.
    fn water(&self) -> f64 {
        self.power.water().unwrap_or(293.15)
    }

    /// Before the world's step of `h`: the fold he wants and the fold it has, rad; the truck going at `going`; and its tyres' brakes: the front
    /// axle's, then the bogie's left ones and right ones.
    pub(super) fn before(
        &mut self,
        world: &mut World,
        (fold, now): (f64, f64),
        going: f64,
        (tyres, radius): (&mut [GroundTyre], f64),
        h: f64,
    ) -> bool {
        let steers = self.steer(world, (fold, now));
        let hands = self.kept.hands;
        self.tips.pull(&mut self.oil, hands.tips);
        // Stood to tip, he has the box in neutral and his foot on the engine for the pump: in gear it would push the truck on as the load goes.
        self.power.declutch(hands.speed <= 0.0 && hands.tips > 0.0);
        self.power.rev(if hands.tips > 0.0 { REVS } else { 0.0 });
        self.power.pumped(world, &mut [&mut self.oil, &mut self.brakes.coupled], h);
        self.power.key(!hands.off);
        self.shift(going, radius, h);
        let (asks, slows) = self.brake(going, radius, h);
        if let Some(output) = self.power.drives() {
            let [front, rear] = self.brakes.before(world, output, (asks, hands.parks), h);
            let [a, b, c] = self.kept.discs.map(|d| d.grip());
            let each = [front * a, front * a, 0.5 * rear * b, 0.5 * rear * c, 0.5 * rear * b, 0.5 * rear * c];
            for (t, torque) in tyres.iter_mut().zip(each) {
                t.tyre_mut().set_brake(NewtonMeters::new(0.5 * torque));
            }
        }
        // He has no foot on the engine while he slows the truck.
        self.power.before(world, (hands.speed > 0.0 && !slows).then_some(hands.speed), going, h);
        steers
    }

    /// After the world's step of `h`: its networks, its shafts, and its brakes' heat in the axles' oil.
    pub(super) fn after(&mut self, world: &World, tyres: &[GroundTyre], h: f64) {
        for c in [&mut self.oil, &mut self.brakes.coupled] {
            c.settle(world, h);
            c.commit();
        }
        self.power.after(world);
        let heat = |k: usize| tyres.get(k).map_or(0.0, |t| t.tyre().brake_heat().value());
        let axles = [heat(0) + heat(1), heat(2) + heat(4), heat(3) + heat(5)];
        self.kept.braked = axles.iter().sum();
        for (d, watts) in self.kept.discs.iter_mut().zip(axles) {
            d.step(Joules::new(watts * h), Kelvin::STANDARD_AMBIENT, Seconds::new(h));
        }
    }

    /// The tipping rams' pressures: their caps', then their rod ends'.
    pub(super) fn hoists(&self) -> [Pascals; 2] {
        self.tips.pressures(&self.oil)
    }

    /// What it shows.
    pub(super) fn read(&self, world: &World, bed: Option<&Bed>) -> Panel {
        let nets = [&self.oil, &self.brakes.coupled];
        Panel {
            rpm: self.power.read(world).engine * 30.0 / core::f64::consts::PI,
            water: self.water() - 273.15,
            brakes: self.brakes.read(),
            oil: self.kept.discs.map(|d| d.bath().to_celsius()),
            faces: self.kept.discs.map(|d| d.faces().to_celsius()),
            turns: self.power.turns(world),
            warns: self.kept.discs.iter().any(OilDiscs::warns),
            retarder: 1e-3 * self.power.retards().1,
            braked: 1e-3 * self.kept.braked,
            body: (
                bed.map_or(0.0, |bed| bed.up(world).0.to_degrees()),
                self.oil.net.potential(self.tips.ports[0]) / 1e5,
            ),
            weighed: bed.and_then(Bed::weighed).map(|kg| 1e-3 * kg),
            hand: world.external_row_force(self.helm.1).unwrap_or(0.0).abs(),
            second: self.oil.net.get(self.pumps.1).is_some_and(|v| !v.unloads()),
            unsolved: nets.iter().map(|c| c.failures + c.unconverged).sum(),
        }
    }

    /// Its save.
    pub(super) fn save(&self) -> Result<Vec<u8>, String> {
        let net = |c: &Coupled<f64>, what: &str| -> Result<[Vec<u8>; 2], String> {
            let net = c.net.save().map_err(|e| format!("saving a hauler's {what}: {e}"))?;
            Ok([net, c.save_groups().map_err(|e| format!("saving its ports: {e}"))?])
        };
        let brakes = (self.brakes.kept(), net(&self.brakes.coupled, "brakes")?);
        part::write(&(self.kept, net(&self.oil, "steering")?, brakes, self.power.save()?), "a hauler's machinery")
    }

    /// Reads [`Self::save`]'s bytes back into machinery built the same way.
    pub(super) fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (kept, oil, (feet, brakes), power): Saved = part::read(bytes, "a hauler's machinery")?;
        for (c, [net, groups]) in [(&mut self.oil, oil), (&mut self.brakes.coupled, brakes)] {
            c.net.load(&net).map_err(|e| format!("reading a hauler's oil: {e}"))?;
            c.load_groups(&groups).map_err(|e| format!("reading its ports: {e}"))?;
        }
        self.brakes.take_up(feet);
        self.power.load(&power)?;
        self.kept = kept;
        Ok(())
    }
}
