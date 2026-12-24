//! A crawler dozer's hydrostatic drive (plan 1.19): its engine turns, on one shaft, a variable pump over centre for each
//! track and a small charge pump; each pump drives its track's motor round a closed loop, so the oil holds the track
//! back downhill as well as driving it, and the machine steers by the two pumps' strokes. What leaks away the charge
//! pump puts back through a check into whichever side is low, and a relief across the loop each way caps the pull.
//!
//! The control is the makers' "automotive" one: each stroke follows the speed asked of its track at the engine's speed of
//! the moment, and both give way together as the load pulls the engine down, so it lugs and never stalls.
//!
//! The figures are estimates of a 40 t hydrostatic crawler from makers' data sheets: 250 kW, a drawbar pull near its
//! own weight, 420 bar.

use kn_couple::{Line, apply};
use kn_engine::engine::{Engine, Inputs};
use kn_engine::governor::Governor;
use kn_math::DVec3;
use kn_net::fluid::{Check, Fluid, HYDRAULIC_OIL, HydraulicMotor, Leak, Pump, Relief, SensingPump, Tank, Volume};
use kn_net::{Domain, Handle, Network, Node, Settings};
use kn_physics::{BodyId, JointDesc, JointId, JointKind, JointMotion, Pose, World};
use kn_units::{CubicMeters, CubicMetersPerRadian, CubicMetersPerSecond, Pascals, SquareMeters};

use super::bank::{Bank, Section, Size, Work};
use super::plumbed::Plumbed;
use super::specs::ten_four;
use crate::Coupled;
use crate::save::part;
use crate::scenes::machine::Act;
use crate::traction::crawler::body_moving;

/// The engine's rated speed, rad/s (1,900 rpm), and how far the load may pull it down before the strokes are at nought,
/// as shares of it: they start to give way at the first.
pub const RATED: f64 = 1900.0 * core::f64::consts::PI / 30.0;
const LUGS: [f64; 2] = [0.92, 0.7];
/// Each track's pump, cm³/rev, and its motor through its gears, m³/rad at the sprocket: 175 kN of pull a track on a
/// sprocket of 0.4 m at the relief.
const PUMP: f64 = 330.0;
const MOTOR: f64 = 0.5 * 350e3 * 0.4 / (HIGHEST * 1e5 * 0.9);
/// The loops' reliefs and the charge line's, bar; the charge pump, cm³/rev.
const HIGHEST: f64 = 420.0;
const CHARGE: f64 = 25.0;
const CHARGER: f64 = 80.0;
/// The implement pump, a load-sensing one, 230 L/min at the rated speed and 240 bar, and its blade section's flow at full
/// lever, L/min.
const IMPLEMENT: Size = Size { pump: 121.0, rated: RATED, torque: 450.0, margin: 25.0, highest: 240.0, relief: 230.0 };
const LIFTS: f64 = 230.0;
/// How long a swash plate takes to follow its command, s.
const SWASH: f64 = 0.1;
/// The crank's inertia with its flywheel and pumps, kg m², and their mass, kg.
const CRANK: f64 = 6.0;
const CRANK_MASS: f64 = 250.0;

/// What a drive is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Hydro {
    /// The engine's speed, rad/s, and its torque over the last tenth of a second, N m.
    pub engine: (f64, f64),
    /// Each track's motor, left then right: its pump's stroke, the pressure across it, bar, and its torque on the
    /// sprocket, N m, both positive driving ahead.
    pub stroke: [f64; 2],
    /// The pressures.
    pub bar: [f64; 2],
    /// The torques.
    pub torque: [f64; 2],
    /// The torque its pumps take from the engine together, N m.
    pub taken: f64,
    /// The blade's rams' force together, N, out positive (pushing the blade down).
    pub lift: f64,
    /// Network steps that failed or did not converge.
    pub unsolved: u32,
}

/// The state its save keeps besides its network's.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct Kept {
    engine: Engine,
    strokes: [f64; 2],
    torque: f64,
}

/// A dozer's engine, pumps and motors.
pub struct Hydrostat {
    coupled: Coupled<f64>,
    crank: JointId,
    pumps: Vec<Handle<Pump>>,
    charger: Handle<Pump>,
    motors: Vec<Handle<HydraulicMotor>>,
    /// The implement pump and the blade's section.
    lift: Option<(Handle<SensingPump>, Section)>,
    kept: Kept,
}

impl Hydrostat {
    /// The drive in `hull`, its crank in collision group `group`, turning the `sprockets` (their hinges under the hull
    /// about its `z`, left then right; a track rolling ahead turns its own backward), and a pump and a section of its
    /// own for the blade's `rams`, where it has any. `None` for a part refused.
    #[must_use]
    pub(crate) fn new(
        world: &mut World,
        (hull, group): (BodyId, u32),
        sprockets: &[JointId],
        rams: &[Act],
    ) -> Option<Self> {
        let crank = crank(world, (hull, group))?;
        let mut c = Coupled::new(Network::<f64>::new(Settings::default()));
        let oil = HYDRAULIC_OIL;
        let tank = c.net.add_store(0.3, 1.0);
        let sump = c.net.node(Domain::Hydraulic);
        let port = Tank::port(sump, tank, &c.net, SquareMeters::new(0.5), CubicMeters::new(0.4), oil);
        c.net.add(port);
        let bar = Pascals::from_bar;
        let charge = c.net.node(Domain::Hydraulic);
        let d = CubicMetersPerRadian::from_cc_per_rev(CHARGER);
        let charger = c.net.add(Pump::new(sump, charge, d, 0.88, 0.05, bar(CHARGE), RATED));
        c.link(crank, charger);
        c.net.add(Relief::new(charge, sump, bar(CHARGE), flow(CHARGER)));
        c.net.add(Volume::new(charge, CubicMeters::new(1e-3), oil));
        let (mut pumps, mut motors) = (Vec::new(), Vec::new());
        for &sprocket in sprockets {
            let (pump, motor) = loop_for(&mut c, (sump, charge), oil);
            c.link(crank, pump);
            c.link(sprocket, motor);
            pumps.push(pump);
            motors.push(motor);
        }
        let lift = if rams.is_empty() {
            None
        } else {
            let bank = Bank::new(&mut c, crank, tank, &IMPLEMENT);
            Some((bank.pump, bank.section(&mut c, &Work::Rams(rams), LIFTS)?))
        };
        // Rated power at its rated speed, 7 % over it with no load.
        let governor = Governor::placed(1.07 * RATED, 0.07, CRANK, 1400.0, 6.0);
        let engine = Engine::new(ten_four(Some(governor))?, 0.0, 101_325.0, 293.15, 363.15).ok()?;
        let kept = Kept { engine, strokes: [0.0; 2], torque: 0.0 };
        Some(Self { coupled: c, crank, pumps, charger, motors, lift, kept })
    }

    /// Before the world's step of `h`: the pumps' strokes toward the sprockets' `rates` asked, rad/s, left then right,
    /// the blade's section opened for the flow `lift`, m³/s, its rams out positive, the engine's step, the oil's solve
    /// and every drive on its joint.
    pub fn before(&mut self, world: &mut World, (rates, lift): ([f64; 2], f64), h: f64) {
        if let Some((_, section)) = &self.lift {
            section.ask(&mut self.coupled, lift);
        }
        let (_, omega) = turning(world, self.crank);
        let [gives, gone] = LUGS;
        let share = ((omega / RATED - gone) / (gives - gone)).clamp(0.0, 1.0);
        let most = CubicMetersPerRadian::from_cc_per_rev(PUMP).value() * omega.max(0.1 * RATED);
        for ((stroke, rate), &pump) in self.kept.strokes.iter_mut().zip(rates).zip(&self.pumps) {
            let want = (MOTOR * rate / most).clamp(-1.0, 1.0) * share;
            *stroke += (want - *stroke) * h / (SWASH + h);
            if let Some(p) = self.coupled.net.get_mut(pump) {
                p.set_stroke(*stroke);
            }
        }
        let brake = work(world, (&mut self.coupled, &mut self.kept.engine, None), self.crank, h);
        self.kept.torque += (brake - self.kept.torque) * h / (0.1 + h);
    }

    /// After the world's step of `h`: the oil's state moved on with the joints as they turned.
    pub fn after(&mut self, world: &World, h: f64) {
        self.coupled.settle(world, h);
        self.coupled.commit();
    }

    /// Its engine's crank, a body inside the hull: no drawing shows it.
    #[must_use]
    pub fn hidden(&self, world: &World) -> Option<BodyId> {
        world.joint_bodies(self.crank).map(|(_, crank)| crank)
    }

    /// What it is doing.
    #[must_use]
    pub fn read(&self, world: &World) -> Hydro {
        let motor = |k: usize| self.motors.get(k).and_then(|&m| self.coupled.net.get(m));
        // The sprockets turn backward as the machine goes ahead.
        let bar = [0, 1].map(|k| motor(k).map_or(0.0, |m| -m.drop().value() / 1e5));
        let torque = [0, 1].map(|k| motor(k).map_or(0.0, |m| -m.torque().value()));
        let pumps = self.pumps.iter().chain([&self.charger]).filter_map(|&p| self.coupled.net.get(p));
        let lift = self.lift.as_ref().and_then(|(p, _)| self.coupled.net.get(*p)).map_or(0.0, |p| p.torque().value());
        let rams = self.lift.iter().flat_map(|(_, s)| &s.rams).filter_map(|&r| self.coupled.net.get(r));
        Hydro {
            taken: pumps.map(|p| p.torque().value()).sum::<f64>() + lift,
            lift: rams.map(|r| r.force().value()).sum(),
            engine: (turning(world, self.crank).1, self.kept.torque),
            stroke: self.kept.strokes.map(|s| -s),
            bar,
            torque,
            unsolved: self.coupled.failures + self.coupled.unconverged,
        }
    }

    /// Its save: its own state, its network's and its port groups'.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let net = self.coupled.net.save().map_err(|e| format!("saving a hydrostatic drive's network: {e}"))?;
        let groups = self.coupled.save_groups().map_err(|e| format!("saving its port groups: {e}"))?;
        part::write(&(&self.kept, net, groups), "a hydrostatic drive")
    }

    /// Reads [`Self::save`]'s bytes back into a drive built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (kept, net, groups): (Kept, Vec<u8>, Vec<u8>) = part::read(bytes, "a hydrostatic drive")?;
        self.coupled.net.load(&net).map_err(|e| format!("reading a hydrostatic drive's network: {e}"))?;
        self.coupled.load_groups(&groups).map_err(|e| format!("reading its port groups: {e}"))?;
        self.kept = kept;
        Ok(())
    }
}

/// The step of a machine whose engine turns its pumps on one `crank`: the engine's, its oil's solve over `h` and every
/// drive on its joint; the engine's brake torque, N m. The engine lives on the circuits of `room`, if it carries them.
pub(super) fn work(
    world: &mut World,
    (oil, engine, room): (&mut Coupled<f64>, &mut Engine, Option<&mut Plumbed>),
    crank: JointId,
    h: f64,
) -> f64 {
    let (theta, omega) = turning(world, crank);
    let out = match room {
        Some(room) => room.step(world, engine, ((theta, omega), 0.0), (false, h)),
        None => engine.step(&Inputs::warm(theta, omega, h, 1.0)),
    };
    oil.prepare(world);
    oil.sense(world);
    let mut lines = Vec::new();
    if oil.solve(h) {
        oil.drive(&mut lines);
        oil.couple(world, &mut lines);
    }
    match lines.iter_mut().find(|l| l.joint == crank) {
        Some(l) => {
            l.effort += out.torque;
            l.damping += out.damping;
        }
        None => lines.push(Line { joint: crank, rotary: true, effort: out.torque, damping: out.damping }),
    }
    apply(world, &lines);
    out.torque - out.damping * omega
}

/// One track's closed loop between its pump and its motor, on the `sump` and the `charge` line.
fn loop_for(c: &mut Coupled<f64>, (sump, charge): (Node, Node), oil: Fluid) -> (Handle<Pump>, Handle<HydraulicMotor>) {
    let bar = Pascals::from_bar;
    let (a, b) = (c.net.node(Domain::Hydraulic), c.net.node(Domain::Hydraulic));
    let d = CubicMetersPerRadian::from_cc_per_rev(PUMP);
    let pump = c.net.add(Pump::new(b, a, d, 0.92, 0.04, bar(HIGHEST), RATED));
    let speed = d.value() * RATED / MOTOR;
    let motor = c.net.add(HydraulicMotor::new(a, b, CubicMetersPerRadian::new(MOTOR), 0.9, 0.04, bar(HIGHEST), speed));
    for (side, other) in [(a, b), (b, a)] {
        // The pump's and the motor's galleries and 3 m of 32 mm line.
        c.net.add(Volume::new(side, CubicMeters::new(3.5e-3), oil));
        c.net.add(Relief::new(side, other, bar(HIGHEST), flow(PUMP)));
        c.net.add(Check::new(charge, side, bar(0.3), flow(CHARGER)));
        // The cases' drains: a tenth of the charge flow at the highest pressure.
        c.net.add(Leak::new(side, sump, flow(0.1 * CHARGER), bar(HIGHEST)));
    }
    (pump, motor)
}

/// A pump of `cc` cm³/rev's flow at the rated speed.
fn flow(cc: f64) -> CubicMetersPerSecond {
    CubicMetersPerSecond::new(CubicMetersPerRadian::from_cc_per_rev(cc).value() * RATED)
}

/// A joint's angle and rate.
pub(crate) fn turning(world: &World, joint: JointId) -> (f64, f64) {
    match world.joint_motion(joint) {
        Some(JointMotion::Turning { angle, rate }) => (angle.value(), rate.value()),
        _ => (0.0, 0.0),
    }
}

/// The crank with its flywheel and pumps in `hull`, its shaft along the hull, turning at the rated speed.
fn crank(world: &mut World, (hull, group): (BodyId, u32)) -> Option<JointId> {
    let pose = world.pose(hull)?;
    let local = DVec3::new(1.0, 0.0, 0.0);
    let at = Pose::new(pose.transform_point(local), pose.rotation);
    let inertia = [CRANK, 0.6 * CRANK, 0.6 * CRANK];
    let spin = pose.rotation * DVec3::X * RATED;
    let crank = body_moving(world, (CRANK_MASS, DVec3::splat(0.3)), inertia, at, group, (DVec3::ZERO, spin))?;
    let hinge = JointDesc::new(JointKind::Hinge { limits: None }, local, DVec3::ZERO, DVec3::X);
    world.add_joint(hull, crank, &hinge).ok()
}

#[cfg(test)]
mod tests;
