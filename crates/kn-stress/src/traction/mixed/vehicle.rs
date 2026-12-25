//! One pickup: its running gear (`crate::traction::rolling`), the crane that lets it down, and its work as a machine on
//! the terrain's site.

use std::sync::Arc;

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, Notes, Pose, RowSide, World};
use kn_terrain::Commit;
use kn_terrain_soil::Ledger;
use kn_terrain_world::World as Ground;
use kn_units::{Coulombs, Meters};

use super::drive::Phase;
use super::scene::{Gauge, Reading};
use crate::Hasher;
use crate::machines::powertrain::{Gears, Motor, Powertrain, loaded, saved};
use crate::save::part;
use crate::terrain::mud::{Lane, SPEED};
use crate::terrain::{Halved, Machine, drawn, halved};
use crate::traction::rolling::{Make, Rolling, standing};

/// The whole pickup's mass, kg: a full-size 4×4 pickup's kerb weight with its driver.
pub(super) const MASS: f64 = 2_200.0;
/// Where the axles stand along the body, m (a 3.1 m wheelbase), and how far either side of its middle the wheels
/// stand (a 1.6 m track).
pub(super) const AXLES: [f64; 2] = [-1.55, 1.55];
pub(super) const TRACK: f64 = 0.8;
/// The body: its size, m (a pickup's, less its wheels), and how far below its centre the arms' pivots stand, m.
pub(crate) const BODY: DVec3 = DVec3::new(4.6, 0.9, 1.8);
const PIVOT: f64 = -0.3;
/// The tyre, a light truck's on a full-size pickup.
const SIZE: &str = "LT265/75R16 123S";
/// The suspension's ride frequency, Hz, and its damping ratio: within the 1–1.5 Hz and 0.2–0.4 that Gillespie gives for
/// road vehicles' ride ("Fundamentals of Vehicle Dynamics", SAE, 1992, ch. 5).
const RIDE: f64 = 1.3;
const DAMPING: f64 = 0.3;
/// Its running gear: wheels of 45 kg on arms of 15 kg and 0.5 m, its front hubs, knuckles and brakes 20 kg, its springs
/// chosen for its own weight, 2,200 kg less those.
pub(crate) const MAKE: Make = Make {
    mass: MASS,
    axles: AXLES,
    track: TRACK,
    body: BODY,
    pivot: PIVOT,
    size: SIZE,
    pressure: None,
    wheel: 45.0,
    arm: 15.0,
    knuckle: 20.0,
    length: 0.5,
    ride: RIDE,
    damping: DAMPING,
    sprung: MASS - 4.0 * (45.0 + 15.0) - 2.0 * 20.0,
    steer: 5.0e3,
};

/// A pickup.
#[derive(serde::Serialize, serde::Deserialize)]
pub struct Pickup {
    pub(super) lane: Lane,
    /// Its running gear.
    pub(super) rig: Rolling,
    /// The crane that holds it by its mass centre while it is let down.
    pub(super) crane: ExternalRowId,
    /// How far round its lane it should be, m, the time since it set off, s, and what its driver is doing.
    pub(super) s: f64,
    pub(super) time: f64,
    pub(super) phase: Phase,
    /// Whether it stops once a lap.
    pub(super) stops: bool,
    /// Its engine and driveline, saved on their own; where it has none, a stiff motor in each hub drives it.
    #[serde(skip)]
    pub(super) power: Option<Powertrain>,
    #[serde(skip)]
    pub(super) gauge: Arc<Gauge>,
}

impl Pickup {
    /// The pickup numbered `id` `s` metres round `lane`, rolling at its speed on its tyres' free radius, unloaded, over
    /// level ground at height zero, its readings on `gauge`.
    pub(crate) fn new(world: &mut World, id: u32, (lane, s): (Lane, f64), gauge: Arc<Gauge>) -> Option<Self> {
        let (x, z, heading, _) = lane.at(s);
        let pose = standing((x, z), MAKE.height()?, heading);
        let rig = Rolling::new(world, id, &MAKE, (pose, SPEED))?;
        let lift = [RowSide::Body { body: rig.body, force: DVec3::Y, point: pose.position, moment: DVec3::ZERO }];
        let crane = world.add_external_row(&lift, ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 }).ok()?;
        Some(Self { lane, rig, crane, s, time: 0.0, phase: Phase::default(), stops: true, power: None, gauge })
    }

    /// The same pickup driven round without stopping, where there is no firm ground to pull away from.
    pub(crate) fn unstopping(self) -> Self {
        Self { stops: false, ..self }
    }

    /// The same pickup driven by its own engine through a converter, a box and a part-time 4×4's transfer case, its
    /// axles 4.1 to 1, geared to turn the engine at about 1,800 rpm at its speed: a pickup in the mud in its low gears.
    pub(crate) fn powered(self, world: &mut World, group: u32) -> Option<Self> {
        let r = self.rig.wheels.first()?.radius;
        let gears = Gears { motor: Motor::Four, gear: (2, 1), finals: [4.1; 2], radii: [r; 2], locked: false };
        let power = Powertrain::new(world, (self.rig.body, group), self.rig.hubs()?, gears, SPEED)?;
        Some(Self { power: Some(power), ..self })
    }

    /// Its body.
    pub(crate) const fn chassis(&self) -> BodyId {
        self.rig.body
    }

    /// What it shows after a step.
    fn reading(&self, world: &World) -> Reading {
        let pose = world.pose(self.rig.body).unwrap_or(Pose::IDENTITY);
        let ahead = pose.rotation * DVec3::X;
        let (v, _) = world.velocity(self.rig.body).unwrap_or((DVec3::ZERO, DVec3::ZERO));
        let mut r = Reading {
            at: pose.position,
            speed: v.dot(ahead),
            phase: self.phase,
            s: self.s,
            arms: self.rig.arm_angles(world),
            power: self.power.as_ref().map(|p| p.read(world)),
            ..Reading::default()
        };
        for (tyre, wheel) in self.rig.tyres.iter().zip(&self.rig.wheels) {
            let t = tyre.tyre();
            r.thrust.push(t.force()[0].value());
            r.loads.push(t.load().value());
            r.resist.push(tyre.compaction(world).map_or(0.0, |c| c.value()));
            r.sinkage.push(tyre.sinkage().value());
            r.slip.push(wheel.slip(world).unwrap_or(0.0));
            r.soft.push(tyre.found().is_some_and(|f| f.bedrock_clearance.value() > 0.0));
        }
        r
    }
}

impl Halved for Pickup {
    fn begin(&mut self, world: &mut World) {
        let _ = self.drive(world);
    }

    fn look(&mut self, world: &World, ground: &Ground) -> Notes {
        self.rig.foresee(world, ground)
    }

    fn set(&mut self, world: &mut World, ground: &Ground) {
        self.rig.set(world, ground);
    }

    fn tell(&mut self, world: &World, ground: &Ground) -> Vec<Commit> {
        if let Some(p) = &mut self.power {
            p.after(world);
        }
        let mut out = Vec::new();
        self.rig.commits(world, ground, &mut out);
        let reading = self.reading(world);
        self.gauge.set(reading);
        out
    }
}

impl Machine for Pickup {
    fn halved(&mut self) -> Option<&mut dyn Halved> {
        Some(self)
    }

    fn prepare(&mut self, world: &mut World, ground: &Ground) {
        halved::prepare(self, world, ground);
    }

    fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        halved::commits(self, world, ground, out);
    }

    fn fill(&mut self, _world: &mut World, _id: u32, _soil: &mut Ledger) -> bool {
        false
    }

    fn carried(&self) -> Ledger {
        Ledger::default()
    }

    fn show(&self, world: &World, out: &mut crate::seen::Moving) {
        let Some(body) = world.pose(self.rig.body) else { return };
        // Its body as high over its axles as the shape it is given has them.
        let hub = self.rig.wheels.first().map_or(0.0, |w| w.place.y);
        drawn::pickup(&body.compose(&Pose::at(DVec3::Y * (hub + drawn::SILL))), out);
        out.clad.push(self.rig.body);
    }

    fn describe(&self) -> String {
        format!("{:?} at {:.1} m", self.phase, self.s)
    }

    fn save_state(&self) -> Result<Vec<u8>, String> {
        part::write(&(self, saved(self.power.as_ref())?), "a pickup")
    }

    fn load_state(&mut self, bytes: &[u8]) -> Result<(), String> {
        let gauge = Arc::clone(&self.gauge);
        let (kept, power): (Self, Option<Vec<u8>>) = part::read(bytes, "a pickup")?;
        *self = Self { gauge, power: loaded(self.power.take(), power)?, ..kept };
        Ok(())
    }

    fn hash(&self, h: &mut Hasher) {
        h.f64(self.s);
        h.f64(self.time);
        h.u64(self.phase.code());
    }

    fn struck(&mut self, _charge: Coulombs, pick: u64) -> bool {
        self.rig.holed(&MAKE, pick)
    }

    fn place(&self, world: &World) -> Option<(Meters, Meters)> {
        world.pose(self.rig.body).map(|p| (Meters::new(p.position.x), Meters::new(p.position.z)))
    }
}
