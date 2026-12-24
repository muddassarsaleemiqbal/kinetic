//! The loader as its driver has it: his feet on the throttle and the brake, one hand on the steering wheel and one on the arms' and the
//! bucket's levers. Nothing else moves it.

use kn_couple_machines::Weigher;
use kn_couple_terrain::{Bucket, Shoe};
use kn_couple_traction::{GroundTyre, Laid};
use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, Pose, RowSide, World};
use kn_terrain::Commit;
use kn_terrain_tool::heap_volume;
use kn_terrain_world::{GRAVITY, World as Ground};
use kn_units::{CubicMeters, Kilograms, Meters, NewtonMeters, Pascals, Radians, SquareMeters};

use super::build::{self, BUCKET, BUCKET_MASS, FOLD, Frame, PRESSURE};
use super::geometry::ARM_RANGE;
use super::oil::Oil;
use super::scale;
use crate::machines::hydrostat::turning;
use crate::machines::powertrain::{Gears, Motor, Powertrain};
use crate::machines::wet_brakes::{BrakeGauge, BrakeSpec, Brakes, BrakesKept};
use crate::save::part;
use crate::traction::crawler::near;

/// Its axles' and hubs' gears: 6 km/h in first at the engine's rated speed, 12 in its last group.
const FINAL: f64 = 12.6;
/// The bucket's edge's thickness, m, its face's rake, what it holds level with its sides, m³ (heaped at one in two over that, ISO 7546, 3.0),
/// and the steel its soil touches, m².
const THICK: Meters = Meters::new(0.03);
const RAKE: f64 = 0.96;
const STRUCK: f64 = 2.6;
const INSIDE: f64 = 1.15 * 2.7 + 0.95 * 2.7 + 2.0 * 1.15 * 0.95;
/// Its number in the terrain's commits, and its floor's.
const FLOOR_ID: u32 = 2_500_000;
/// What of the floor bears on the ground, m, and how level it must be to, as the cosine of its lean.
const BEARING: [f64; 2] = [0.8, 2.6];
const FLAT: f64 = 0.94;
/// The steps it is let down on its tyres over: 1 s.
const LOWER: u32 = 240;
/// How hard a hand turns the wheel, N·m, and how fast at most, rad/s: a turn and a half a second.
const HAND: f64 = 60.0;
const SPIN: f64 = 9.4;
/// How many turns of the wheel he gives for each radian that it is not yet folded as he wants, 1/s: he looks and corrects.
const EYE: f64 = 40.0;
/// How slow it goes before its driver changes direction, m/s.
const TURNS: f64 = 0.3;
/// The brakes: what they take of its speed over that asked, 1/s, past this much over, m/s, and the most, m/s².
const TAKE_UP: f64 = 3.0;
const OVER: f64 = 0.4;
const BRAKES: f64 = 4.0;

/// What its driver does.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hands {
    /// The speed his foot asks, m/s, back negative; none with his foot on the brake.
    pub speed: Option<f64>,
    /// How fast he has the engine run for its pump meanwhile, as a share of its rated speed. With his foot on the brake that also lets the box go into
    /// neutral, as a loader's left pedal does, or the engine would pull against the brakes.
    pub revs: f64,
    /// How far he wants it folded, rad, left positive.
    pub fold: f64,
    /// The arms' lever (up) and the bucket's (back), −1 to 1.
    pub levers: [f64; 2],
    /// The box's group, from 0, its lowest.
    pub group: usize,
    /// Whether the arms hang on ride control's gas, and whether the axles' differentials are locked.
    pub ride: bool,
    /// The locks.
    pub locked: bool,
    /// Whether the parking brake is on, and whether the engine's key is off.
    pub parks: bool,
    /// The key.
    pub off: bool,
}

/// What it is doing.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Reading {
    /// The engine's speed, rpm, and the speed ahead of its front frame, m/s.
    pub rpm: f64,
    /// That speed.
    pub speed: f64,
    /// How far it is folded, left positive, and how far the steering wheel has turned, rad.
    pub fold: f64,
    /// The wheel's turning.
    pub helm: f64,
    /// The arms' angle over the front frame's level, the bucket's floor's over the world's, rad, and its pin's height, m.
    pub arms: f64,
    /// The bucket's.
    pub tilt: f64,
    /// The pin's height.
    pub height: f64,
    /// The soil in the bucket, kg, and what its weigher made of it when the arms last came up, if they have.
    pub load: f64,
    /// The weigher's.
    pub weighed: Option<f64>,
    /// The tyres' loads, N: rear left, rear right, front left, front right.
    pub tyres: [f64; 4],
    /// The pump's pressure, bar, and flow, L/min, the steering unit's flow, L/min, and the lift rams' cap's pressure, bar.
    pub bar: f64,
    /// The pump's flow.
    pub flow: f64,
    /// The steering's.
    pub steers: f64,
    /// The lift's pressure.
    pub under: f64,
    /// The lift rams' force each and the tilt ram's, N.
    pub rams: [f64; 2],
    /// How far its crank and its shafts to the axles have turned, rad, and how fast, rad/s.
    pub turns: [(f64, f64); 2],
    /// Its brakes.
    pub brakes: BrakeGauge,
    /// Network steps that failed or did not converge.
    pub unsolved: u32,
}

/// The parts its save keeps besides its network's and its powertrain's.
#[derive(serde::Serialize, serde::Deserialize)]
struct Kept {
    tyres: Vec<GroundTyre>,
    bucket: Bucket,
    floor: Shoe,
    /// What holds its frames while it is let down.
    crane: [ExternalRowId; 2],
    lowered: u32,
    helm: ExternalRowId,
    hands: Hands,
    /// The speed asked of its engine now, m/s.
    asked: f64,
    weigher: Weigher,
}

/// A save's parts: its own, its oil's, its brakes' and its powertrain's.
type Saved = (Kept, (Vec<u8>, Vec<u8>, Vec<u8>), (BrakesKept, Vec<u8>, Vec<u8>), Vec<u8>);

/// A wheel loader.
pub struct Loader {
    /// Its bodies and joints.
    pub frame: Frame,
    oil: Oil,
    brakes: Brakes,
    power: Powertrain,
    kept: Kept,
    /// The paving under it for the coming step.
    laid: Laid,
}

impl Loader {
    /// A loader numbered `id` standing straight with the ground under its front axle at `place`, its arms `arm` over level. `None` for a part
    /// refused.
    #[must_use]
    pub fn new(world: &mut World, (id, place): (u32, Pose), arm: f64) -> Option<Self> {
        let frame = build::frame(world, (id, place), arm)?;
        let b = frame.bodies;
        let size = build::tyre()?;
        let r = size.free.value();
        let mut tyres = Vec::new();
        for (n, (wheel, hub)) in (1u32..).zip(b.wheels.into_iter().zip(frame.hubs)) {
            tyres
                .push(GroundTyre::new(world, (wheel, hub, id * 100 + n), DVec3::Z, size, Pascals::new(PRESSURE)).ok()?);
        }
        let gears = Gears { motor: Motor::Middle, gear: (0, 0), finals: [FINAL; 2], radii: [r; 2], locked: false };
        let power = Powertrain::new(world, (b.rear, id), frame.hubs, gears, 0.0)?;
        let oil = Oil::new(&frame, power.shaft()?)?;
        let brakes = Brakes::new(world, BrakeSpec::LOADER, [power.shaft()?, power.drives()?])?;
        let lip = DVec3::new(0.5 * BUCKET.x, -0.5 * BUCKET.y, 0.0);
        let ends = [lip - DVec3::Z * (0.5 * BUCKET.z), lip + DVec3::Z * (0.5 * BUCKET.z)];
        let floor = (DVec3::Y * (-0.5 * BUCKET.y), Meters::new(BUCKET.x), Meters::new(BUCKET.z));
        let bucket = Bucket::new(world, (b.bucket, id), ends, Radians::new(RAKE), floor).ok()?;
        let heap = 0.5 * heap_volume(Meters::new(BUCKET.z), Meters::new(BUCKET.x)).value();
        let mut bucket = bucket.holding(THICK, CubicMeters::new(STRUCK + heap));
        bucket.open(SquareMeters::new(INSIDE));
        let beneath = DVec3::new(-0.5 * (BUCKET.x - BEARING[0]), -0.5 * BUCKET.y, 0.0);
        let floor = Shoe::pan(world, (b.bucket, FLOOR_ID + id), beneath, BEARING.map(Meters::new)).ok()?;
        let mut held = |body, cap: f64| {
            let point = world.pose(body)?.position;
            let side = RowSide::Body { body, force: DVec3::Y, point, moment: DVec3::ZERO };
            world.add_external_row(&[side], ExternalKind::Bounded { cap, slope: 0.0, rate: 0.0 }).ok()
        };
        let crane = [held(b.rear, build::REAR.0 * GRAVITY)?, held(b.front, 5_000.0 * GRAVITY)?];
        let turn = [RowSide::Joint { joint: frame.helm, j: DVec3::X }];
        let helm = world.add_external_row(&turn, ExternalKind::Bounded { cap: HAND, slope: 0.0, rate: 0.0 }).ok()?;
        let kept = Kept {
            tyres,
            bucket,
            floor,
            crane,
            lowered: 0,
            helm,
            hands: Hands::default(),
            asked: 0.0,
            weigher: scale::weigher()?,
        };
        Some(Self { frame, oil, brakes, power, kept, laid: Laid::default() })
    }

    /// Its bucket.
    pub const fn bucket(&mut self) -> &mut Bucket {
        &mut self.kept.bucket
    }

    /// Its bucket, to read.
    #[must_use]
    pub const fn dug(&self) -> &Bucket {
        &self.kept.bucket
    }

    /// The bodies of the shafts that turn inside its frames.
    #[must_use]
    pub fn shafts(&self, world: &World) -> Vec<BodyId> {
        self.power.shafts(world)
    }

    /// Its oil, to read.
    #[must_use]
    pub const fn oil(&self) -> &Oil {
        &self.oil
    }

    /// Whether it stands on its tyres alone.
    #[must_use]
    pub const fn down(&self) -> bool {
        self.kept.lowered >= LOWER
    }

    /// What its driver does from the next step on.
    pub const fn take(&mut self, hands: Hands) {
        self.kept.hands = hands;
    }

    /// What it is doing.
    #[must_use]
    pub fn read(&self, world: &World) -> Reading {
        let b = self.frame.bodies;
        let (front, bucket) = (world.pose(b.front).unwrap_or_default(), world.pose(b.bucket).unwrap_or_default());
        let (v, _) = world.velocity(b.front).unwrap_or_default();
        let floor = bucket.rotation * DVec3::X;
        let pump = self.oil.pump();
        let mut tyres = [0.0; 4];
        for (load, t) in tyres.iter_mut().zip(&self.kept.tyres) {
            *load = t.tyre().load().value();
        }
        let (c, b) = (&self.oil.coupled, &self.brakes.coupled);
        Reading {
            rpm: self.power.read(world).engine * 30.0 / core::f64::consts::PI,
            speed: v.dot(front.rotation * DVec3::X),
            fold: turning(world, self.frame.fold).0,
            helm: turning(world, self.frame.helm).0,
            arms: self.frame.built + turning(world, self.frame.lift).0,
            tilt: libm::atan2(floor.y, libm::hypot(floor.x, floor.z)),
            height: bucket.transform_point(build::BUCKET_PIN).y,
            load: self.kept.bucket.load().soil().mass().value(),
            weighed: self.kept.weigher.raised().map(Kilograms::value),
            tyres,
            bar: pump.map_or(0.0, |p| p.rise().value() / 1e5),
            flow: pump.map_or(0.0, |p| p.flow().value() * 6e4),
            steers: self.oil.steering().map_or(0.0, |(s, _)| s.flow().value() * 6e4),
            under: self.oil.hung().0 / 1e5,
            rams: self.oil.forces(),
            turns: self.power.turns(world),
            brakes: self.brakes.read(),
            unsolved: c.failures + c.unconverged + b.failures + b.unconverged,
        }
    }

    /// The crane lets it down over a second by a half cosine.
    fn lower(&mut self, world: &mut World) {
        if self.down() {
            return;
        }
        self.kept.lowered += 1;
        let part = f64::from(self.kept.lowered) / f64::from(LOWER);
        let ease = 0.5 + 0.5 * libm::cos(core::f64::consts::PI * part);
        let b = self.frame.bodies;
        for (row, (body, mass)) in self.kept.crane.into_iter().zip([(b.rear, build::REAR.0), (b.front, 5_000.0)]) {
            let Some(pose) = world.pose(body) else { continue };
            let side = [RowSide::Body { body, force: DVec3::Y, point: pose.position, moment: DVec3::ZERO }];
            let kind = ExternalKind::Bounded { cap: mass * GRAVITY * ease, slope: 0.0, rate: 0.0 };
            let _ = world.set_external_row_sides(row, &side) && world.set_external_row(row, kind);
        }
    }

    /// His hand on the steering wheel, and his feet: the way the box is set, the brakes, and the speed that he asks of the engine.
    fn drives(&mut self, world: &mut World, h: f64) {
        let hands = self.kept.hands;
        let fold = turning(world, self.frame.fold).0;
        let rate = (EYE * (hands.fold.clamp(-FOLD, FOLD) - fold)).clamp(-SPIN, SPIN);
        let turn = [RowSide::Joint { joint: self.frame.helm, j: DVec3::X }];
        let _ = world.set_external_row_sides(self.kept.helm, &turn)
            && world.set_external_row(self.kept.helm, ExternalKind::Bounded { cap: HAND, slope: 0.0, rate });
        let b = self.frame.bodies;
        let going =
            world.velocity(b.front).zip(world.pose(b.front)).map_or(0.0, |((v, _), p)| v.dot(p.rotation * DVec3::X));
        let want = if self.down() { hands.speed } else { None };
        let back = want.map_or(self.power.reversing(), |v| v < 0.0);
        let changing = back != self.power.reversing();
        if changing && going.abs() < TURNS {
            self.power.reverse(back);
        }
        self.power.shift(hands.group);
        self.power.lock(hands.locked);
        let along = if self.power.reversing() { -going } else { going };
        let speed = want.map_or(0.0, f64::abs);
        self.kept.asked = speed;
        self.power.declutch(want.is_none() && hands.revs > 0.0);
        self.power.rev(hands.revs);
        let brakes = match want {
            None => BRAKES,
            Some(_) if changing => BRAKES,
            Some(_) => ((along - speed - OVER) * TAKE_UP).clamp(0.0, BRAKES),
        };
        let load = self.kept.bucket.load().soil().mass().value();
        let mass = MASS + load;
        self.power.key(!hands.off);
        if let Some(output) = self.power.drives() {
            let [front, rear] = self.brakes.before(world, output, (mass * brakes * 0.8, hands.parks), h);
            for (t, torque) in self.kept.tyres.iter_mut().zip([rear, rear, front, front]) {
                t.tyre_mut().set_brake(NewtonMeters::new(0.5 * torque));
            }
        }
        self.power.before(world, want.filter(|_| !changing).map(f64::abs), along, h);
    }

    /// The oil's solve and every drive on its joint; what the pump takes goes to the powertrain's crank.
    fn oils(&mut self, world: &mut World, h: f64) {
        let hands = self.kept.hands;
        // The arms' lever is let go at either end of their way.
        let arms = self.frame.built + turning(world, self.frame.lift).0;
        let [mut lift, tilt] = hands.levers;
        if (lift > 0.0 && arms > ARM_RANGE[1] - 0.02) || (lift < 0.0 && arms < ARM_RANGE[0] + 0.005) {
            lift = 0.0;
        }
        self.oil.levers([lift, tilt], hands.ride);
        self.power.pumped(world, &mut [&mut self.oil.coupled, &mut self.brakes.coupled], h);
    }

    /// The paving that lies on the ground for the coming step.
    pub fn paved(&mut self, world: &mut World, laid: &Laid) {
        self.frame.bodies.wheels.iter().for_each(|w| laid.clear(world, *w));
        self.laid.clone_from(laid);
    }

    /// Phase 1: its driver's hands and feet, its oil, its engine, and its tyres' and its bucket's rows from the ground.
    pub fn prepare(&mut self, world: &mut World, ground: &Ground) {
        let h = world.settings().step.value();
        self.lower(world);
        self.oils(world, h);
        self.drives(world, h);
        for t in &mut self.kept.tyres {
            let _ = t.prepare_over(world, ground, &self.laid);
        }
        let _ = self.kept.bucket.prepare(world, ground);
        if let Some(pose) = world.pose(self.frame.bodies.bucket) {
            let floor = &mut self.kept.floor;
            let flat = (pose.rotation * DVec3::Y).y > FLAT && near(ground, pose, floor);
            let _ = if flat { floor.prepare(world, ground) } else { floor.lift(world) };
        }
    }

    /// Phase 3: its ruts, its cuts and what runs out of its bucket.
    pub fn commits(&mut self, world: &mut World, ground: &Ground, out: &mut Vec<Commit>) {
        let h = world.settings().step.value();
        for c in [&mut self.oil.coupled, &mut self.brakes.coupled] {
            c.settle(world, h);
            c.commit();
        }
        self.oil.heat(h);
        let (turned, rate) = turning(world, self.frame.lift);
        scale::watch(&mut self.kept.weigher, self.oil.lifts(), (self.frame.built + turned, rate), h);
        self.power.after(world);
        for t in &mut self.kept.tyres {
            t.finish(world);
            out.extend(t.commits(world, ground));
        }
        out.extend(self.kept.bucket.commits(world, ground));
        out.extend(self.kept.floor.commits(world, ground));
        out.extend(self.kept.bucket.discharge(world));
    }

    /// Its save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let c = &self.oil.coupled;
        let net = c.net.save().map_err(|e| format!("saving a loader's network: {e}"))?;
        let groups = c.save_groups().map_err(|e| format!("saving a loader's port groups: {e}"))?;
        let oil = self.oil.warm.oil.save().map_err(|e| format!("saving a loader's oil: {e}"))?;
        let b = &self.brakes.coupled;
        let pressed = b.net.save().map_err(|e| format!("saving a loader's brakes: {e}"))?;
        let on = b.save_groups().map_err(|e| format!("saving their port groups: {e}"))?;
        part::write(
            &(&self.kept, (net, groups, oil), (self.brakes.kept(), pressed, on), self.power.save()?),
            "a loader",
        )
    }

    /// Reads [`Self::save`]'s bytes back into a loader built the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (kept, (net, groups, oil), (feet, pressed, on), power): Saved = part::read(bytes, "a loader")?;
        let b = &mut self.brakes.coupled;
        b.net.load(&pressed).map_err(|e| format!("reading a loader's brakes: {e}"))?;
        b.load_groups(&on).map_err(|e| format!("reading their port groups: {e}"))?;
        self.brakes.take_up(feet);
        self.power.load(&power)?;
        let c = &mut self.oil.coupled;
        c.net.load(&net).map_err(|e| format!("reading a loader's network: {e}"))?;
        c.load_groups(&groups).map_err(|e| format!("reading a loader's port groups: {e}"))?;
        self.oil.warm.oil.load(&oil).map_err(|e| format!("reading a loader's oil: {e}"))?;
        self.kept = kept;
        Ok(())
    }
}

/// What it weighs without its rams, kg.
pub const MASS: f64 = build::REAR.0
    + build::FRONT.0
    + build::AXLE.0
    + 4.0 * build::WHEEL
    + build::ARMS.0
    + build::BELL.0
    + build::ROD.0
    + BUCKET_MASS;
