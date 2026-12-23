//! What a vehicle tows: a single-axle trailer on its own tyres and springs, its coupling head on the tow ball, its brakes worked by its
//! own push ([`kn_couple_rigging::Overrun`]).
//!
//! The trailer is the one M. Zanchetta and others weighed and measured (*Trailer control through vehicle yaw moment control:
//! theoretical analysis and experimental assessment*, *Mechatronics*, 2019, table 1, their trailer A): 1,400 kg, its centre 2.666 m
//! and its axle 2.800 m behind the ball, 778 kg·m² about its centre. The caravan weighs as much, but along 4.9 m of body on a
//! longer drawbar (estimates of the class), and the third is that caravan loaded behind its axle. The last two are the trailer again with electric brakes
//! ([`Electric`]), as they should be and on too thin a wire.

mod aid;
mod electric;
mod latch;

pub use aid::Aid;
pub(super) use aid::{Asks, Watch};
pub use latch::{Adrift, Latch};

use kn_couple_rigging::Overrun;
use kn_couple_traction::{Hitch, Sprung, Tyre};
use kn_math::DVec3;
use kn_physics::{BodyId, JointDesc, JointFriction, JointId, JointKind, JointMotion, World};
use kn_tyre::size::{Designation, Generated};
use kn_units::{Kilograms, Meters, NewtonMeters, Radians};

use super::build::{AIR, Place, body, lump};
use super::lines::TrailerAir;
use electric::Electric;
use latch::Coupling;

use super::corner::parts;
use super::design::{Design, Spring};

/// Its centre's height, m, its track, and each wheel's hub and wheel, kg.
const HEIGHT: f64 = 0.75;
const TRACK: f64 = 1.9;
const CORNER: [f64; 2] = [12.0, 18.0];
/// Its tyres, run at the pressure their load asks.
const TYRE: &str = "195/70R14 91T";
/// Its springs' coils (wire, mean diameter, m, and active turns), 1.5 Hz under it, and its dampers.
const COIL: Spring = Spring::Coil([0.014, 0.10, 6.5]);
const DAMPER: [f64; 3] = [0.032, 3.0e5, 1.3e5];
/// The coupling head's mass, kg, and the ball's height over the road, m.
const HEAD: f64 = 8.0;
const BALL: f64 = 0.42;
/// How far behind a vehicle's rear axle its ball stands, m (Zanchetta's car: 0.850).
const OVERHANG: f64 = 0.85;

/// What is towed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Towed {
    /// A trailer with its load over its axle.
    #[default]
    Trailer,
    /// A caravan as heavy, its weight along its whole length.
    Caravan,
    /// The caravan with its load at the back: it lifts at the ball.
    Tail,
    /// The trailer with electric brakes.
    Electric,
    /// The same on a wire that is too thin.
    Thin,
}

impl Towed {
    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Trailer => Self::Caravan,
            Self::Caravan => Self::Tail,
            Self::Tail => Self::Electric,
            Self::Electric => Self::Thin,
            Self::Thin => Self::Trailer,
        }
    }

    /// Its name.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Trailer => "a 1.4 t trailer",
            Self::Caravan => "a 1.4 t caravan",
            Self::Tail => "a 1.4 t caravan loaded behind",
            Self::Electric => "a 1.4 t trailer with electric brakes",
            Self::Thin => "a 1.4 t trailer with electric brakes on thin wire",
        }
    }

    /// Its mass, kg, its yaw inertia about its centre, kg·m², and its centre and its axle behind the ball, m.
    pub(super) const fn weighs(self) -> [f64; 4] {
        match self {
            Self::Trailer | Self::Electric | Self::Thin => [1_400.0, 778.0, 2.666, 2.8],
            // A uniform body 4.9 m long and 2.2 wide, 70 kg of it on the ball; and 40 kg lifting there.
            Self::Caravan => [1_400.0, 3_366.0, 3.705, 3.9],
            Self::Tail => [1_400.0, 3_366.0, 4.011, 3.9],
        }
    }

    /// Its drag coefficient times its frontal area, m² (estimates: an open trailer in its car's wake, a caravan of 2.2 by 2.3 m).
    const fn drag(self) -> f64 {
        match self {
            Self::Trailer | Self::Electric | Self::Thin => 0.5,
            Self::Caravan | Self::Tail => 2.5,
        }
    }

    /// Its body: length, height and width, m, its middle over its axle.
    const fn size(self) -> [f64; 3] {
        match self {
            Self::Trailer | Self::Electric | Self::Thin => [2.6, 0.5, 1.5],
            Self::Caravan | Self::Tail => [4.9, 1.1, 2.2],
        }
    }
}

/// One of its wheels.
struct Wheel {
    tyre: Tyre,
    hub: JointId,
    sprung: Sprung,
}

/// A trailer on its ball.
pub(super) struct Trailer {
    pub body: BodyId,
    car: BodyId,
    coupling: Coupling,
    wheels: [Wheel; 2],
    overrun: Overrun,
    /// Its brakes, where they are electric, and whether the car's brake lamps are lit.
    electric: Option<Electric>,
    pub lit: bool,
    towed: Towed,
    /// What it has against snaking, and its own watch for it.
    aid: Aid,
    watch: Watch,
    /// How far its wheels had turned at the last step, rad.
    turned: f64,
    /// Its brakes' torque in the last step, on the mean of its wheels, N·m.
    brakes: f64,
}

/// What it shows.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Pulled {
    /// The angle between it and what tows it, rad, its nose to the left of its tail positive, and how fast that grows, rad/s.
    pub angle: f64,
    /// How fast the angle grows, rad/s.
    pub rate: f64,
    /// What each of its tyres stands on the road with, N, left first.
    pub loads: [f64; 2],
    /// What each of its brakes holds its wheel with, N·m: its own push on the ball works them, or its magnets.
    pub brakes: f64,
    /// The share of the battery's voltage that its magnets get, and what they take, A; none where its push works its brakes.
    pub magnets: Option<[f64; 2]>,
    /// How well it is damped once it has swung a few times: the share of critical that takes each swing down to the next, below
    /// nothing where they grow.
    pub damping: Option<f64>,
    /// How wide its last swing was from side to side, rad.
    pub wide: f64,
    /// Whether something brakes against its swing now.
    pub calmed: bool,
    /// What it does once it is off its ball.
    pub adrift: Option<Adrift>,
    /// What the liquid in it does.
    pub surge: Option<Surge>,
    /// What its brakes' air does, where air works them.
    pub air: Option<TrailerAir>,
}

/// What a liquid load does, ahead and to the right.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Surge {
    /// What it pushes with past what the same load made fast would, N.
    pub push: [f64; 2],
    /// How far its centre has gone, m.
    pub gone: [f64; 2],
}

impl Trailer {
    /// `towed` behind the vehicle of `design` whose body is `chassis`, both straight and rolling as `place` has them.
    pub fn new(
        world: &mut World,
        chassis: BodyId,
        design: &Design,
        (towed, aid, latch): (Towed, Aid, Latch),
        place: &Place,
    ) -> Option<Self> {
        let [mass, yaw, behind, axle] = towed.weighs();
        let ball = DVec3::new(-0.5 * design.wheelbase - OVERHANG, BALL, 0.0);
        let size = Generated::from(&Designation::parse(TYRE)?, None)?;
        let r0 = size.free.value();
        let ahead = place.tilt * DVec3::X * place.speed;
        let still = [ahead, DVec3::ZERO];
        let [knuckle, wheel] = CORNER;
        let own = mass - 2.0 * (knuckle + wheel) - HEAD;
        // Its body makes up the whole trailer's centre and yaw inertia with its wheels at its axle and its head at the ball.
        let back = (mass * behind - 2.0 * (knuckle + wheel) * axle) / own;
        let height = (mass * HEIGHT - 2.0 * (knuckle + wheel) * r0 - HEAD * BALL) / own;
        let [l, h, w] = towed.size();
        let at = |m: f64, x: f64| m * (x - behind) * (x - behind);
        let wheels_yaw = 2.0 * (at(knuckle + wheel, axle) + (knuckle + wheel) * 0.25 * TRACK * TRACK);
        let turning = yaw - at(own, back) - at(HEAD, 0.0) - wheels_yaw;
        let inertia = [own * (h * h + w * w) / 12.0, turning, turning.max(own * (l * l + h * h) / 12.0)];
        let centre = DVec3::new(ball.x - back, height, 0.0);
        let shape = DVec3::new(l, h, w);
        let chassis_of = body(world, (own, shape), inertia, place.pose(centre), still)?;
        let head = body(world, (HEAD, lump(HEAD)), [0.05; 3], place.pose(ball), still)?;
        let electric = matches!(towed, Towed::Electric | Towed::Thin).then(|| Electric::new(towed == Towed::Thin));
        // A coupling for electric brakes does not slide.
        let stroke = if electric.is_some() { Meters::new(1e-3) } else { Overrun::stroke() };
        let limits = Some([Meters::new(0.0), stroke]);
        // Pushed in, the head slides back into the drawbar.
        let slide = JointDesc::new(JointKind::Slider { limits }, ball - centre, DVec3::ZERO, DVec3::NEG_X);
        let slide = world.add_joint(chassis_of, head, &slide).ok()?;
        let car = world.pose(chassis)?;
        let on_car = car.rotation.inverse() * (place.tilt * ball - car.position);
        let grips = JointFriction { torque: NewtonMeters::new(aid.grips()), ..JointFriction::default() };
        let ball_joint = JointDesc::new(JointKind::Ball, on_car, DVec3::ZERO, DVec3::X).with_friction(grips);
        let on_ball = world.add_joint(chassis, head, &ball_joint).ok()?;
        // Its nose lifts by turning the whole of it about its axle; the car's tail drops by turning it about its middle, its mass as far out as its axles.
        let nose = HEAD + (inertia[2] + own * (axle - back) * (axle - back)) / (axle * axle);
        let out = 1.0 + 2.0 * OVERHANG / design.wheelbase;
        let tail = design.mass / (1.0 + out * out);
        let nose = nose * tail / (nose + tail);
        let coupling = Coupling::new(on_ball, (chassis, on_car), head, (latch, nose));
        let hub = |side: f64| DVec3::new(ball.x - axle, r0, side * 0.5 * TRACK);
        // The ball takes what the axle does not.
        let load = 9.806_65 * (0.5 * mass * behind / axle - knuckle - wheel);
        let mut on = |side| mount(world, (chassis_of, centre), &size, hub(side), (load, place));
        let wheels = [on(-1.0)?, on(1.0)?];
        let overrun = Overrun::new(slide, Kilograms::new(mass), 2, size.free);
        let overrun = coupling.cable(overrun, (chassis_of, ball - centre));
        Some(Self {
            body: chassis_of,
            car: chassis,
            coupling,
            wheels,
            overrun,
            electric,
            lit: false,
            towed,
            aid,
            watch: Watch::default(),
            turned: 0.0,
            brakes: 0.0,
        })
    }

    /// Sets its rows for a coming step on the road `under` each tyre, its brakes put on by its push. False where one could not be.
    pub fn prepare<R: kn_couple_traction::Road>(&mut self, world: &mut World, under: impl Fn(&Tyre) -> R) -> bool {
        if let (Some((v, _)), Some(pose)) = (world.velocity(self.body), world.pose(self.body)) {
            world.apply_force(self.body, v * (-0.5 * AIR * self.towed.drag() * v.length()), pose.position);
        }
        let dt = world.settings().step.value();
        if self.coupling.step(world, dt) {
            let wheels = self.wheels.iter().filter_map(|w| world.joint_bodies(w.hub)).flat_map(|(a, b)| [a, b]);
            let all: Vec<BodyId> = [self.body, self.coupling.head].into_iter().chain(wheels).collect();
            Coupling::free(world, all);
        }
        let turned = [0, 1].map(|n| match self.wheels.get(n).and_then(|w| world.joint_motion(w.hub)) {
            Some(JointMotion::Turning { angle, .. }) => -angle.value(),
            _ => self.turned,
        });
        let brakes = if let Some(electric) = &mut self.electric {
            electric.step(world, self.car, self.lit, turned, world.settings().step)
        } else {
            [self.overrun.step(world, Radians::new(turned[0] - self.turned)); 2]
        };
        self.turned = turned[0];
        let own = if self.aid == Aid::Own { self.calms(world) } else { 0.0 };
        let brakes = brakes.map(|b| NewtonMeters::new(b.value().max(own)));
        self.brakes = 0.5 * brakes.iter().map(|b| b.value()).sum::<f64>();
        let calm = kn_units::MetersPerSecond::new(0.0);
        self.wheels.iter_mut().zip(brakes).all(|(w, brake)| {
            w.tyre.set_brake(brake);
            let road = under(&w.tyre);
            w.tyre.prepare(world, &road) && w.sprung.prepare(world, (kn_units::Kelvin::STANDARD_AMBIENT, calm))
        })
    }

    /// What it holds each of its wheels with against its own swing, N·m.
    fn calms(&mut self, world: &World) -> f64 {
        let Some((v, turns)) = world.velocity(self.body) else { return 0.0 };
        let radius = self.tyres().next().map_or(0.0, |t| t.size().free.value());
        let weight = 9.806_65 * self.towed.weighs()[0];
        self.watch.caravan(turns.y, v.length(), [weight, radius], world.settings().step.value())
    }

    /// Reads its tyres after the world's step.
    pub fn finish(&mut self, world: &World) {
        for w in &mut self.wheels {
            w.tyre.finish(world);
        }
    }

    /// Its tyres.
    pub fn tyres(&self) -> impl Iterator<Item = &Tyre> {
        self.wheels.iter().map(|w| &w.tyre)
    }

    /// What it shows.
    pub fn reading(&self, world: &World) -> Pulled {
        let loads = {
            let [left, right] = &self.wheels;
            [left, right].map(|w| w.tyre.load().value())
        };
        let magnets = self.electric.as_ref().map(|e| [e.duty, e.amps()]);
        let calmed = self.watch.on.is_some();
        let adrift = self.coupling.off.then(|| Adrift {
            gap: self.coupling.gap(world),
            speed: world.velocity(self.body).map_or(0.0, |v| v.0.length()),
            braked: self.overrun.hand_drawn(),
        });
        Pulled { loads, brakes: self.brakes, magnets, calmed, adrift, ..Pulled::between(world, self.body, self.car) }
    }
}

impl Pulled {
    /// How the body `behind` stands to the one `ahead` that pulls it.
    pub(super) fn between(world: &World, behind: BodyId, ahead: BodyId) -> Self {
        let heads = |b: BodyId| world.pose(b).map_or(DVec3::X, |p| p.rotation * DVec3::X);
        let spin = |b: BodyId| world.velocity(b).map_or(0.0, |v| v.1.y);
        let (own, car) = (heads(behind), heads(ahead));
        let turn = |d: DVec3| libm::atan2(-d.z, d.x);
        let whole = 2.0 * core::f64::consts::PI;
        let angle = libm::remainder(turn(own) - turn(car), whole);
        Self { angle, rate: spin(behind) - spin(ahead), ..Self::default() }
    }
}

/// Its swings one after another: the furthest it went each way.
#[derive(Clone, Debug, Default)]
pub(super) struct Swings {
    peaks: Vec<f64>,
    rate: f64,
}

impl Swings {
    /// Takes its angle and its rate as they are after a step.
    pub fn add(&mut self, angle: f64, rate: f64) {
        if rate * self.rate < 0.0 {
            self.peaks.push(angle);
        }
        self.rate = rate;
    }

    /// How wide its last one was from side to side, rad.
    pub fn wide(&self) -> f64 {
        match self.peaks.as_slice() {
            [.., a, b] => (b - a).abs(),
            _ => 0.0,
        }
    }

    /// The share of critical damping its swings show: the mean fall of their logarithm over half a turn, `δ / √(π² + δ²)`, each from
    /// one side to the other, which the middle it swings about drops out of. None before four of them.
    pub fn damping(&self) -> Option<f64> {
        let sweeps: Vec<f64> =
            self.peaks.windows(2).skip(1).filter_map(|w| Some((w.first()? - w.get(1)?).abs())).collect();
        let (first, last) = (sweeps.first()?, sweeps.last()?);
        let n = f64::from(u32::try_from(sweeps.len().checked_sub(1)?).ok()?);
        if n < 3.0 {
            return None;
        }
        let fall = libm::log(first / last) / n;
        Some(fall / libm::hypot(core::f64::consts::PI, fall))
    }
}

/// One wheel on its carrier, which slides on a spring that stands under `load`, N.
fn mount(
    world: &mut World,
    (chassis, centre): (BodyId, DVec3),
    size: &Generated,
    hub: DVec3,
    (load, place): (f64, &Place),
) -> Option<Wheel> {
    let [knuckle, wheel] = CORNER;
    let r0 = size.free.value();
    let ahead = place.tilt * DVec3::X * place.speed;
    let carrier = body(world, (knuckle, lump(knuckle)), [knuckle * 0.01; 3], place.pose(hub), [ahead, DVec3::ZERO])?;
    let limits = Some([Meters::new(-0.14), Meters::new(0.14)]);
    let slide = JointDesc::new(JointKind::Slider { limits }, hub - centre, DVec3::ZERO, DVec3::Y);
    world.add_joint(chassis, carrier, &slide).ok()?;
    let ends = [(chassis, hub - centre + DVec3::Y * super::corner::MOUNT), (carrier, DVec3::ZERO)];
    let sprung = Sprung::new(world, ends.map(|(body, point)| Hitch { body, point }), parts(COIL, DAMPER, load)).ok()?;
    let turn = [wheel * r0 * r0 / 2.0, wheel * r0 * r0 / 2.0, wheel * r0 * r0 * 0.8];
    let rolling = [ahead, place.tilt * DVec3::Z * (-place.speed / r0)];
    let shape = DVec3::new(r0, r0, size.width.value());
    let turning = body(world, (wheel, shape), turn, place.pose(hub), rolling)?;
    let pin = JointDesc::new(JointKind::Hinge { limits: None }, DVec3::ZERO, DVec3::ZERO, DVec3::Z);
    let hub = world.add_joint(carrier, turning, &pin).ok()?;
    let tyre = Tyre::new(world, (turning, hub), DVec3::Z, *size, size.placard).ok()?;
    Some(Wheel { tyre, hub, sprung })
}
