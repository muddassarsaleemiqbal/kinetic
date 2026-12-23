//! A vehicle's steering: its rack across the body behind the front axle, a tie rod to each knuckle's arm, the column the
//! driver's hands turn, and what helps them.

use kn_couple_traction::{Hitch, Rolled, Steering, Supply};
use kn_math::DVec3;
use kn_physics::{BodyId, JointDesc, JointKind, World};
use kn_suspension::hands::{Ask, Hands};
use kn_suspension::rod::Rod;
use kn_suspension::steer::{Electric, Helper, Hydraulic, Rack};
use kn_units::{
    CubicMetersPerSecond, KilogramMetersSquared, Kilograms, Meters, MetersPerSecond, NewtonMeters,
    NewtonMetersPerRadian, Newtons, Pascals, Radians, SquareMeters, Watts,
};

use super::build::{Corner, Place, body, lump};
use super::design::{Design, Steers};

/// How far a rack's ends stand in from its arms', m.
const RODS: f64 = 0.3;
/// Its tie rods' steel, C45E quenched and tempered (EN 10083-2), yields at, Pa.
const YIELDS: f64 = 490e6;
/// How far their outer ends are cranked, in shanks (an estimate: 5 mm on a car's).
const CRANKED: f64 = 0.35;

/// The steering and the hands on it.
pub(super) struct Steered {
    pub steering: Steering,
    pub rods: Vec<Rolled>,
    hands: Hands,
    /// What the driver asks of the wheel, and the speed their hands go by.
    pub ask: Ask,
    pub calm: Option<MetersPerSecond>,
    arm: f64,
    supply: Supply,
}

/// The rack and what helps it.
fn made(d: &Steers) -> (Rack, Helper) {
    let [turn, travel] = d.rack;
    let heavy = if d.oil { 4.0 } else { 1.0 };
    let rack = Rack {
        turn: Meters::new(turn),
        travel: Meters::new(travel),
        mass: Kilograms::new(3.0 * heavy),
        friction: Newtons::new(d.friction),
        bar: NewtonMetersPerRadian::new(115.0),
        stops: Radians::new(0.12),
        inertia: KilogramMetersSquared::new(0.035 * heavy),
        drag: NewtonMeters::new(0.2),
    };
    let helper = if d.oil {
        // Its pump's relief at 130 bar, and its valve all but shut at 5 N·m of the bar.
        let relief = 1.3e7;
        Helper::Hydraulic(Hydraulic {
            piston: SquareMeters::new(d.most / relief),
            edge: SquareMeters::new(1.18e-5),
            closes: Radians::new(0.047),
            relief: Pascals::new(relief),
        })
    } else {
        Helper::Electric(Electric {
            most: Newtons::new(d.most),
            power: Watts::new(700.0),
            windings: Watts::new(500.0),
            from: NewtonMeters::new(0.5),
            full: NewtonMeters::new(5.0),
            halves: MetersPerSecond::new(15.0),
            geared: Kilograms::new(250.0),
        })
    };
    (rack, helper)
}

impl Steered {
    /// The steering of the vehicle whose body `chassis` has its centre at `centre`, on its front `corners`' knuckles.
    pub fn new(
        world: &mut World,
        (chassis, centre): (BodyId, DVec3),
        corners: &[Corner],
        d: &Design,
        place: &Place,
    ) -> Option<Self> {
        let s = &d.steering;
        let (made, helper) = made(s);
        let ahead = place.tilt * DVec3::X * place.speed;
        let hub = corners.first()?.tyre.size().free.value();
        // The balls stand behind the kingpins, on the lines from those to the rear axle's middle, so that the inner wheel
        // turns more (Ackermann).
        let half = 0.5 * d.track;
        let ball = |side: f64| DVec3::new(s.trail - s.arm, 0.0, -side * s.arm * half / d.wheelbase);
        let middle = DVec3::new(0.5 * d.wheelbase + s.trail - s.arm, hub, 0.0);
        let mut turned = |mass: f64, inertia: f64, at: DVec3| {
            body(world, (mass, lump(mass)), [inertia; 3], place.pose(at), [ahead, DVec3::ZERO])
        };
        let bar = turned(made.mass.value(), 0.2 * made.mass.value(), middle)?;
        let wheel = turned(2.0, made.inertia.value(), middle)?;
        let limits = Some([Meters::new(-made.travel.value()), made.travel]);
        // Balls behind their kingpins go right as the wheels turn left.
        let slide = JointDesc::new(JointKind::Slider { limits }, middle - centre, DVec3::ZERO, DVec3::Z);
        let slide = world.add_joint(chassis, bar, &slide).ok()?;
        let column = JointDesc::new(JointKind::Hinge { limits: None }, middle - centre, DVec3::ZERO, DVec3::X);
        let column = world.add_joint(chassis, wheel, &column).ok()?;
        let steering = Steering::new(world, [slide, column], (made, helper)).ok()?;
        let mut rods = Vec::new();
        for (c, side) in corners.iter().zip([-1.0, 1.0]) {
            let ball = ball(side);
            let end = DVec3::Z * (side * (half - RODS) + ball.z);
            let ends = [Hitch { body: bar, point: end }, Hitch { body: c.knuckle?, point: ball }];
            let mut rod = Rolled::new(world, (chassis, DVec3::Z), ends, (s.rods, 30.0)).ok()?;
            let steel = Rod::new(Meters::new(rod.rest.abs()), Meters::new(s.shank), Pascals::new(YIELDS));
            rod.rod = Some(Rod { cranked: Meters::new(CRANKED * s.shank), ..steel });
            rods.push(rod);
        }
        Some(Self {
            steering,
            rods,
            hands: Hands::default(),
            ask: Ask::Hold(Radians::new(0.0)),
            calm: None,
            arm: s.arm,
            // Its engine runs: a truck's pump gives 16 l/min.
            supply: Supply { flow: CubicMetersPerSecond::new(16e-3 / 60.0), live: true },
        })
    }

    /// How far the front wheels turn, rad to the left, for each the steering wheel stands at `angle`, with nothing on them.
    pub fn steers(&self, angle: f64) -> f64 {
        libm::asin((angle * self.steering.rack.reach() / self.arm).clamp(-1.0, 1.0))
    }

    /// Where the steering wheel stands for the front wheels to turn by `steer`.
    pub fn wheel(&self, steer: f64) -> Radians {
        Radians::new(libm::sin(steer) * self.arm / self.steering.rack.reach())
    }

    /// How far the steering wheel turns either way before its rack stands on its stops.
    pub fn lock(&self) -> Radians {
        let rack = &self.steering.rack;
        Radians::new(rack.travel.value() / rack.reach())
    }

    /// Sets it for a coming step at `speed`.
    pub fn prepare(&mut self, world: &mut World, speed: MetersPerSecond) -> bool {
        let Some(wheel) = self.steering.wheel(world) else { return false };
        let step = world.settings().step;
        let grip = self.hands.turn(self.ask, wheel, self.calm.unwrap_or(speed), step);
        let mut fine = self.steering.prepare(world, grip, self.supply, speed);
        for rod in &mut self.rods {
            fine &= rod.prepare(world);
        }
        fine
    }
}
