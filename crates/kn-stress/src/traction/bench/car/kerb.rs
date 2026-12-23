//! A traffic island whose nose goes between the wheels: its kerb comes in on the left ones from inside, at a slant. Its face pushes them out where
//! it meets them, ahead of the hub. That turns the front one about its kingpin and pushes its tie rod, which lies behind the axle,
//! together, and past what the rod holds it bends ([`kn_suspension::rod::Rod`]). From outside the same blow would only pull it. The rest of the blow is the lower arm's, which
//! folds in its turn ([`kn_suspension::arm::Arm`]).
//!
//! Or a kerb stone fallen off a lorry, square across the left wheels' way: they strike its edges and climb it, and what drives them back is all the
//! arm's.

use kn_math::DVec3;
use kn_physics::{BodyId, ExternalKind, ExternalRowId, RowSide, World};
use kn_tyre::size::Generated;

use super::build::Car;

/// What is struck.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Struck {
    /// A traffic island's nose, from inside, at a slant.
    Island,
    /// A kerb stone lying across the left wheels' way.
    Stone,
}

/// Where the stone begins along the road, m, how long it is, how high, and the slant it comes in at, as a slope.
const NOSE: f64 = 60.0;
const LONG: f64 = 1.5;
const HIGH: f64 = 0.12;
const SLANT: f64 = 0.17;
/// The stone's way across the car, a wheel's width and some to spare, along the road and up, m: a 150 by 305 mm kerb lying flat.
const LIES: [f64; 3] = [0.6, 0.305, 0.15];
/// How far clear of the tyre's inner side its nose stands, m.
const CLEAR: f64 = 0.05;
/// A tyre against a kerb, its side or its tread, N/m, until its rim is met this far in from the side, m, and the rim after that; how much of critical either damps by, on
/// this mass, kg (estimates).
const SIDE: f64 = 2.5e5;
const RIM: (f64, f64) = (0.03, 3e6);
const DAMPED: (f64, f64) = (0.1, 40.0);

/// The speed its driver goes on at once it is struck, m/s, and how far past its nose they drive, m: straight again by then.
const LIMPS: f64 = 20.0 / 3.6;
const FAR: f64 = 70.0;

/// What the blow has done.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Bent {
    /// The most a wheel has met the kerb with, N.
    pub blow: f64,
    /// How much shorter the left tie rod is, m, and how far its middle stands out, m.
    pub shorter: f64,
    /// See above.
    pub bow: f64,
    /// How far the left strut leans at its foot toward the body, and back, for its folded arm, rad.
    pub leans: [f64; 2],
    /// How far the front wheels point apart, rad, positive toed out.
    pub toe: f64,
    /// What the two front tyres push against one another with, N.
    pub fight: f64,
    /// Where the steering wheel stands to go straight on, rad to the left.
    pub wheel: f64,
}

/// The kerb beside one wheel.
#[derive(Clone, Copy, Debug)]
struct Met {
    corner: usize,
    body: BodyId,
    row: ExternalRowId,
}

/// The kerb.
#[derive(Clone, Debug)]
pub(super) struct Kerb {
    wheels: Vec<Met>,
    /// Where its nose is, and the way it runs.
    nose: DVec3,
    along: DVec3,
    struck: Struck,
    /// The toe it had before.
    toed: f64,
    pub done: Bent,
}

const IDLE: ExternalKind = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };

impl Kerb {
    /// An island between `car`'s wheels, by its left ones, or a stone before those.
    pub fn new(car: &mut Car, struck: Struck) -> Option<Self> {
        let size = car.corners.get(1)?.tyre.size();
        let side = 0.5 * (size.width.value() - car.design.track);
        let mut wheels = Vec::new();
        for corner in [0, 2] {
            let c = car.corners.get(corner)?;
            let body = c.knuckle.unwrap_or(c.carrier);
            let side = RowSide::Body { body, force: DVec3::Z, point: DVec3::ZERO, moment: DVec3::ZERO };
            wheels.push(Met { corner, body, row: car.world.add_external_row(&[side], IDLE).ok()? });
        }
        let (nose, along) = match struck {
            Struck::Island => (side + CLEAR, DVec3::new(1.0, 0.0, -SLANT).normalize()),
            Struck::Stone => (0.5 * (LIES[0] - car.design.track), DVec3::NEG_Z),
        };
        Some(Self { wheels, nose: DVec3::new(NOSE, 0.0, nose), along, struck, toed: toe(car)?, done: Bent::default() })
    }

    /// The speed its driver holds, who came at `speed`: a slow one once it has been struck, until it is far enough past to stop.
    pub fn holds(&self, x: f64, speed: f64) -> Option<f64> {
        let holds = if self.done.blow > 0.0 { speed.min(LIMPS) } else { speed };
        (x < NOSE + FAR).then_some(holds)
    }

    /// Its two ends on the road, and how high it stands, to draw it.
    pub fn ends(&self) -> ([DVec3; 2], f64) {
        ([self.nose, self.nose + self.along * self.long()], if self.struck == Struck::Stone { LIES[2] } else { HIGH })
    }

    /// How long its face is, m.
    const fn long(&self) -> f64 {
        match self.struck {
            Struck::Island => LONG,
            Struck::Stone => LIES[0],
        }
    }

    /// Sets its push on the wheels for a coming step.
    pub fn prepare(&self, car: &mut Car) {
        for m in &self.wheels {
            let Some(c) = car.corners.get(m.corner) else { continue };
            let size = c.tyre.size();
            let kind = self.meets(&car.world, m, size);
            let _ = match kind {
                Some((side, kind)) => {
                    car.world.set_external_row_sides(m.row, &[side]) && car.world.set_external_row(m.row, kind)
                }
                None => car.world.set_external_row(m.row, IDLE),
            };
        }
    }

    /// The push on one wheel on a tyre of `size`, where the kerb meets it.
    fn meets(&self, world: &World, m: &Met, size: &Generated) -> Option<(RowSide, ExternalKind)> {
        let (pose, (v, w)) = (world.pose(m.body)?, world.velocity(m.body)?);
        let (radius, width) = (size.free.value(), size.width.value());
        let out = pose.rotation * DVec3::Z;
        // Its axle points right, so up × axle is ahead.
        let ahead = DVec3::Y.cross(out).try_normalize()?;
        // Off the kerb's face, to the road's side.
        let face = DVec3::Y.cross(self.along);
        let (at, normal, depth, rim) = match self.struck {
            Struck::Island => {
                // The tyre is met at the height of the kerb's top, that far ahead of its hub.
                let down = (radius - HIGH).max(0.0);
                let reach = libm::sqrt((radius * radius - down * down).max(0.0));
                let at = pose.position + ahead * reach + out * (0.5 * width) - DVec3::Y * down;
                (at, face, -(at - self.nose).dot(face), RIM.0)
            }
            Struck::Stone => {
                // The nearest of its top to the hub: its front edge, its back one or what lies between them.
                let gone = pose.position - self.nose;
                let deep = -gone.dot(face).clamp(-LIES[1], 0.0);
                let at = pose.position.with_y(LIES[2]) - face * (gone.dot(face) + deep);
                let off = pose.position - at;
                (at, off.try_normalize()?, radius - off.length(), radius - 0.5 * size.rim.value())
            }
        };
        if !(0.0..self.long()).contains(&(at - self.nose).dot(self.along)) || depth <= 0.0 {
            return None;
        }
        let steel = RIM.1;
        let (force, stiffness) =
            if depth < rim { (SIDE * depth, SIDE) } else { (SIDE * rim + steel * (depth - rim), steel) };
        let (share, mass) = DAMPED;
        let damping = 2.0 * share * libm::sqrt(stiffness * mass);
        // Only what drives it in is damped.
        let into = (v + w.cross(at - pose.position)).dot(normal) < 0.0;
        let damping = if into { damping } else { 0.0 };
        let side = RowSide::Body { body: m.body, force: normal, point: at, moment: DVec3::ZERO };
        let kind = ExternalKind::Compliant {
            stiffness,
            damping,
            position: -force / stiffness,
            least: 0.0,
            most: f64::INFINITY,
        };
        Some((side, kind))
    }

    /// Reads what it has done, over a step of `dt`: `sides` the road's push to the left on the front tyres.
    pub fn read(&mut self, car: &Car, sides: [f64; 2], dt: f64) {
        let blows = self.wheels.iter().filter_map(|m| car.world.external_row_force(m.row));
        self.done.blow = blows.fold(self.done.blow, f64::max);
        if let Some(rod) = car.steered.rods.first().and_then(|r| r.rod) {
            (self.done.shorter, self.done.bow) = (rod.shorter.value(), rod.bow().value());
        }
        if let Some(leans) = leant(car) {
            self.done.leans = leans;
        }
        let eased = dt / 0.5;
        let [left, right] = sides;
        let fight = 0.5 * (left - right);
        self.done.fight += (fight - self.done.fight) * eased;
        self.done.toe += (toe(car).unwrap_or(self.toed) - self.toed - self.done.toe) * eased;
        self.done.wheel += (car.steered.steering.felt.angle - self.done.wheel) * eased;
    }
}

/// How far the left front strut leans on its carrier, its foot toward the body and back, rad.
fn leant(car: &Car) -> Option<[f64; 2]> {
    let c = car.corners.first()?;
    let (strut, _) = c.strut?;
    let foot = car.world.pose(c.carrier)?.rotation.inverse() * car.world.pose(strut)?.rotation * -DVec3::Y;
    Some([libm::atan2(foot.z, -foot.y), libm::atan2(-foot.x, -foot.y)])
}

/// How far the front wheels point apart, rad.
fn toe(car: &Car) -> Option<f64> {
    // To the right.
    let heading = |n: usize| {
        let out = car.world.pose(car.corners.get(n)?.knuckle?)?.rotation * DVec3::Z;
        Some(libm::atan2(-out.x, out.z))
    };
    Some(heading(1)? - heading(0)?)
}
