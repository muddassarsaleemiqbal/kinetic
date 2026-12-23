//! A soil tool's leg on its pin, held to its work by a bolt, a spring or a ram on an accumulator ([`kn_terrain_tool::Guard`];
//! `docs/decisions.md` §981).
//!
//! The leg is a body of its own, on a hinge that stops it at its work and at the top of its swing. A strut's torque is the hinge's drive. It is
//! set from the angle the leg stands at, and changes little over a step: a leg of 25 kg·m² on 1 × 10⁴ N·m/rad swings at 20 rad/s, a twelfth of a radian of its cycle a step. A bolt is a stiff two-way row on the hinge that gives no more than it breaks at, and when a step has asked for all of that
//! it is in two.

use kn_math::DVec3;
use kn_physics::{
    BodyId, Drive, ExternalKind, ExternalRowId, JointDesc, JointError, JointId, JointKind, JointMotion, RowSide, World,
};
use kn_terrain_tool::Guard;
use kn_units::{NewtonMeterSecondsPerRadian, NewtonMeters, Radians};

/// How far a leg swings, rad (chosen: a point 0.75 m under its pin comes up 0.28 m).
const SWINGS: f64 = 0.9;
/// Past what swing it has tripped, and under which it is at its work again, rad.
const TRIPPED: [f64; 2] = [0.1, 0.02];
/// What a strut's oil or a spring's leaves rub with as the leg swings, N·m·s/rad (an estimate: a fifth of critical).
const RUBS: f64 = 700.0;
/// What a bolt in its holes gives, N·m/rad, and its damping, N·m·s/rad (estimates: 2 × 10⁸ N/m at 0.17 m; a fifth of critical).
const FIRM: [f64; 2] = [5.8e6, 5.0e3];

/// A leg and what holds it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Leg {
    joint: JointId,
    /// The bolt's row.
    row: ExternalRowId,
    guard: Guard,
    /// Whether its bolt is in two.
    snapped: bool,
    /// Whether it is off its stop, and how often it has been.
    up: bool,
    trips: u32,
}

impl Leg {
    /// `leg` hung from `frame`, both standing as they are at work: the pin's place in each one's own frame, and the way across that the leg turns
    /// about, right-handed, as its point swings back.
    ///
    /// # Errors
    ///
    /// As [`World::add_joint`]'s.
    pub fn new(
        world: &mut World,
        (frame, leg): (BodyId, BodyId),
        pins: [DVec3; 2],
        across: DVec3,
        guard: Guard,
    ) -> Result<Self, JointError> {
        let limits = Some([Radians::new(0.0), Radians::new(SWINGS)]);
        let joint =
            world.add_joint(frame, leg, &JointDesc::new(JointKind::Hinge { limits }, pins[0], pins[1], across))?;
        let row = world.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], SLACK)?;
        let mut made = Self { joint, row, guard, snapped: false, up: false, trips: 0 };
        let _ = made.prepare(world);
        Ok(made)
    }

    /// How far it has swung back from its work.
    #[must_use]
    pub fn swung(&self, world: &World) -> Radians {
        match world.joint_motion(self.joint) {
            Some(JointMotion::Turning { angle, .. }) => angle,
            _ => Radians::new(0.0),
        }
    }

    /// How often it has let its tool go.
    #[must_use]
    pub const fn trips(&self) -> u32 {
        self.trips
    }

    /// Whether its bolt is in two.
    #[must_use]
    pub const fn snapped(&self) -> bool {
        self.snapped
    }

    /// What holds it.
    #[must_use]
    pub const fn guard(&self) -> &Guard {
        &self.guard
    }

    /// Lets `share` of its accumulator's gas out.
    pub const fn leak(&mut self, share: f64) {
        self.guard.leak(share);
    }

    /// Fits a new bolt. A leg that hangs back is to be at its stop again first: false, and nothing done, where it is not.
    pub fn mend(&mut self, world: &World) -> bool {
        let home = self.swung(world).value() < TRIPPED[1];
        self.snapped &= !home;
        home
    }

    /// Phase 1: what holds it over the coming step, after what the last one did to it. False where the world refused.
    pub fn prepare(&mut self, world: &mut World) -> bool {
        let swung = self.swung(world);
        if self.up {
            self.up = swung.value() > TRIPPED[1];
        } else if swung.value() > TRIPPED[0] {
            (self.up, self.trips) = (true, self.trips + 1);
        }
        let holds = self.guard.holds(swung);
        match self.guard {
            Guard::Reset(..) => {
                let damping = NewtonMeterSecondsPerRadian::new(RUBS);
                world.set_joint_drive(self.joint, Drive::Torque { torque: NewtonMeters::new(-holds.value()), damping });
                true
            }
            Guard::Bolt(_) => {
                let most = holds.value();
                self.snapped |= world.external_row_force(self.row).is_some_and(|f| f.abs() >= most * (1.0 - 1e-9));
                let [stiffness, damping] = FIRM;
                let whole = ExternalKind::Compliant { stiffness, damping, position: swung.value(), least: -most, most };
                world.set_external_row(self.row, if self.snapped { SLACK } else { whole })
            }
        }
    }
}

/// A bolt in two.
const SLACK: ExternalKind = ExternalKind::Bounded { cap: 0.0, slope: 0.0, rate: 0.0 };

#[cfg(test)]
mod tests {
    use kn_physics::{BodyDesc, Material, Pose, Settings, Shape};

    use super::*;

    /// How far the pin stands over the floor, and how high the block over it, m.
    const PIN: f64 = 0.80;
    const BLOCK: f64 = 0.10;

    /// A frame driven along at 0.1 m/s takes a leg 0.75 m long over a block 0.1 m high that nothing moves. What the drive pushed with at the most, N; how
    /// often the leg went; whether its bolt did; and how far back it ends, rad.
    fn over(guard: Guard) -> (f64, u32, bool, f64) {
        let mut w = World::new(Settings::default());
        let steel = Material { friction: 0.0, ..Material::STEEL };
        let mut frame = BodyDesc::dynamic(Shape::cuboid(DVec3::splat(0.4)), steel, Pose::at(DVec3::Y * PIN));
        frame.velocity = DVec3::X * 0.1;
        let frame = w.add_body(&frame).unwrap();
        let bar = DVec3::new(0.1, 0.75, 0.1);
        let mut leg = BodyDesc::dynamic(Shape::cuboid(bar), steel, Pose::at(DVec3::Y * (PIN - 0.375)));
        leg.velocity = DVec3::X * 0.1;
        let body = w.add_body(&leg).unwrap();
        let block = Shape::cuboid(DVec3::new(0.2, BLOCK, 0.4));
        w.add_body(&BodyDesc::fixed(block, steel, Pose::at(DVec3::new(0.2, 0.5 * BLOCK, 0.0)))).unwrap();
        w.ignore_contacts(frame, body);
        let ways = [DVec3::X, DVec3::Y, DVec3::Z];
        let held = |force, moment| [RowSide::Body { body: frame, force, point: DVec3::Y * PIN, moment }];
        let push = |w: &mut World, sides: [RowSide; 1], rate| {
            w.add_external_row(&sides, ExternalKind::Bounded { cap: 1e9, slope: 0.0, rate }).unwrap()
        };
        let drive = push(&mut w, held(DVec3::X, DVec3::ZERO), 0.1);
        let mut rest = vec![drive];
        rest.extend(ways[1..].iter().map(|&f| push(&mut w, held(f, DVec3::ZERO), 0.0)));
        rest.extend(ways.iter().map(|&m| push(&mut w, held(DVec3::ZERO, m), 0.0)));
        let mut leg = Leg::new(&mut w, (frame, body), [DVec3::ZERO, DVec3::Y * 0.375], DVec3::NEG_Z, guard).unwrap();
        let mut most = 0.0_f64;
        for _ in 0..240 * 12 {
            assert!(leg.prepare(&mut w));
            w.step();
            most = most.max(w.external_row_force(drive).unwrap());
        }
        (most, leg.trips(), leg.snapped(), leg.swung(&w).value())
    }

    /// The block's top edge meets the leg's face, 0.05 m ahead of its middle, 0.7 m under its pin. With the leg swung back by `θ` that is `d = 0.7 / cos θ −
    /// 0.05 tan θ` down the leg, and the edge pushes square to the face. So by moments about the pin the drive must push with `(M + W 0.375 sin θ) cos θ / d` against what
    /// holds the leg, `M`, and its weight; the strut's rubbing adds some 1 %, and a bolt's load comes up by a tenth a step. A spring and a ram let it over and set it again. A ram that has lost a third of its gas lets go at a third less. A bolt
    /// goes once, and leaves the leg hanging, free.
    #[test]
    fn a_leg_goes_over_a_stone_at_its_release_and_sets_itself_again() {
        let weight = 7_850.0 * 0.0075 * 9.81;
        let by_hand = |g: &Guard| {
            let pushes = (0..60).map(|i| {
                let t = 0.01 * f64::from(i);
                let (s, c) = (libm::sin(t), libm::cos(t));
                let down = (PIN - BLOCK) / c - 0.05 * s / c;
                (g.holds(Radians::new(t)).value() + weight * 0.375 * s) * c / down
            });
            pushes.fold(0.0, f64::max)
        };
        let mut low = Guard::RAM;
        low.leak(1.0 / 3.0);
        for guard in [Guard::SPRING, Guard::RAM, low, Guard::BOLT] {
            let (most, trips, snapped, swung) = over(guard);
            println!("{most:.0} N for {:.0} by hand, went {trips} times, swung {swung:.3} rad", by_hand(&guard));
            assert!((most / by_hand(&guard) - 1.0).abs() < 0.05, "{most} N");
            assert!(trips == 1 && swung.abs() < 0.01, "{trips} times, {swung} rad");
            assert_eq!(snapped, matches!(guard, Guard::Bolt(_)));
        }
    }
}
