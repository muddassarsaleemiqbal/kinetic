//! A door in a crash (`damage-wear-impacts.md` §6): the latch that holds it, and the opening it has to come out of.
//!
//! - **The latch** holds what the regulation proves it to in each of its two catches ([`Latch::CAR`]). Along and across are
//!   proved one at a time; together they count as one load by the ellipse through both. Past that the catch lets go, to the
//!   safety catch first, and past the safety catch's the door is free.
//! - **The opening** is racked when its frame shears: one diagonal grows and the other shrinks. A door is stiff in its own
//!   plane, so it stays the rectangle it was, and the gap round it gives its diagonal room for `√((w + 2g)² + (h + 2g)²) −
//!   √(w² + h²)`: 5.7 mm for a car's 1.0 by 1.1 m door with 2 mm round it. Once the short diagonal has lost more, the frame
//!   pinches it from corner to corner, and it can be swung out only by dragging the pinched corner over the frame until its
//!   edge is clear.

use kn_math::{DVec3, det};
use kn_units::{Meters, Newtons, NewtonsPerMeter, Radians};

/// Which of its catches a latch is held by.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Catch {
    /// Fully shut.
    #[default]
    Full,
    /// On the safety catch, ajar.
    Safety,
    /// Not held.
    Open,
}

/// A door's latch and its striker.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Latch {
    /// What the full catch holds along the vehicle, across the latch's face, and outward, the way the door opens.
    pub full: [Newtons; 2],
    /// What the safety catch holds, each way.
    pub safety: [Newtons; 2],
    /// The catch it is on.
    pub catch: Catch,
}

impl Latch {
    /// A car's side door's: 11 kN along and 9 kN across fully shut, 4.5 kN each on the safety catch (FMVSS 206,
    /// S4.1.1, load tests one and two; UN Regulation No. 11 is the same).
    pub const CAR: Self = Self {
        full: [Newtons::new(11_000.0), Newtons::new(9_000.0)],
        safety: [Newtons::new(4_500.0), Newtons::new(4_500.0)],
        catch: Catch::Full,
    };

    /// The load `along` and `across` over what the catch it is on holds; nothing for an open one.
    #[must_use]
    pub fn load(&self, along: Newtons, across: Newtons) -> f64 {
        let [l, t] = match self.catch {
            Catch::Full => self.full,
            Catch::Safety => self.safety,
            Catch::Open => return 0.0,
        };
        det::hypot(along / l, across / t)
    }

    /// Loads it: past what its catch holds it goes to the next, one at a time, for the door moves before the safety catch takes
    /// hold. `true` if it let go.
    pub fn pull(&mut self, along: Newtons, across: Newtons) -> bool {
        let gone = self.load(along, across) > 1.0;
        if gone {
            self.catch = if self.catch == Catch::Full { Catch::Safety } else { Catch::Open };
        }
        gone
    }
}

/// A hinged door in its opening.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Opening {
    /// The door, hinge to latch and foot to head.
    pub door: [Meters; 2],
    /// The gap all round it.
    pub gap: Meters,
    /// How deep its edge stands in the frame: a corner is clear once it has swung this far out.
    pub edge: Meters,
    /// The door's and the frame's stiffness from corner to corner.
    pub stiffness: NewtonsPerMeter,
    /// What its corners crumple at.
    pub crumple: Newtons,
    /// Its edge's friction on the frame.
    pub friction: f64,
}

impl Opening {
    /// How much longer the opening's short diagonal is than the door's, its corners where they stand now, in order round it:
    /// under nothing, the frame pinches the door.
    #[must_use]
    pub fn room(&self, [a, b, c, d]: [DVec3; 4]) -> Meters {
        let [w, h] = self.door.map(Meters::value);
        Meters::new(det::min(a.distance(c), b.distance(d)) - det::hypot(w, h))
    }

    /// The force the frame pinches the door with, corner to corner.
    #[must_use]
    pub fn pinch(&self, corners: [DVec3; 4]) -> Newtons {
        let over = (-self.room(corners).value()).max(0.0);
        Newtons::new((over * self.stiffness.value()).min(self.crumple.value()))
    }

    /// The pull at the latch's edge that starts the door, open by `swung`, out of a frame that pinches it: the corner there
    /// drags on the frame, the one at the hinge hardly moves, and once the edge is clear nothing holds it.
    #[must_use]
    pub fn drag(&self, corners: [DVec3; 4], swung: Radians) -> Newtons {
        let out = self.door[0].value() * det::sin(swung.value()).abs();
        if out >= self.edge.value() { Newtons::new(0.0) } else { self.pinch(corners) * self.friction }
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_units::{Meters, Newtons, NewtonsPerMeter, Radians};

    use super::{Catch, Latch, Opening};

    fn opening() -> Opening {
        Opening {
            door: [Meters::new(1.0), Meters::new(1.1)],
            gap: Meters::new(0.002),
            edge: Meters::new(0.05),
            stiffness: NewtonsPerMeter::new(1e6),
            crumple: Newtons::new(10e3),
            friction: 0.4,
        }
    }

    /// The corners of the frame round it, its head sheared `s` m along.
    fn racked(o: &Opening, s: f64) -> [DVec3; 4] {
        let (w, h) = (o.door[0].value() + 2.0 * o.gap.value(), o.door[1].value() + 2.0 * o.gap.value());
        [DVec3::ZERO, DVec3::X * w, DVec3::new(w + s, h, 0.0), DVec3::new(s, h, 0.0)]
    }

    /// A 1.0 by 1.1 m door with 2 mm round it has 5.65 mm of diagonal to spare. Its head sheared by 5 mm, the short diagonal
    /// loses 3.4 and it still swings; by 15 mm it loses 10.0 and pinches it with 4.4 kN, 1.75 kN to drag out by hand, until
    /// its edge is clear at 2.9°. The corners crumple at 10 kN.
    #[test]
    fn a_racked_frame_pinches_its_door() {
        let o = opening();
        assert!((o.room(racked(&o, 0.0)).value() - 5.652e-3).abs() < 2e-6, "{}", o.room(racked(&o, 0.0)));
        assert_eq!(o.drag(racked(&o, 0.005), Radians::new(0.0)), Newtons::new(0.0));
        let pinch = o.pinch(racked(&o, 0.015)).value();
        assert!((pinch - 4_410.0).abs() < 30.0, "{pinch} N");
        for (swung, held) in [(0.0, true), (0.049, true), (0.051, false)] {
            assert_eq!(o.drag(racked(&o, 0.015), Radians::new(swung)).value() > 0.0, held, "{swung}");
        }
        assert_eq!(o.pinch(racked(&o, 0.2)), Newtons::new(10e3));
    }

    /// 8 kN across a car's latch is inside its 9 and 8 with 6 kN along is past the ellipse; the safety catch lets go at 4.5.
    #[test]
    fn a_latch_lets_go_a_catch_at_a_time() {
        let mut latch = Latch::CAR;
        let kn = |x: f64| Newtons::new(1e3 * x);
        assert!(!latch.pull(kn(0.0), kn(8.0)) && !latch.pull(kn(10.0), kn(0.0)));
        assert!(latch.pull(kn(6.0), kn(8.0)));
        assert_eq!(latch.catch, Catch::Safety);
        assert!(!latch.pull(kn(0.0), kn(-4.4)) && latch.pull(kn(0.0), kn(-4.6)));
        assert_eq!(latch.catch, Catch::Open);
        assert!(!latch.pull(kn(50.0), kn(50.0)));
    }
}
