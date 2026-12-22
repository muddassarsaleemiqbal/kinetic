//! A freight bogie's springs over an axle box: the Y25's (UIC 510-1's standard bogie; EN 16235:2013 for its data).
//!
//! Two nests of coils stand between each axle box and the bogie's frame. The outer coils carry the empty wagon; the inner
//! ones, shorter, are only met once it is loaded, so an empty wagon rides softly and a full one does not sit on its stops.
//!
//! No oil damps it. One nest hangs its load on a link leaning at `β` (Lenoir's), and what the link leans on is a plunger
//! that the load itself presses sideways against the axle box, with `P/2 tan β`. The box rubs on it and on its horn
//! opposite: friction of `μ P tan β` for a box carrying `P`, up and down and across alike, so that a full wagon is damped as an empty one is.
//!
//! The rates are those Dusza's model of a freight car takes for each box, empty and loaded ("Freight car model with Y25
//! bogies stability analysis", *Rail Vehicles / Pojazdy Szynowe* 3-4, 2023, appendix).

use kn_units::{Meters, Newtons, NewtonsPerMeter};

use crate::Push;

/// The springs and the rubbing faces over one axle box.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AxleBox {
    /// The outer coils' rate, and the rate with the inner coils beside them.
    pub empty: NewtonsPerMeter,
    /// See [`AxleBox::empty`].
    pub laden: NewtonsPerMeter,
    /// How far the outer coils are pressed when the inner ones are met.
    pub meets: Meters,
    /// The coils' sideways rate, empty and laden.
    pub sideways: [NewtonsPerMeter; 2],
    /// The rate the horn and its plunger hold the box at fore and aft.
    pub along: NewtonsPerMeter,
    /// Its link's lean from upright, as its tangent, and its rubbing faces' friction.
    pub lean: f64,
    /// See [`AxleBox::lean`].
    pub mu: f64,
    /// How far the box may go across before its horn stops it, and the horn's rate.
    pub play: Meters,
    /// See [`AxleBox::play`].
    pub horn: NewtonsPerMeter,
    /// How far the coils are pressed at their solid.
    pub solid: Meters,
}

/// A coil on its solid, over its own rate: an estimate, stiff enough to stop it.
const BOUND: f64 = 20.0;

impl AxleBox {
    /// The Y25's. Rates empty and laden from Dusza (2023): 1,017 and 2,280 kN/m up, 3,890 and 5,560 across, 12,000 along. Its links
    /// lean 30° from upright (a multibody model of 2021 from the Politecnico di Torino). Estimates: friction of 0.3 on its
    /// manganese steel, 10 mm of play across, inner coils met at 30 kN a box, and solid at 90 mm.
    pub const Y25: Self = Self {
        empty: NewtonsPerMeter::new(1.017e6),
        laden: NewtonsPerMeter::new(2.280e6),
        meets: Meters::new(0.030),
        sideways: [NewtonsPerMeter::new(3.89e6), NewtonsPerMeter::new(5.56e6)],
        along: NewtonsPerMeter::new(1.2e7),
        lean: 0.577_350_269_189_625_8,
        mu: 0.3,
        play: Meters::new(0.010),
        horn: NewtonsPerMeter::new(5.0e7),
        solid: Meters::new(0.090),
    };

    /// The springs' push pressed by `pressed` from free.
    #[must_use]
    pub fn up(&self, pressed: Meters) -> Push {
        let x = pressed.value();
        if x.is_nan() || x <= 0.0 {
            return Push::default();
        }
        let (soft, stiff) = (self.empty.value(), self.laden.value());
        let (inner, bound) = ((x - self.meets.value()).max(0.0), (x - self.solid.value()).max(0.0));
        let rate = if inner > 0.0 { stiff } else { soft };
        let stiffness = if bound > 0.0 { rate * (1.0 + BOUND) } else { rate };
        Push { force: soft * x + (stiff - soft) * inner + stiff * BOUND * bound, stiffness, damping: 0.0 }
    }

    /// How far the springs are pressed under `load`.
    #[must_use]
    pub fn pressed(&self, load: Newtons) -> Meters {
        let (soft, stiff, meets) = (self.empty.value(), self.laden.value(), self.meets.value());
        let over = load.value() - soft * meets;
        Meters::new(if over > 0.0 { meets + over / stiff } else { load.value().max(0.0) / soft })
    }

    /// The coils' and the horn's push back on a box `out` across from its middle, with the springs pressed by
    /// `pressed`: positive back along the way it is out.
    #[must_use]
    pub fn across(&self, out: Meters, pressed: Meters) -> Push {
        let [soft, stiff] = self.sideways.map(NewtonsPerMeter::value);
        let rate = if pressed > self.meets { stiff } else { soft };
        let (x, play) = (out.value(), self.play.value());
        let past = x.abs() - play;
        let horn = if past > 0.0 { self.horn.value() } else { 0.0 };
        Push { force: rate * x + horn * past.max(0.0) * libm::copysign(1.0, x), stiffness: rate + horn, damping: 0.0 }
    }

    /// The most its faces rub with, the springs carrying `load`: `μ P tan β`.
    #[must_use]
    pub fn rubs(&self, load: Newtons) -> Newtons {
        load.max(Newtons::new(0.0)) * (self.mu * self.lean)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const Y25: AxleBox = AxleBox::Y25;

    /// An empty wagon's box carries 19 kN on its outer coils alone, 19 mm down; a full one's 102 kN on both: 30.5 kN and then
    /// 72 kN more at 2.28 MN/m, 61 mm. The push at that is the load again, and its rubbing faces hold 0.17 of either.
    #[test]
    fn a_full_wagon_meets_its_inner_springs() {
        for (load, hand, rate) in [(19.0e3, 0.018_68, 1.017e6), (102.0e3, 0.061_36, 2.28e6)] {
            let x = Y25.pressed(Newtons::new(load));
            assert!((x.value() - hand).abs() < 1e-5, "{x:?}");
            let push = Y25.up(x);
            assert!((push.force - load).abs() < 1.0 && (push.stiffness - rate).abs() < 1.0, "{push:?}");
            assert!((Y25.rubs(Newtons::new(load)).value() / load - 0.1732).abs() < 1e-4);
        }
        assert_eq!(Y25.up(Meters::new(-0.01)), Push::default());
    }

    /// Across it leans on its coils, 39 kN at 10 mm empty; 2 mm past its play its horn adds 100 kN.
    #[test]
    fn past_its_play_the_horn_holds_it() {
        let empty = Meters::new(0.02);
        assert!((Y25.across(Meters::new(0.010), empty).force - 38.9e3).abs() < 1.0);
        let stopped = Y25.across(Meters::new(-0.012), empty);
        assert!((stopped.force + 0.012 * 3.89e6 + 100e3).abs() < 1.0 && stopped.stiffness > 5e7, "{stopped:?}");
    }
}
