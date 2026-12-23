//! Bulkheads that give way under a flood (`air-water-hydro.md` §6.2, item 2; Ruponen 2007 has them as a flooding's next openings).
//!
//! A bulkhead is plate on upright stiffeners welded in top and bottom. Each stiffener carries the water's push on the plate halfway to its neighbours, and as a beam fixed at both
//! ends it folds once the push would bend it, were its ends free to turn, by twice its fully plastic moment `σ_y Z` (the static theorem of plastic design; B. G. Neal, *The Plastic Methods of
//! Structural Analysis*, 1977). For a full head of water `h` on one side alone that is `ρ g s h³ / 9√3 = 2 σ_y Z`. It folds with the plate torn from its edges, and the two
//! rooms are one from then on.

use kn_math::{DQuat, DVec3};
use kn_units::{Meters, NewtonMeters, SquareMeters};

use crate::opening::{Opening, Room, SHARP};
use crate::transfer::Pocket;

/// The slices a stiffener's load is added up in.
const SLICES: u32 = 24;

/// A bulkhead between two rooms.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Bulkhead {
    /// The middle of its foot, and the way up it, of length one, the hull's body axes.
    pub foot: DVec3,
    /// See `foot`.
    pub up: DVec3,
    /// Its height, and its width.
    pub height: Meters,
    /// See `height`.
    pub width: Meters,
    /// How far apart its stiffeners stand.
    pub apart: Meters,
    /// Each one's fully plastic moment, with the plate along it, as much of it as rust has left.
    pub plastic: NewtonMeters,
    /// The compartments on its two sides.
    pub between: [usize; 2],
    /// Whether it has given way.
    #[serde(default)]
    pub gone: bool,
}

impl Bulkhead {
    /// How near its stiffeners are to folding, 1 when they do, between rooms of water up to `levels` under `pockets` of air, in water that weighs `weight` N/m³,
    /// the hull at `pose`.
    #[must_use]
    pub(crate) fn load(&self, sides: [(f64, Pocket); 2], weight: f64, (position, rotation): (DVec3, DQuat)) -> f64 {
        let (foot, up) = (position + rotation * self.foot, rotation * self.up);
        let tall = self.height.value();
        let slice = tall / f64::from(SLICES);
        let pushes = |y: f64| {
            let [a, b] = sides.map(|(level, air)| air.head.value() + (level - y).max(0.0));
            weight * (a - b) * self.apart.value()
        };
        // The moment along it as a beam whose ends turn freely, from the load on each slice.
        let loads: Vec<(f64, f64)> = (0..SLICES)
            .map(|n| (f64::from(n) + 0.5) * slice)
            .map(|at| (at, pushes((foot + up * at).y) * slice))
            .collect();
        let below = loads.iter().map(|(at, p)| p * (1.0 - at / tall)).sum::<f64>();
        let bends =
            |x: f64| below * x - loads.iter().filter(|(at, _)| *at < x).map(|(at, p)| p * (x - at)).sum::<f64>();
        let most = (1..SLICES).map(|n| bends(f64::from(n) * slice).abs()).fold(0.0, f64::max);
        most / (2.0 * self.plastic.value()).max(1e-9)
    }

    /// The way it leaves between its two rooms.
    pub(crate) fn torn(&self) -> Opening {
        let [a, b] = self.between;
        Opening {
            centre: self.foot + self.up * (0.5 * self.height.value()),
            area: SquareMeters::new(self.height.value() * self.width.value()),
            height: self.height,
            coefficient: SHARP,
            between: [Room::Compartment(a), Room::Compartment(b)],
            facing: None,
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_units::{CubicMeters, MetersPerSecondSquared, Seconds};

    use super::*;
    use crate::{Compartment, Flooding};

    /// Two rooms 2 m long, 2 m high and 4 m wide with a bulkhead between them that holds `plastic` N·m, the first of them full to `level`.
    fn rooms(plastic: f64, level: f64) -> Flooding {
        let room = |x: f64, level: f64| {
            let shell = kn_hydro::HydroMesh::block(DVec3::new(x, 0.0, -2.0), DVec3::new(x + 2.0, 2.0, 2.0));
            Compartment::new(shell, CubicMeters::new(8.0 * level))
        };
        let wall = Bulkhead {
            foot: DVec3::X * 2.0,
            up: DVec3::Y,
            height: Meters::new(2.0),
            width: Meters::new(4.0),
            apart: Meters::new(0.5),
            plastic: NewtonMeters::new(plastic),
            between: [0, 1],
            gone: false,
        };
        Flooding::new(vec![room(0.0, level), room(2.0, 0.0)], Vec::new()).walled(vec![wall])
    }

    /// Full to its top on one side it folds at `ρ g s h³ / 18√3` = 1,289 N·m, half full at a good deal less; and then the two rooms come level.
    #[test]
    fn a_full_head_folds_it_at_the_hand_figure() {
        let hand = 1025.0 * 9.81 * 0.5 * 8.0 / (18.0 * 3.0_f64.sqrt());
        assert!((hand / 1_290.0 - 1.0).abs() < 1e-3, "{hand}");
        let goes = |plastic: f64, level: f64| {
            let mut f = rooms(plastic, level);
            for _ in 0..60 * 20 {
                let pose = (DVec3::ZERO, DQuat::IDENTITY);
                let _ = f.step(pose, Meters::new(-5.0), Seconds::new(1.0 / 60.0), MetersPerSecondSquared::new(9.81));
            }
            (f.bulkheads()[0].gone, f.compartments().iter().map(|c| c.water().value()).collect::<Vec<_>>())
        };
        assert!(!goes(1.02 * hand, 2.0).0 && !goes(0.5 * hand, 1.0).0);
        let (gone, water) = goes(0.98 * hand, 2.0);
        assert!(gone && (water[0] - 8.0).abs() < 0.1 && (water[0] + water[1] - 16.0).abs() < 1e-9, "{water:?}");
    }
}
