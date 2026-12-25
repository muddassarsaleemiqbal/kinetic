//! A drum's spooled rope: how many layers it lies in and the radius at which it leaves.
//!
//! A drum winds its rope in layers, each across the drum's width, turn beside turn. A layer of turns `d` wide sits
//! in the grooves between the turns below it, its centreline `d √3 / 2` above theirs: equal circles packed close,
//! each resting on two below it, centres at the corners of an equilateral triangle of side `d`. The parallel-grooved
//! drums of multi-layer winches are made to lay the rope that way (Feyrer, *Wire Ropes*, 2nd ed., 2015, on drums).
//! So the drum's effective radius, and the rope it pays out a turn, grow by that step a layer: a hook hoisted at a
//! steady drum speed rises faster as the drum fills.

/// A drum's rope: its root radius, the drum's width, the rope's diameter (m) and the length wound on it now.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Spool {
    /// The rope's centreline radius in the first layer: the drum's barrel plus half the rope.
    pub root: f64,
    /// The drum's width between its flanges.
    pub width: f64,
    /// The rope's diameter.
    pub diameter: f64,
    /// The rope wound on it.
    pub length: f64,
}

/// The most layers counted: past this the drum is overfull and stays at the last radius.
const MAX_LAYERS: u32 = 64;

/// What a width may fall short of a whole turn by and still hold it, turns: rounding, `0.344 / 0.008` = 42.999….
const ROUNDS: f64 = 1e-9;

impl Spool {
    /// The rope's centreline radius where it leaves the drum: that of the layer holding its last turn.
    #[must_use]
    pub fn radius(&self) -> f64 {
        let step = self.diameter * kn_math::det::sqrt(3.0) / 2.0;
        let turns = kn_math::det::max(1.0, (self.width / self.diameter + ROUNDS).floor());
        let mut left = self.length;
        let mut layer = 0_u32;
        loop {
            let r = self.root + step * f64::from(layer);
            let holds = turns * core::f64::consts::TAU * r;
            if left <= holds || layer >= MAX_LAYERS {
                return r;
            }
            left -= holds;
            layer += 1;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Spool;

    /// A 0.8 m drum of 0.35 m barrel holds 20 turns of a 40 mm rope a layer: 20 × 2π × 0.37 = 46.5 m in the first
    /// layer, the second 34.6 mm higher.
    #[test]
    fn a_drum_fills_layer_by_layer() {
        let mut s = Spool { root: 0.37, width: 0.8, diameter: 0.04, length: 40.0 };
        assert!((s.radius() - 0.37).abs() < 1e-15);
        s.length = 50.0;
        let second = 0.37 + 0.04 * 3.0_f64.sqrt() / 2.0;
        assert!((s.radius() - second).abs() < 1e-15);
        let first = 20.0 * core::f64::consts::TAU * 0.37;
        s.length = first + 20.0 * core::f64::consts::TAU * second + 1.0;
        assert!((s.radius() - (second + 0.04 * 3.0_f64.sqrt() / 2.0)).abs() < 1e-12);
    }

    /// A drum 344 mm wide holds 43 turns of an 8 mm rope, though `0.344 / 0.008` falls short of 43 in doubles; one a
    /// tenth of a turn narrower holds 42.
    #[test]
    fn a_drum_of_whole_turns_holds_them_all() {
        let radius = |width: f64, turns: f64| {
            let length = turns * core::f64::consts::TAU * 0.2;
            Spool { root: 0.2, width, diameter: 0.008, length }.radius()
        };
        assert!(0.344_f64 / 0.008 < 43.0);
        assert!(radius(0.344, 42.9) < 0.2 + 1e-12 && radius(0.344, 43.1) > 0.206);
        assert!(radius(0.3432, 41.9) < 0.2 + 1e-12 && radius(0.3432, 42.1) > 0.206);
    }
}
