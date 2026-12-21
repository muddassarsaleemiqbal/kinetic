//! The budget most designs give a scene (`terrain.md` §7.2, `air-water.md` §5.2, `damage-wear.md` §5.2,
//! `weather.md` §5.2): an average and a worst frame at ×1, an average at ×2, ×4 and ×8, and a limit on the ×8 run's
//! average over the ×1 run's.

use crate::report::Line;

/// One scene's budget, ms a frame (the ratio a pure number).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shape {
    /// The average frame at ×1.
    pub average: f64,
    /// The worst frame at ×1.
    pub worst: f64,
    /// The average frame at ×2, ×4 and ×8.
    pub scaled: [f64; 3],
    /// The ×8 average over the ×1 average.
    pub ratio: f64,
}

impl Shape {
    /// The average's limit at a scale: the design's at 1, 2, 4 and 8, none at any other.
    #[must_use]
    pub fn average_at(&self, scale: u32) -> Option<f64> {
        match scale {
            1 => Some(self.average),
            2 => Some(self.scaled[0]),
            4 => Some(self.scaled[1]),
            8 => Some(self.scaled[2]),
            _ => None,
        }
    }

    /// The budget lines of a run's own share, `what` (`terrain`, `damage`, ...): its average at every scale the design
    /// sets one, and its worst at ×1.
    #[must_use]
    pub fn lines(&self, what: &str, scale: u32, average: f64, worst: f64) -> Vec<Line> {
        let worst_limit = (scale == 1).then_some(self.worst);
        vec![
            Line::time(&format!("{what} average"), average, self.average_at(scale)),
            Line::time(&format!("{what} worst"), worst, worst_limit),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_worst_frame_is_held_to_its_limit_only_at_x1() {
        let b = Shape { average: 1.0, worst: 2.0, scaled: [2.1, 4.3, 9.0], ratio: 9.0 };
        assert_eq!(b.average_at(4), Some(4.3));
        assert_eq!(b.average_at(3), None);
        let at1 = b.lines("t", 1, 0.5, 3.0);
        assert!(at1[0].pass() && !at1[1].pass());
        let at8 = b.lines("t", 8, 9.5, 30.0);
        assert!(!at8[0].pass() && at8[1].pass());
    }
}
