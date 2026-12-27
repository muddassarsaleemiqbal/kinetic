//! How finely a machine is stepped by how it moves (decision §1670): in four steps a frame while anything in it speeds
//! up, slows or rocks, and in one while it stands, travels or turns evenly, wherever the player is.

/// The most any point of a machine at ease speeds up by, m/s². Over a frame's step at this the point stands within
/// 0.05 mm of where four steps leave it, 1/2·a·h², and what rocks no harder than this twice a second goes 2 mm.
pub const QUIET: f64 = 0.3;
/// How many frames in a row it has been quiet before it is stepped once a frame: a quarter of a second, half the swing
/// of anything that rocks twice a second, so that a swing's turning point is not taken for rest.
pub const FRAMES: u32 = 15;
/// The 240 Hz ticks a frame holds, one step of a machine at ease.
pub const FRAME: u32 = 4;

/// Whether one machine is at ease.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Ease {
    /// The frames in a row it has been quiet, up to [`FRAMES`].
    quiet: u32,
}

impl Ease {
    /// A machine not yet known to be quiet.
    #[must_use]
    pub const fn new() -> Self {
        Self { quiet: 0 }
    }

    /// How many ticks each step of the frame about to run takes, any point of the machine having sped up by no more
    /// than `fastest` m/s² over the last frame. What cannot be told counts as motion.
    pub fn ticks(&mut self, fastest: f64) -> u32 {
        self.quiet = if fastest <= QUIET { (self.quiet + 1).min(FRAMES) } else { 0 };
        if self.quiet >= FRAMES { FRAME } else { 1 }
    }

    /// Something is about to move it: a control thrown, a part broken off, a blow. It is stepped on every tick again.
    pub const fn rouse(&mut self) {
        self.quiet = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_is_stepped_once_a_frame_only_after_a_quarter_of_a_second_of_quiet() {
        let mut ease = Ease::default();
        for _ in 1..FRAMES {
            assert_eq!(ease.ticks(0.1), 1);
        }
        assert_eq!(ease.ticks(0.1), FRAME);
        assert_eq!(ease.ticks(QUIET), FRAME);
        assert_eq!(ease.ticks(0.31), 1, "moving, it is stepped on every tick at once");
        assert_eq!(ease.ticks(0.0), 1);
    }

    #[test]
    fn a_blow_and_a_speed_that_cannot_be_told_both_rouse_it() {
        let quiet = Ease { quiet: FRAMES };
        let (mut struck, mut lost) = (quiet, quiet);
        struck.rouse();
        assert_eq!(struck.ticks(0.0), 1);
        assert_eq!(lost.ticks(f64::NAN), 1);
    }
}
