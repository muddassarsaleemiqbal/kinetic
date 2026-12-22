//! Wrap friction: a rope sliding over a rim it does not turn.
//!
//! A rope wrapped through an angle `θ` on a rim with friction `μ` holds while its tensions stay within the capstan
//! ratio, `T_tight ≤ T_slack e^{μθ}` (the Euler-Eytelwein belt-friction law; Beer and Johnston, *Vector Mechanics
//! for Engineers: Statics*, section 8.10). Past it the rope slips towards the tight side, and while it slips the
//! ratio holds at that bound.
//!
//! - **Holding,** the two spans are rows of their own: each holds to the rim as to a sheave that does not turn.
//! - **Slipping,** the solve ties them (`kn-constraint`, `block/tie.rs`): their impulses differ by the friction,
//!   `(e^{μθ} − 1)` times the slack side's impulse of the last substep, and only the rope's whole length between
//!   them is held. Each span's own condition is then left short by the rate the rope slides out of the slack span
//!   into the tight one, kept on the tight span; here, that much rope is moved between their free lengths.
//! - It holds again when that rate turns back: the rope has stopped sliding.
//! - A span both its rims slip towards is tied to the first rim only, and the second holds for that substep.

use crate::desc::Grip;
use crate::rope::Rope;

impl<B: Copy> Rope<B> {
    /// Each rim the rope slides on: its capstan ratio, whether it starts or stops slipping, and the rope that slid.
    pub(crate) fn slip(&mut self) {
        // The rims' slipping as the solve saw it: a span both its rims slipped towards was tied to the first only.
        let solved: Vec<i8> = self.nodes.iter().map(|n| n.slip).collect();
        for i in 1..self.nodes.len().saturating_sub(1) {
            let Some(Grip::Slides { friction }) = self.nodes.get(i).filter(|n| n.is_on()).map(|n| n.grip) else {
                continue;
            };
            // The span arriving on it, from the last rim before it the rope lies on (`leave.rs`).
            let Some(p) = self.arriving(i) else { continue };
            let (Some(before), Some(after)) = (self.segments.get(p).copied(), self.segments.get(i).copied()) else {
                continue;
            };
            let ratio = kn_math::det::exp(friction * self.wrap(i));
            let slip = self.nodes.get(i).map_or(0, |n| n.slip);
            let slip = if slip == 0 {
                let (t_in, t_out) = (before.tension(), after.tension());
                if t_out > ratio * t_in {
                    1
                } else if t_in > ratio * t_out {
                    -1
                } else {
                    0
                }
            } else if slip < 0 && solved.get(p).copied() == Some(1) {
                // Its tight span is the rim before's too, which the solve tied it to instead (`kn-constraint`,
                // `block/tie.rs`): this rim held for the substep, and the slide on that span is the other's.
                0
            } else {
                // The rope slid into the tight span at the rate its tied solve left; it slipped that far. Only a
                // rope in tension slides against friction: gone slack, it holds where it lies.
                let (slack, tight) = if slip > 0 { (p, i) } else { (i, p) };
                let slid = self.segments.get(tight).map_or(0.0, |s| s.slide * s.lambda_step);
                let pulled = self.segments.get(tight).is_some_and(|s| s.lambda > 0.0);
                // Slack on the one side and stretched on the other, it runs over the rim with nothing to hold it.
                let clear = |k: usize| self.segments.get(k).map_or(0.0, |s| s.free - s.span.length());
                let ran = kn_math::det::min(clear(slack), -clear(tight));
                let slid = if pulled { slid } else { ran };
                if slid > 0.0 && slid.is_finite() {
                    // The tight span gains exactly what the slack one gave up (not below its shortest).
                    let given = -self.give(slack, -slid);
                    self.give(tight, given);
                    slip
                } else {
                    0
                }
            };
            if let Some(n) = self.nodes.get_mut(i) {
                n.slip = slip;
                n.ratio = ratio;
            }
        }
    }
}
