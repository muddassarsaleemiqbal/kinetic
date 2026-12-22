//! Stepping (§2.1, PER-02 (b)): when the ankles and the hips together cannot hold the capture point, one foot steps
//! to where it will be, and the other closes up beside it.
//!
//! - **Reacting.** The step is called the moment the capture point passes the soles' reach plus the hip's margin
//!   (`kn-person-balance`'s `Stance::hip_margin`), and the foot lifts after the reaction time (§341's 0.10 s). Till
//!   then both ankles keep their law, both hips hold the pelvis upright in the world, and the legs press the foot
//!   that will step with most of the weight, the anticipatory shift that moves the body over the stance foot before
//!   it stands alone. The foot that steps is the one on the side the capture point leans to, the right when it
//!   leans to neither.
//! - **The capture step.** The weight goes to the stance foot, its centre of pressure at its toe (the reduced
//!   model's) and, across the foot, holding the capture point over it; the free leg swings on its own gains. Its
//!   target is re-aimed every step at the capture point carried to touchdown about the stance toe,
//!   `ξ_end = p + (ξ − p) e^{ω (T − t)}` (Koolen et al. 2012) with §341's 0.20 s swing, landing a little short of it
//!   (the touchdown's collision takes the rest, `docs/decisions.md` §361), no longer than the longest step, and
//!   across the heading at the capture point but never nearer the stance foot than the feet stood, so the legs never
//!   cross. The swing is in three phases: the hip swings with the knee tucked, the knee reaches out over the target,
//!   and the foot comes down onto it once it would land there, carried on at its speed for the time it takes to come
//!   down, along a minimum-jerk path (`docs/decisions.md` §366), so the foot lands only where it should, never scuffs
//!   short under a hip that swings at its strength, and never drops at once and lifts the body off the stance foot. The leg is placed in the world from the hip (the pelvis's own tilt
//!   taken out), the hip turning the leg out as well as forward, and the aim leans against the foot's miss. The
//!   stance hip holds the pelvis upright in the world (§2.3's trunk held to the upright); the free foot is held level,
//!   as the feet stood before the step.
//! - **Shifting.** At touchdown the weight moves onto the new foot, its centre of pressure following §2.1's law about
//!   its own quiet-stance point, while the rear foot stays where it is and rolls onto its toes. The new stance knee,
//!   bent by the landing, comes back straight along a minimum-jerk path over 0.4 s rather than springing back and
//!   lifting the body off the foot. Once the capture point is at the quiet-stance point, the knee is back and the body
//!   neither rises nor sinks (or after 1 s), the rear foot lifts (`docs/decisions.md` §375).
//! - **A deep lean.** A step ahead out of a lean past about 13° is a long one, landed as a lunge ([`deep`], §583).
//! - **Closing.** The rear foot swings up beside the stance foot, as far across as the feet stood, the stance foot
//!   bringing the capture point toward it. When it lands the person stands again on both feet.

mod deep;
mod gait;
mod swing;

pub use gait::Landing;
pub(crate) use gait::{Gait, Phase, Rise, Swing, flat};
pub(crate) use swing::minimum_jerk;
