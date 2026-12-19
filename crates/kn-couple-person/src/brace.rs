//! Bracing against a push (`person-motion-interaction.md` §3.3, PER-13 (b); `docs/decisions.md` §432).
//!
//! A person pushing a heavy body with the hands at height `h` takes the push's reaction `F` on the hands. Standing
//! still, the ground's push and the weight must turn the other way about the centre of pressure: `W (x − p) = F h`,
//! the centre of mass ahead of the centre of pressure by `F h / W`. So the standing law's equilibrium is moved that far
//! ahead, as an accelerating support's is (§342: its centre of pressure `ξ − shift`, its quiet-stance point `shift`
//! further on, its step called only past the soles' reach from the moved equilibrium), and the body leans into the
//! push. The ground takes the push through the boots' friction, at most `μ N`: past it the boots slide (§3.3).

use kn_math::{DVec3, det};
use kn_person_balance::lipm::{G, Stance};
use kn_physics::World;

use crate::hands::Press;
use crate::rig::Person;

/// The brace's low-pass corner, Hz (estimate, §432): slower than the arms, so the lean does not chase the push's
/// own jitter.
const BRACE: f64 = 2.0;
/// The most the equilibrium is moved ahead for a push, m (estimate, §432): a body leaning about 20°.
const MOST: f64 = 0.35;

impl Person {
    /// Leans into a push of up to `push` (N, both hands together) through `presses` (the hands' palms on what they
    /// push), at their height over the ground at `ground` (world height); moves the brace on by a step of the world.
    ///
    /// The standing law's equilibrium is moved `F h / W` ahead along `heading` for the push asked, low-passed, so the
    /// body leans before the hands push; each hand then pushes its half of what the lean the body has reached holds,
    /// `W (x − x_q) / h`, `x_q` the quiet-stance point, up to its half of `push`. A push that came at its own pace (asked
    /// over a second) outran the lean and tipped the body back off its toes. The hands' loads for the drives' static
    /// torques, left then right ([`crate::Posture::hands`]): each hand's push back on it, so the arms drive the palm in
    /// with it, and the press's cap (half of `push`) holds it there. Called with no push, the lean comes back.
    pub fn brace(
        &mut self,
        world: &World,
        heading: DVec3,
        presses: &[Option<Press>; 2],
        (ground, push): (f64, f64),
    ) -> [Option<(DVec3, DVec3)>; 2] {
        let stance = Stance::of(&self.layout);
        let weight = (stance.mass.value() + self.carried_mass()) * G;
        let (sum, count) = presses
            .iter()
            .flatten()
            .filter_map(|p| p.load(world))
            .fold((0.0, 0.0), |(sum, count), (at, _)| (sum + at.y - ground, count + 1.0));
        let height = if count > 0.0 { sum / count } else { 0.0 };
        let want = if height > 0.0 && weight > 0.0 { det::clamp(push * height / weight, 0.0, MOST) } else { 0.0 };
        let k = 1.0 - det::exp(-core::f64::consts::TAU * BRACE * world.settings().step.value());
        self.brace += (want - self.brace) * k;
        // What the lean reached holds: the centre of mass ahead of the quiet-stance point.
        let leaned = self.ankles(world).map_or(0.0, |mid| {
            let (c, _) = self.centre_of_mass(world);
            (c - mid).dot(heading) - stance.lead.value()
        });
        let each = if height > 0.0 { 0.5 * det::clamp(weight * leaned / height, 0.0, push) } else { 0.0 };
        presses.map(|p| p.and_then(|p| p.load(world)).map(|(at, _)| (at, -heading * each)))
    }
}
