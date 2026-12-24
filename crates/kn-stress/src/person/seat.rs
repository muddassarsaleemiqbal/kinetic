//! A driver's seat on a spring (`person-motion-interaction.md` §3.1, step 3: "the seat's real suspension visibly sags
//! under the operator"): its pan and back ride on one slider over a foot bolted to the cab, on a spring, a damper and a
//! rubber buffer at either end of its travel, and a dial sets the spring to the operator's weight, as on a tractor's or
//! a truck's.
//!
//! What it is for is the field: the ground shakes a tractor at 2 to 4 Hz (ISO 7096 tests such machines' seats with their spectra), where a spine likes it least, and a seat that swings at 1.3 Hz passes on some
//! two fifths of that. Set for someone much lighter it stands on its lower buffer and passes on everything.

use kn_math::{DQuat, DVec3};
use kn_person::balance::lipm::G;
use kn_physics::{BodyDesc, BodyId, Drive, JointDesc, JointId, JointKind, JointMotion, Material, Pose, Shape, World};
use kn_units::{Kilograms, Meters, NewtonSecondsPerMeter, Newtons};

use super::cab::solid;
use super::walker::SiteError;

/// How often it swings with the operator it is set for, 1/s, and its damping, of critical: a mechanical suspension
/// seat's (estimates from makers' sheets).
const SWINGS: (f64, f64) = (1.3, 0.3);
/// Its travel each way, m; where its buffers begin, m, and their stiffness, N/m, and damping, N·s/m (rubber,
/// estimates).
const TRAVEL: f64 = 0.060;
const BUFFER: (f64, f64, f64) = (0.045, 1.2e5, 1.5e3);
/// What of it rides, kg: its pan, its back and the upper half of its housing.
const RIDES: f64 = 22.0;
/// The foot and the skirt over it, m, and what each weighs, kg.
const FOOT: DVec3 = DVec3::new(0.30, 0.14, 0.34);
const SKIRT: DVec3 = DVec3::new(0.36, 0.15, 0.40);
const HOUSING: (f64, f64) = (8.0, 2.0);

/// The suspension under a seat.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Suspension {
    slider: JointId,
    /// Its spring's stiffness, N/m, its damping, N·s/m, and the force it is wound up to, N.
    spring: [f64; 3],
}

impl Suspension {
    /// Puts `pan` on a spring over the floor at `floor`, on `cab`, its dial set to an operator of `dial`. The pan's
    /// underside is `under` over the floor.
    ///
    /// # Errors
    ///
    /// A body or a joint the world refuses.
    pub fn new(
        world: &mut World,
        (cab, pan): (BodyId, BodyId),
        (floor, under): (DVec3, f64),
        dial: Kilograms,
    ) -> Result<Self, SiteError> {
        let mut fixed = |to: BodyId, size: DVec3, y: f64, weighs: f64| -> Result<BodyId, SiteError> {
            let at = Pose::at(floor + DVec3::Y * y);
            let desc = BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, at).with_mass(solid(weighs, size));
            let body = world.add_body(&desc).map_err(|_| SiteError)?;
            let from = world.pose(to).ok_or(SiteError)?.inverse().compose(&at);
            let mut joint = JointDesc::new(JointKind::Fixed, from.position, DVec3::ZERO, DVec3::X);
            (joint.frame_parent, joint.frame_child) = (from.rotation, DQuat::IDENTITY);
            world.add_joint(to, body, &joint).map_err(|_| SiteError)?;
            Ok(body)
        };
        let foot = fixed(cab, FOOT, 0.5 * FOOT.y, HOUSING.0)?;
        let skirt = fixed(pan, SKIRT, under - 0.5 * SKIRT.y, HOUSING.1)?;
        world.ignore_contacts(foot, skirt);
        let from = world.pose(cab).ok_or(SiteError)?.inverse().compose(&world.pose(pan).ok_or(SiteError)?);
        let limits = Some([Meters::new(-TRAVEL), Meters::new(TRAVEL)]);
        let mut slides = JointDesc::new(JointKind::Slider { limits }, from.position, DVec3::ZERO, DVec3::Y);
        // The pan leans back on it.
        slides.frame_child = (from.rotation.inverse() * slides.frame_parent).normalize();
        let slider = world.add_joint(cab, pan, &slides).map_err(|_| SiteError)?;
        let rides = RIDES + dial.value();
        let turns = core::f64::consts::TAU * SWINGS.0;
        let weight = rides * G;
        let spring = [rides * turns * turns, 2.0 * SWINGS.1 * rides * turns, weight];
        Ok(Self { slider, spring })
    }

    /// Its spring, its damper and its buffers for the next step.
    pub fn drive(&self, world: &mut World) {
        let up = self.stands(world);
        let [stiff, damps, wound] = self.spring;
        let (from, hard, slow) = BUFFER;
        let into = (up.abs() - from).max(0.0) * up.signum();
        let force = Newtons::new(wound - stiff * up - hard * into);
        let damping = NewtonSecondsPerMeter::new(if into == 0.0 { damps } else { damps + slow });
        world.set_joint_drive(self.slider, Drive::Force { force, damping });
    }

    /// How far it stands over the middle of its travel, m.
    #[must_use]
    pub fn stands(&self, world: &World) -> f64 {
        match world.joint_motion(self.slider) {
            Some(JointMotion::Sliding { travel, .. }) => travel.value(),
            _ => 0.0,
        }
    }
}

#[cfg(test)]
mod tests {
    use kn_math::DVec3;
    use kn_physics::{Settings, World};
    use kn_units::{Kilograms, Seconds};

    use super::SWINGS;
    use crate::person::cab::Cab;
    use crate::person::deck::{FIELD, Motion};

    /// The field on one operator's spine for 30 s: the RMS of their acceleration up and down, m/s², and how far the
    /// seat stands over the middle of its travel at the lowest and the highest, m.
    fn ride(dial: Option<f64>) -> (f64, [f64; 2]) {
        let mut world = World::new(Settings { step: Seconds::new(crate::DT_COUPLED), ..Settings::default() });
        let mut cab = Cab::driven(&mut world, DVec3::ZERO, 7, (Motion::Field, true, dial.map(Kilograms::new))).unwrap();
        let (mut sum, mut stands) = (0.0, [f64::MAX, f64::MIN]);
        for step in 0..240 * 35_u64 {
            cab.control(&mut world, crate::time_of(step, crate::DT_COUPLED), step);
            world.step();
            let a = cab.seat_acceleration(&world).y;
            if step >= 240 * 5 {
                sum += a * a;
                let at = cab.sags(&world).unwrap_or(0.0);
                stands = [stands[0].min(at), stands[1].max(at)];
            }
        }
        ((sum / (240.0 * 30.0)).sqrt(), stands)
    }

    /// The field's five sines add up to 1.58 m/s². Bolted down, the seat passes on all of it. On its spring each comes
    /// through by `√((1 + (2ζr)²) / ((1 − r²)² + (2ζr)²))`, `r` its rate over the seat's 1.3 Hz: together 0.77, just
    /// under half. Set for a child of 35 kg under a man of 80 it stands down on its buffer, and is worse than no spring
    /// at all.
    #[test]
    fn a_sprung_seat_halves_what_the_field_does_to_a_spine() {
        let field: f64 = FIELD.iter().map(|(_, a)| 0.5 * a * a).sum::<f64>().sqrt();
        let through = FIELD.iter().map(|&(f, a)| {
            let (r, z) = (f / SWINGS.0, 2.0 * SWINGS.1 * f / SWINGS.0);
            0.5 * a * a * (1.0 + z * z) / ((1.0 - r * r).powi(2) + z * z)
        });
        let hand = through.sum::<f64>().sqrt();
        let [(bolted, _), (sprung, stands), (light, down)] = [None, Some(80.0), Some(35.0)].map(ride);
        println!(
            "{field:.3} in, {bolted:.3} bolted; {sprung:.3} on its spring ({hand:.3} by hand) {stands:.3?}; {light:.3} set light {down:.3?}"
        );
        assert!((bolted / field - 1.0).abs() < 0.03, "{bolted} of {field}");
        assert!((sprung / hand - 1.0).abs() < 0.05 && stands[0] > -0.045, "{sprung} of {hand}, {stands:?}");
        assert!(light > sprung * 1.5 && down[0] < -0.045, "{light} {down:?}");
    }
}
