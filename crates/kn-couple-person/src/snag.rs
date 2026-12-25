//! Loose clothing and a part that turns bare (`machines-drivetrain.md` §5.3: "the bare turning shaft hazardous to the
//! on-foot player").
//!
//! - **The catch.** A sleeve or a trouser leg hangs off its limb by [`LOOSE`]. Held against a turning part it is drawn
//!   round it, smooth or not, once the part has made a whole turn under it (Penn State Extension, "Power take-off (PTO)
//!   safety": a shaft wraps at half and at a quarter of 540 rpm too, sooner than the 0.5 s in which its wearer pulls
//!   back, which is 135 rpm's whole turn). One that stands still, as a guard on its own bearings held by its chain
//!   does, catches nothing; a guard that its bearings have seized turns with its shaft and catches as the bare shaft
//!   does.
//! - **The pull.** The caught cloth is a rope of the solver's from the limb to the part, wound on by the part's own
//!   turning (`kn_rope::Drum`), so what pulls the limb in is what turns the part, and the limb meets the part by
//!   contact.
//! - **The tear.** A hand's breadth of it carries 2 kN, twice what a 50 mm strip of 255 g/m² cotton and polyester
//!   workwear does along its warp (ISO 13934-1: 1,000 N; TenCate's sheet for Tecawork BG 1003). Then it is gone, and
//!   that limb is bare.

use kn_math::{DVec3, det};
use kn_person_body::Segment;
use kn_physics::{Anchor, BodyId, Drum, RopeDesc, RopeId, Sense, Shape, World};
use kn_units::{KilogramsPerMeter, Meters, Newtons, RadiansPerSecond, Seconds};

use crate::rig::Person;

/// How far a work sleeve hangs off an arm: 380 mm round against the arm's 270 (an estimate from sizes).
pub const LOOSE: Meters = Meters::new(0.035);
/// What the caught cloth carries, and its stretch at that (woven cotton and polyester, some 18 %).
pub const TEARS: Newtons = Newtons::new(2_000.0);
const STRETCH: f64 = 0.18;
/// The caught strip's mass, 255 g/m² a hand's breadth wide, and how thick it lies on the part, m.
const STRIP: (f64, f64) = (0.0255, 0.004);
/// The share of its spring's force that its threads' friction adds at a unit strain rate, s (an estimate).
const RUBS: Seconds = Seconds::new(0.02);
/// The limbs that wear loose cloth.
const WEARS: [Segment; 4] = [Segment::ForearmLeft, Segment::ForearmRight, Segment::ShankLeft, Segment::ShankRight];

/// A round part that turns: a shaft, or the guard over one.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Turning {
    /// Its body.
    pub body: BodyId,
    /// Its middle and its axis (a unit vector), in its body's frame.
    pub centre: DVec3,
    /// Its axis.
    pub axis: DVec3,
    /// Its radius.
    pub radius: Meters,
    /// Half its length.
    pub half: Meters,
}

/// One limb's cloth.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
struct Cloth {
    /// How far a part has turned under it while it lay on it, rad, and that part's number.
    under: (usize, f64),
    caught: Option<RopeId>,
    torn: bool,
}

/// A person's loose clothing.
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Clothes {
    limbs: [Cloth; 4],
    most: f64,
}

/// A limb by a part: how much air is between them, and where on the limb and on the part's axis they are nearest.
struct Near {
    gap: f64,
    limb: DVec3,
    axis: DVec3,
}

impl Turning {
    /// Its middle and axis in the world, and how fast it turns about it.
    fn now(&self, world: &World) -> Option<(DVec3, DVec3, f64)> {
        let (pose, (_, spin)) = (world.pose(self.body)?, world.velocity(self.body)?);
        let axis = pose.rotation * self.axis;
        Some((pose.transform_point(self.centre), axis, spin.dot(axis)))
    }

    /// How fast it turns.
    #[must_use]
    pub fn rate(&self, world: &World) -> RadiansPerSecond {
        RadiansPerSecond::new(self.now(world).map_or(0.0, |(_, _, rate)| rate))
    }
}

/// The nearest points of two straight pieces, each a middle and half its way from end to end (Ericson, *Real-Time
/// Collision Detection*, 2005, §5.1.9).
fn nearest((p, u): (DVec3, DVec3), (q, v): (DVec3, DVec3)) -> (DVec3, DVec3) {
    let r = p - q;
    let (a, e, b, c, f) = (u.dot(u), v.dot(v), u.dot(v), u.dot(r), v.dot(r));
    let over = |x: f64, y: f64| if y > 1e-12 { x / y } else { 0.0 };
    let s = over(b * f - c * e, a * e - b * b).clamp(-1.0, 1.0);
    let t = over(b * s + f, e).clamp(-1.0, 1.0);
    let s = over(b * t - c, a).clamp(-1.0, 1.0);
    (p + u * s, q + v * t)
}

impl Clothes {
    /// A step of `dt` before the world's own: what of `person`'s clothing lies on one of `parts` that turns under it is
    /// drawn round it, and what is caught tears once it is pulled past [`TEARS`]. Of two parts one inside the other,
    /// only the one that is reached counts.
    pub fn step(&mut self, world: &mut World, person: &Person, parts: &[Turning], dt: Seconds) {
        for (cloth, segment) in self.limbs.iter_mut().zip(WEARS) {
            if let Some(rope) = cloth.caught {
                // Gone with the part or the limb it held: nothing holds the cloth any more.
                let Some(pull) = world.rope_tension(rope, 0).map(Newtons::value) else {
                    cloth.caught = None;
                    continue;
                };
                self.most = det::max(self.most, pull);
                if pull > TEARS.value() {
                    world.part_rope(rope);
                    (cloth.caught, cloth.torn) = (None, true);
                }
                continue;
            }
            let Some(body) = person.body(segment).filter(|_| !cloth.torn) else { continue };
            let reached = parts.iter().enumerate().filter_map(|(k, p)| Some((k, p, by(world, person, segment, p)?)));
            let reached = reached.min_by(|a, b| a.2.gap.total_cmp(&b.2.gap));
            // Off it, whether out from it or past its end, the sleeve hangs free again: what lay on it counts no more.
            let Some((k, part, near, (_, axis, rate))) = reached
                .filter(|(.., near)| near.gap < LOOSE.value())
                .and_then(|(k, part, near)| Some((k, part, near, part.now(world)?)))
            else {
                cloth.under = (0, 0.0);
                continue;
            };
            let was = if cloth.under.0 == k { cloth.under.1 } else { 0.0 };
            cloth.under = (k, was + rate * dt.value());
            if cloth.under.1.abs() > core::f64::consts::TAU {
                cloth.caught = wind(world, (part, axis, rate), (body, near.limb), near.axis);
                cloth.under = (0, 0.0);
            }
        }
    }

    /// How many limbs' clothing is caught now, and how many have had theirs torn off.
    #[must_use]
    pub fn count(&self) -> [usize; 2] {
        let of = |is: fn(&Cloth) -> bool| self.limbs.iter().filter(|c| is(c)).count();
        [of(|c| c.caught.is_some()), of(|c| c.torn)]
    }

    /// The hardest any of it has been pulled.
    #[must_use]
    pub const fn most(&self) -> Newtons {
        Newtons::new(self.most)
    }

    /// The strips that are caught.
    pub fn strips(&self) -> impl Iterator<Item = RopeId> + '_ {
        self.limbs.iter().filter_map(|c| c.caught)
    }
}

/// How near `segment` of `person` is to `part`; none past its ends.
fn by(world: &World, person: &Person, segment: Segment, part: &Turning) -> Option<Near> {
    let pose = world.pose(person.body(segment)?)?;
    let Shape::Capsule { half_length, radius } = person.layout().segment(segment)?.shape else { return None };
    let (centre, axis, _) = part.now(world)?;
    let limb = (pose.position, pose.rotation * DVec3::X * half_length.value());
    let (limb, on) = nearest(limb, (centre, axis * part.half.value()));
    let apart = limb - on;
    // Beside it and not off its end.
    (apart.dot(axis).abs() < radius.value()).then_some(())?;
    Some(Near { gap: apart.length() - radius.value() - part.radius.value(), limb, axis: on })
}

/// A strip of cloth from the world point `limb` of `body` to `part` at `on` its axis, a turn of it wound on, so that
/// the part's turning at `rate` winds on the rest.
fn wind(
    world: &mut World,
    (part, axis, rate): (&Turning, DVec3, f64),
    (body, limb): (BodyId, DVec3),
    on: DVec3,
) -> Option<RopeId> {
    let (shaft, held) = (world.pose(part.body)?.inverse(), world.pose(body)?.inverse());
    let radius = part.radius.value() + 0.5 * STRIP.1;
    let drum = Drum {
        centre: shaft.transform_point(on),
        axis: shaft.rotation * axis,
        radius: Meters::new(radius),
        width: Meters::new(0.1),
        spooled: Meters::new(core::f64::consts::TAU * radius),
        // It leaves the part against the way that turns, so that the turning takes it in.
        sense: if rate > 0.0 { Sense::Negative } else { Sense::Positive },
    };
    let desc = RopeDesc {
        start: (part.body, Anchor::Drum(drum)),
        sheaves: Vec::new(),
        end: (body, held.transform_point(limb)),
        diameter: Meters::new(STRIP.1),
        mass: KilogramsPerMeter::new(STRIP.0),
        stiffness: TEARS / STRETCH,
        retardation: RUBS,
        tension: Newtons::new(0.0),
    };
    world.add_rope(&desc).ok()
}

#[cfg(test)]
mod tests {
    use kn_math::{DQuat, DVec3};
    use kn_person_body::Segment;
    use kn_physics::{BodyDesc, Material, Pose, Shape, World};
    use kn_units::{Meters, Seconds};

    use super::{Clothes, Turning, nearest};
    use crate::rig::Person;
    use crate::tests::standing_on;

    const DT: Seconds = Seconds::new(0.01);

    /// Someone whose left sleeve a shaft lies by for three steps, three quarters of a turn in each, off its end in the second
    /// where it `slips`; with the shaft.
    fn worn(slips: bool) -> (World, Person, Clothes, Turning) {
        let (mut world, person) = standing_on(DVec3::Y);
        let arm = world.pose(person.body(Segment::ForearmLeft).unwrap()).unwrap().position;
        let (radius, half) = (Meters::new(0.02), Meters::new(0.3));
        let shape = Shape::Capsule { half_length: half, radius };
        let across = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
        let beside = Pose::new(arm + DVec3::X * 0.08, across);
        let off = Pose::new(beside.position + DVec3::Z, across);
        let body = world.add_body(&BodyDesc::dynamic(shape, Material::STEEL, beside)).unwrap();
        let part = Turning { body, centre: DVec3::ZERO, axis: DVec3::X, radius, half };
        let mut clothes = Clothes::default();
        let spin = DVec3::Z * (1.5 * core::f64::consts::PI / DT.value());
        for at in [beside, if slips { off } else { beside }, beside] {
            world.teleport(body, at, DVec3::ZERO, spin).unwrap();
            clothes.step(&mut world, &person, &[part], DT);
        }
        (world, person, clothes, part)
    }

    /// A sleeve that lies on a shaft for three quarters of a turn, slips off its end and comes back for as much is not
    /// drawn round it, as one that lies there for the turn and a half together is.
    #[test]
    fn a_sleeve_that_slips_off_a_shafts_end_starts_again() {
        let caught = |slips| worn(slips).2.count()[0];
        assert_eq!((caught(true), caught(false)), (0, 1));
    }

    /// The shaft gone, its cloth is held by nothing, whole, and to be caught again.
    #[test]
    fn a_sleeve_is_free_once_its_shaft_is_gone() {
        let (mut world, person, mut clothes, part) = worn(false);
        assert!(world.remove_body(part.body));
        clothes.step(&mut world, &person, &[], DT);
        assert_eq!((clothes.count(), clothes.strips().count()), ([0, 0], 0));
    }

    /// Two bars crossing 0.3 m apart are nearest where they cross; one whose end stops short, at its end.
    #[test]
    fn two_bars_are_nearest_where_they_cross() {
        let shaft = (DVec3::ZERO, DVec3::Z);
        let (a, b) = nearest((DVec3::new(0.1, 0.3, 0.2), DVec3::X * 0.5), shaft);
        assert!((a - DVec3::new(0.0, 0.3, 0.2)).length() < 1e-12 && (b - DVec3::Z * 0.2).length() < 1e-12);
        let (a, _) = nearest((DVec3::new(0.7, 0.3, 0.2), DVec3::X * 0.5), shaft);
        assert!((a - DVec3::new(0.2, 0.3, 0.2)).length() < 1e-12, "{a}");
    }
}
