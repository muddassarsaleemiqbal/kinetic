//! Bodies made of several parts, and what they are made of changing while the world runs (`person.md` §2.2,
//! `damage-wear-structure.md` §3, steps 2 and 3): a body collides as each of its parts at its own place
//! ([`kn_geom::Parts`]) and weighs as all of them ([`Assembly`]); a part cut off it leaves it the outline and the mass
//! of the rest, and becomes a body of its own that moves on as it moved.
//!
//! A body keeps its axes and its origin when it is reshaped, so everything that holds on to it by a point of its own (a
//! joint, a rope, a hand, a tyre's patch) still does, though its centre of mass moves off the origin. A body's own
//! mass is centred on its origin along its axes, so what lies off them rides its link beside a small share kept
//! there, exactly as a payload does (`payload.rs`): the link's frame is the whole's centre of mass and principal
//! axes, and nothing is approximated.

use kn_articulation::{JointPlace, JointPos, Load};
use kn_body::{Assembly, Place, steiner};
use kn_math::{DMat3, DVec3};
use kn_units::Kilograms;

use super::{BodyDesc, BodyId, BodyKind, JointId, World};
use crate::limits::BodyError;
use crate::{MassProperties, Pose};

/// The largest share of a body's mass kept at its origin where its centre of mass is elsewhere.
const KEPT: f64 = 1e-3;
/// How far off a body's origin its centre of mass counts as on it, m, and the products of inertia as none, by the
/// largest moment: rounding.
const CENTRED: f64 = 1e-12;

/// A piece of a body that comes away ([`World::split_body`]).
#[derive(Clone, Debug)]
pub struct Piece {
    /// Its parts, in the body's axes.
    pub made: Assembly,
    /// The body's joints that go with it.
    pub joints: Vec<JointId>,
}

impl World {
    /// Adds a body made of several parts: `like` gives its kind, its material (what its surface rubs as), where the
    /// frame the parts are given in stands and how that frame's origin moves; its shape and mass are the parts', not
    /// `like`'s. The body's own origin and axes are the parts' centre of mass and principal axes
    /// ([`Assembly::settled`]'s pose in the frame they are given in), which come back with it.
    ///
    /// # Errors
    ///
    /// Parts outside the real-world ranges ([`crate::limits::check_assembly`]).
    pub fn add_assembly(&mut self, made: &Assembly, like: &BodyDesc) -> Result<(BodyId, Pose), BodyError> {
        crate::limits::check_assembly(made)?;
        let sound = like.pose.position.is_finite() && like.pose.rotation.is_finite();
        if !(sound && like.velocity.is_finite() && like.angular_velocity.is_finite()) {
            return Err(BodyError::NotFinite);
        }
        let (own, frame) = made.settled();
        let mut desc = like.with_mass(own.properties());
        desc.shape = own.parts.around();
        desc.pose = like.pose.compose(&frame);
        desc.velocity = like.velocity + like.angular_velocity.cross(desc.pose.position - like.pose.position);
        Ok((self.put_new(&desc, Some(own.parts)), frame))
    }

    /// What `body` collides as, where it is made of several parts.
    #[must_use]
    pub fn parts(&self, body: BodyId) -> Option<&kn_geom::Parts> {
        self.bodies.get(self.at(body))?.parts.as_deref()
    }

    /// Makes `body` of `made`, given in its own axes: its outline and, for a moving body, its mass, centre of mass and
    /// inertia from now on. Its origin, axes, joints and motion stay (each of its points moves on as it moved), and it
    /// and whatever touched it wake. `false`, and nothing changes, for a removed body or parts outside the real-world
    /// ranges; that refusal is counted ([`World::refused`]).
    pub fn reshape(&mut self, body: BodyId, made: &Assembly) -> bool {
        let bi = self.at(body);
        let place = self.bodies.get(bi).map_or(Place::Removed, |b| b.place);
        if place == Place::Removed {
            return false;
        }
        if crate::limits::check_assembly(made).is_err() || !self.weigh(bi, made) {
            self.refused += 1;
            return false;
        }
        if let Some(b) = self.bodies.get_mut(bi) {
            b.set_parts(made.parts.clone());
        }
        self.contacts.stale(bi);
        self.wake_touching(bi);
        self.lone.resident = false;
        self.edits += 1;
        // Its bounds, and a sleeping neighbour's search, are kept until something is moved by hand.
        self.moves += 1;
        true
    }

    /// Gives body `bi` the mass of `made`, a share of it at its origin and the rest beside it. A static body has none.
    fn weigh(&mut self, bi: usize, made: &Assembly) -> bool {
        if !self.bodies.get(bi).is_some_and(|b| matches!(b.place, Place::Link { .. })) {
            return true;
        }
        let Some((own, rest)) = shares(made) else { return false };
        self.explode_of(bi);
        match rest {
            Some(rest) => self.shifted.insert(bi, rest),
            None => self.shifted.remove(&bi),
        };
        if !self.put_mass(bi, &own) {
            return false;
        }
        // It rides a link of its own from now, or no longer.
        self.explode_of(bi);
        true
    }

    /// Cuts `pieces` off `body`, leaving it `stays` (both in its own axes): each becomes a body of its own with the
    /// motion its parts had, in the body's group and layers, and takes the joints named with it, which keep their ids,
    /// drives and angles. Linear and angular momentum and energy are the body's before, to rounding, where the parts
    /// that stay and go are its own. External rows and ropes on the parts that go are their owners' to move. The new
    /// bodies, in order; `None`, and nothing changes, for a body that does not move or parts outside the real-world
    /// ranges.
    pub fn split_body(&mut self, body: BodyId, stays: &Assembly, pieces: &[Piece]) -> Option<Vec<BodyId>> {
        let bi = self.at(body);
        let sound = |m: &Assembly| crate::limits::check_assembly(m).is_ok() && shares(m).is_some();
        let (pose, (v, w)) = (self.pose(body)?, self.velocity(body)?);
        let entry = self.bodies.get(bi).filter(|b| matches!(b.place, Place::Link { .. }))?;
        if !sound(stays) || !pieces.iter().all(|p| sound(&p.made)) {
            self.refused += 1;
            return None;
        }
        let mut like = BodyDesc::dynamic(entry.shape, entry.material, pose);
        (like.kind, like.velocity, like.angular_velocity) = (BodyKind::Dynamic, v, w);
        let group = self.groups.get(bi).copied().unwrap_or(0);
        let layers = self.contact_layers(body);
        let mut new = Vec::with_capacity(pieces.len());
        for piece in pieces {
            let (id, frame) = self.add_assembly(&piece.made, &like).ok()?;
            self.set_group(id, group);
            self.set_contact_layers(id, layers);
            for &j in &piece.joints {
                self.rehang(self.joint_at(j), (bi, self.at(id)), &frame);
            }
            new.push(id);
        }
        self.reshape(body, stays);
        Some(new)
    }

    /// Takes joint `ji` off body `from` and puts it on body `to`, whose axes are `frame` in `from`'s, where it is: the
    /// same joint, at the same angle, with its drive. `false` for a broken joint, one not on `from`, or one that cannot be
    /// made there, which is left broken.
    fn rehang(&mut self, ji: usize, (from, to): (usize, usize), frame: &Pose) -> bool {
        let Some(old) = self.joints.get(ji).filter(|j| j.place != JointPlace::Broken).cloned() else { return false };
        if old.parent != from && old.child != from {
            return false;
        }
        let at = |w: &Self| match w.joints.get(ji).map(|j| j.place) {
            Some(JointPlace::Tree { tree, link }) => w.trees.get(tree).and_then(|t| t.links.get(link)).map(|l| l.q),
            _ => None,
        };
        let (q, bent, rubs) = (at(self), self.yielding.get(&ji).copied(), self.bearings.get(&ji).copied());
        let limits = self.ball_stops.get(&ji).map(super::swing::Stops::limits);
        self.break_joint(ji);
        let (back, mut desc) = (frame.inverse(), old.desc);
        let (mut parent, mut child) = (old.parent, old.child);
        if parent == from {
            parent = to;
            desc.anchor_parent = back.transform_point(desc.anchor_parent);
            desc.frame_parent = (back.rotation * desc.frame_parent).normalize();
        } else {
            child = to;
            desc.anchor_child = back.transform_point(desc.anchor_child);
            desc.frame_child = (back.rotation * desc.frame_child).normalize();
        }
        if self.rejoin(ji, (parent, child), &desc).is_err() {
            return false;
        }
        if let Some(j) = self.joints.get_mut(ji) {
            (j.drive, j.drive_damping) = (old.drive, old.drive_damping);
            self.lone.roster.forget();
        }
        if let Some(bent) = bent {
            self.yielding.insert(ji, bent);
        }
        if let Some(rubs) = rubs {
            self.bearings.insert(ji, rubs);
        }
        if let Some(limits) = limits {
            self.stop_ball(ji, limits);
        }
        // A hinge counts its turns: found again from its frames, it had lost the whole ones.
        if let (Some(JointPos::Angle(was)), Some(JointPlace::Tree { tree, link })) =
            (q, self.joints.get(ji).map(|j| j.place))
            && let Some(l) = self.trees.get_mut(tree).and_then(|t| t.links.get_mut(link))
            && let JointPos::Angle(now) = &mut l.q
        {
            let turn = 2.0 * core::f64::consts::PI;
            *now += turn * ((was - *now) / turn).round();
        }
        true
    }
}

/// `made`'s mass as a body's own, centred on its origin along its axes, and the rest of it beside that; no rest where it
/// all is. `None` for an inertia no solid has.
fn shares(made: &Assembly) -> Option<(MassProperties, Option<Load>)> {
    let (principal, _) = kn_math::symmetric_eigen(made.inertia);
    let (least, most, m, c) = (principal.min_element(), principal.max_element(), made.mass.value(), made.centre);
    if !(least > 0.0 && most.is_finite()) {
        return None;
    }
    let i = made.inertia;
    let askew = kn_math::det::max(i.x_axis.y.abs(), kn_math::det::max(i.x_axis.z.abs(), i.y_axis.z.abs()));
    if c.length() <= CENTRED && askew <= CENTRED * most {
        return Some((made.properties(), None));
    }
    // A share `s` of the mass and of the inertia along the axes at the origin leaves `(1 − s) m` at `c / (1 − s)`, with
    // what is left of the inertia about the origin. It stays a solid's while `s` is well under `I / (I + m |c|²)`.
    let s = kn_math::det::min(KEPT, 0.25 * least / (most + m * c.length_squared()));
    let kept = DVec3::new(i.x_axis.x, i.y_axis.y, i.z_axis.z) * s;
    let (rest, centre) = (m * (1.0 - s), c / (1.0 - s));
    let inertia = i + steiner(c) * m - steiner(centre) * rest - DMat3::from_diagonal(kept);
    let own = MassProperties {
        mass: Kilograms::new(m * s),
        inertia: kept.to_array().map(kn_units::KilogramMetersSquared::new),
        ..made.properties()
    };
    Some((own, Some(Load { mass: rest, centre, inertia })))
}
