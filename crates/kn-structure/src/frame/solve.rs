//! A frame's members' loads: the loads and the inertial loads of the rigid motion they give put at the nodes, the
//! stiffness solved for the displacements, and each beam's load read from its ends' motion.

use kn_math::DVec3;

use super::{Element, Frame, Load, Relief, first, own_inertia};
use crate::JointLoad;

/// Cases solved together ([`Frame::member_loads_many`]): eight sides make a 64-byte line of each unknown's values.
pub(super) const WIDTH: usize = 8;

/// Scratch for [`Frame::member_loads`] and [`Frame::member_loads_many`], reused between calls so solves allocate
/// nothing once warm.
#[derive(Clone, Debug, Default)]
pub struct Scratch {
    pub(super) one: (Vec<[f64; 1]>, Vec<[f64; 1]>),
    pub(super) wide: (Vec<[f64; WIDTH]>, Vec<[f64; WIDTH]>),
}

impl Frame {
    /// Each beam's load at its middle, in its own frame (x along it), from `loads` applied at the nodes while the
    /// frame turns at `omega` under gravity `g`, every vector in the group's frame; and the rigid acceleration they
    /// give (see the module documentation).
    pub fn member_loads(
        &self,
        loads: &[Load],
        (omega, g): (DVec3, DVec3),
        scratch: &mut Scratch,
    ) -> (Vec<JointLoad>, Relief) {
        self.member_loads_many(&[(loads, omega, g)], scratch).pop().unwrap_or_default()
    }

    /// [`Frame::member_loads`] for several cases, each `(loads, omega, g)`: the same answers bit for bit, but solved
    /// eight at a time ([`kn_sparse::Lu::solve_block`]), the factors read once for the eight, so bodies that share a
    /// frame cost far less together than one by one.
    pub fn member_loads_many(
        &self,
        cases: &[(&[Load], DVec3, DVec3)],
        scratch: &mut Scratch,
    ) -> Vec<(Vec<JointLoad>, Relief)> {
        let mut out = Vec::with_capacity(cases.len());
        for chunk in cases.chunks(WIDTH) {
            if let [case] = chunk {
                self.solve_cases(core::slice::from_ref(case), &mut scratch.one, &mut out);
            } else {
                self.solve_cases(chunk, &mut scratch.wide, &mut out);
            }
        }
        out
    }

    /// Up to `K` cases solved together, their answers appended to `out`; sides past the cases stay zero.
    fn solve_cases<const K: usize>(
        &self,
        cases: &[(&[Load], DVec3, DVec3)],
        (rhs, y): &mut (Vec<[f64; K]>, Vec<[f64; K]>),
        out: &mut Vec<(Vec<JointLoad>, Relief)>,
    ) {
        rhs.clear();
        rhs.resize(6 * self.nodes.len().saturating_sub(1), [0.0; K]);
        let reliefs: Vec<Relief> =
            cases.iter().enumerate().map(|(j, &(loads, omega, g))| self.load(loads, (omega, g), j, rhs)).collect();
        if let Some(lu) = &self.lu {
            lu.solve_block(rhs, y);
        }
        for (j, relief) in reliefs.into_iter().enumerate() {
            let motion = |node: usize| -> (DVec3, DVec3) {
                let Some(k) = first(node) else { return (DVec3::ZERO, DVec3::ZERO) };
                let v = |i: usize| rhs.get(k + i).and_then(|r| r.get(j)).copied().unwrap_or(0.0);
                (DVec3::new(v(0), v(1), v(2)), DVec3::new(v(3), v(4), v(5)))
            };
            out.push((self.elements.iter().map(|e| e.middle(motion(e.a), motion(e.b))).collect(), relief));
        }
    }

    /// Side `j` of `rhs`: `loads` and the inertial loads of the rigid motion they give while the frame turns at
    /// `omega` under `g`; and that motion.
    pub(super) fn load<const K: usize>(
        &self,
        loads: &[Load],
        (omega, g): (DVec3, DVec3),
        j: usize,
        rhs: &mut [[f64; K]],
    ) -> Relief {
        let relief = self.relief(loads, omega, g);
        let mut put = |node: usize, f: DVec3, m: DVec3| {
            let Some(k) = first(node) else { return };
            for (i, v) in [f.x, f.y, f.z, m.x, m.y, m.z].into_iter().enumerate() {
                if let Some(slot) = rhs.get_mut(k + i).and_then(|r| r.get_mut(j)) {
                    *slot += v;
                }
            }
        };
        for l in loads {
            put(l.node, l.force, l.moment);
        }
        for (i, n) in self.nodes.iter().enumerate() {
            let r = n.at - self.centre;
            let a = relief.accel + relief.alpha.cross(r) + omega.cross(omega.cross(r));
            let own = own_inertia(n);
            put(i, (g - a) * n.mass.value(), -(own * relief.alpha + omega.cross(own * omega)));
        }
        relief
    }
}

impl Element {
    /// The beam's load at its middle, its own frame, from its ends' displacements and rotations (group frame).
    pub(super) fn middle(&self, (ua, ta): (DVec3, DVec3), (ub, tb): (DVec3, DVec3)) -> JointLoad {
        let turn = self.rotation.transpose();
        let (ua, ta, ub, tb) = (turn * ua, turn * ta, turn * ub, turn * tb);
        let [[aff, afm], [amf, amm]] = self.ba;
        let [[bff, bfm], [bmf, bmm]] = self.bb;
        // End b's force and moment on the beam, in the beam's frame.
        let fb = aff * ua + afm * ta + bff * ub + bfm * tb;
        let mb = amf * ua + amm * ta + bmf * ub + bmm * tb;
        // The b half's balance about the middle: the a half holds it with −f_b and −(m_b + (L/2) x × f_b).
        JointLoad { force: -fb, moment: -(mb + DVec3::X.cross(fb) * self.half) }
    }
}
