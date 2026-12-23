//! The inverse of a free root's articulated inertia, a hair's weight at the head of a heavy tree among them (#43, decisions §970).
//!
//! By blocks, `C⁻¹` of the linear block and then the inverse of the Schur complement `A − B C⁻¹ Bᵀ`, the inverse takes a
//! difference of terms the size of the whole tree's inertia, `C⁻¹`'s own error among them, and that error is rounding times the
//! ratio of the masses `C` spans. A 0.4 mg root on a slider before 1.2 kg spans 3 million, and what was left for the turning of the
//! 0.3 g box behind it, 2e-9 kg·m² of 0.28, was wrong by several percent: its links then answered the solve with 0.4 N·m nothing
//! put on them, and the chain gained 11 J in a step. Factorised as one matrix, `L D Lᵀ` with its rows taken by the largest
//! share left of their own diagonal, no inverse is formed on the way and every entry is right to rounding of its own rows' diagonals
//! (Higham, *Accuracy and Stability of Numerical Algorithms*, 2nd ed., 2002, theorem 10.3; a graded matrix keeps its small
//! eigenvalues so, Demmel and Veselić, *SIAM J. Matrix Anal. Appl.* 13(4), 1992).

use kn_body::Si;
use kn_math::{DMat3, DVec3};

/// The spread of the linear block's masses, as its trace times its inverse's, past which the blocks' way loses too much: rounding
/// times this is still 1e-11.
const SPREAD: f64 = 1e5;

/// The inverse of a symmetric spatial inertia; `None` where it is singular.
pub fn invert_spatial(m: &Si) -> Option<Si> {
    let c_inv = kn_body::spatial::inverse(m.ll)?;
    let trace = |m: &DMat3| m.x_axis.x + m.y_axis.y + m.z_axis.z;
    if trace(&m.ll) * trace(&c_inv) > SPREAD
        && let Some(inverse) = whole(m)
    {
        return Some(inverse);
    }
    let bt = m.al.transpose();
    let s_inv = kn_body::spatial::inverse(m.aa - m.al * c_inv * bt)?;
    let x = -(s_inv * m.al * c_inv);
    let ll = c_inv + c_inv * bt * s_inv * m.al * c_inv;
    Some(Si { aa: s_inv, al: x, ll })
}

type Six = [[f64; 6]; 6];

fn of(m: &Six, i: usize, j: usize) -> f64 {
    m.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0)
}

fn put(m: &mut Six, i: usize, j: usize, x: f64) {
    if let Some(slot) = m.get_mut(i).and_then(|r| r.get_mut(j)) {
        *slot = x;
    }
}

/// The inverse by one pivoted `L D Lᵀ`; `None` where a pivot is not above rounding.
fn whole(m: &Si) -> Option<Si> {
    let mut a: Six = [[0.0; 6]; 6];
    let rows = |m: &DMat3| m.transpose().to_cols_array_2d();
    let (aa, al, ll) = (rows(&m.aa), rows(&m.al), rows(&m.ll));
    for i in 0..3 {
        for j in 0..3 {
            let block = |b: &[[f64; 3]; 3], i: usize, j: usize| b.get(i).and_then(|r| r.get(j)).copied().unwrap_or(0.0);
            // The lower triangle's halves are the upper's to the bit.
            put(&mut a, i, j, block(&aa, i.min(j), i.max(j)));
            put(&mut a, i, j + 3, block(&al, i, j));
            put(&mut a, j + 3, i, block(&al, i, j));
            put(&mut a, i + 3, j + 3, block(&ll, i.min(j), i.max(j)));
        }
    }
    let own: [f64; 6] = core::array::from_fn(|i| of(&a, i, i));
    let mut order: [usize; 6] = core::array::from_fn(|i| i);
    let mut l: Six = [[0.0; 6]; 6];
    let mut d = [0.0; 6];
    let row = |order: &[usize; 6], k: usize| order.get(k).copied().unwrap_or(0);
    for k in 0..6 {
        let share = |order: &[usize; 6], j: usize| {
            let r = row(order, j);
            of(&a, r, r) / own.get(r).copied().unwrap_or(0.0)
        };
        let best = (k..6).fold(k, |best, j| if share(&order, j) > share(&order, best) { j } else { best });
        order.swap(k, best);
        let p = row(&order, k);
        let pivot = of(&a, p, p);
        if !(pivot > 0.0 && pivot.is_finite()) {
            return None;
        }
        if let Some(slot) = d.get_mut(p) {
            *slot = pivot;
        }
        put(&mut l, p, p, 1.0);
        let column: [f64; 6] = core::array::from_fn(|i| of(&a, i, p));
        for j in k + 1..6 {
            let i = row(&order, j);
            let w = column.get(i).copied().unwrap_or(0.0) / pivot;
            put(&mut l, i, p, w);
            for h in k + 1..6 {
                let c = row(&order, h);
                let taken = of(&a, i, c) - w * column.get(c).copied().unwrap_or(0.0);
                put(&mut a, i, c, taken);
            }
        }
    }
    // Each column of the inverse: `L z = e`, `y = D⁻¹ z`, `Lᵀ x = y`.
    let mut inverse: Six = [[0.0; 6]; 6];
    for e in 0..6 {
        let mut x: [f64; 6] = core::array::from_fn(|i| if i == e { 1.0 } else { 0.0 });
        let at = |x: &[f64; 6], i: usize| x.get(i).copied().unwrap_or(0.0);
        for k in 0..6 {
            let i = row(&order, k);
            let known: f64 = (0..k).map(|h| row(&order, h)).map(|j| of(&l, i, j) * at(&x, j)).sum();
            if let Some(slot) = x.get_mut(i) {
                *slot -= known;
            }
        }
        for (slot, p) in x.iter_mut().zip(d) {
            *slot /= p;
        }
        for k in (0..6).rev() {
            let i = row(&order, k);
            let known: f64 = (k + 1..6).map(|h| row(&order, h)).map(|j| of(&l, j, i) * at(&x, j)).sum();
            if let Some(slot) = x.get_mut(i) {
                *slot -= known;
            }
        }
        for (i, v) in x.into_iter().enumerate() {
            put(&mut inverse, i, e, v);
        }
    }
    let block = |r: usize, c: usize| {
        let col = |j: usize| DVec3::new(of(&inverse, r, c + j), of(&inverse, r + 1, c + j), of(&inverse, r + 2, c + j));
        DMat3::from_cols(col(0), col(1), col(2))
    };
    let half = |m: DMat3| (m + m.transpose()) * 0.5;
    let out = Si { aa: half(block(0, 0)), al: block(0, 3), ll: half(block(3, 3)) };
    (out.aa.is_finite() && out.al.is_finite() && out.ll.is_finite()).then_some(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A 0.4 mg ball 0.48 m up a slider from a 0.3 g box on a ball joint before 1 kg: pushed only at the joint, where the
    /// kilogram takes it all, the box turns by what the push asks of 1 kg and no more. Inverted by blocks it turned by hundreds.
    #[test]
    fn a_hairs_weight_before_a_heavy_tree_turns_by_what_pushes_it() {
        let s = DVec3::new(0.107, -0.405, -0.909).normalize();
        let (r, small, tiny) = (s * -0.48, 2.9e-4, 3.8e-7);
        // The kilogram as a point at the joint, 3 mm from the box's centre, free of the slide along `s`; both at the ball.
        let joint = r + DVec3::new(0.002, 0.002, -0.001);
        let along = |m: f64, at: DVec3| {
            let lin = (DMat3::IDENTITY - kn_body::spatial::outer(s, s)) * m;
            let skew = kn_body::spatial::skew(at);
            Si { aa: skew * lin * skew.transpose(), al: skew * lin, ll: lin }
        };
        let own = Si::rigid(tiny, DVec3::ZERO, DMat3::IDENTITY * 2e-12);
        let mut whole_tree = own + along(1.0, joint);
        whole_tree += Si { aa: DMat3::IDENTITY * (small * 1e-5), al: DMat3::ZERO, ll: DMat3::ZERO };
        let push = DVec3::new(3.0, -2.0, 1.0);
        let push = push - s * push.dot(s);
        let force = kn_body::Sv::new(joint.cross(push), push);
        let a = invert_spatial(&whole_tree).unwrap().mul_motion(force);
        // It satisfies its own equation to the rounding of each row, the turning's row too.
        let left = whole_tree.mul_motion(a) - force;
        assert!(left.ang.length() < 1e-7 && left.lin.length() < 1e-7, "{left:?}");
        let there = a.lin + a.ang.cross(joint);
        let there = there - s * there.dot(s);
        assert!((there - push).length() < 1e-6 && a.ang.length() < 10.0, "{a:?} {there}");
    }

    /// The two ways agree where both are sound.
    #[test]
    fn both_ways_agree_on_an_ordinary_inertia() {
        let m = Si::rigid(3.0, DVec3::new(0.2, -0.1, 0.4), DMat3::from_diagonal(DVec3::new(0.1, 0.3, 0.2)));
        let (a, b) = (invert_spatial(&m).unwrap(), whole(&m).unwrap());
        let far = |x: DMat3, y: DMat3| (x - y).to_cols_array().iter().fold(0.0_f64, |w, v| w.max(v.abs()));
        assert!(far(a.aa, b.aa) < 1e-12 && far(a.al, b.al) < 1e-12 && far(a.ll, b.ll) < 1e-12);
    }
}
