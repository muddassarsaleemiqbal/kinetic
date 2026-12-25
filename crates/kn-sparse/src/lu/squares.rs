//! What a unit at an unknown raises it by, and what it puts into the squares of all the unknowns, for as many unknowns as are asked for
//! at once, without solving for any.
//!
//! For `A h_i = e_i`, `h_ii` and `q_ii = Σ_k w_k h_ki²` over every unknown `k` seem to ask for the whole of each `h_i`. Neither does. With
//! `A = L U`, and the rows `U` holds past row `k`'s diagonal called those above it (its ancestors in the elimination tree, which all
//! touch one another: that is what fill-in is):
//!
//! 1. **The squares are taken together from the leaves up.** With nothing standing on it row `k` is `x_k = Σ_c t_c x_c` of the rows
//!    above it, `t_c = −u_kc / u_kk`, whatever `i` is, so it leaves its square on them: `f_cd += f_kk t_c t_d + t_c f_kd + t_d f_kc`,
//!    from `f_kk = w_k`. The form has the factor's own pattern. It is the multifrontal way of a factorisation (Duff and Reid, *The
//!    multifrontal solution of indefinite sparse symmetric linear equations*, ACM Trans. Math. Softw. 9(3), 1983), with the squares in
//!    place of the matrix.
//! 2. **The answers are found from the root down.** A unit at `k` stands on the rows above it as `s_c = −l_ck`, and moves row `k` itself
//!    and what is below it by `1 / u_kk` more: `h_k = v_k + Σ_c s_c h_c`. So with `h` and `q_cd = Σ_j w_j h_jc h_jd` known between the rows above,
//!    `h_kc = Σ_d t_d h_dc`, `h_ck = Σ_d h_cd s_d`, `r_c = (f_kk h_kc + Σ_d f_kd h_dc) / u_kk`, `q_kc = r_c + Σ_d s_d q_dc`,
//!    `h_kk = 1 / u_kk + Σ_c s_c h_kc` and `q_kk = f_kk / u_kk² + Σ_c s_c (r_c + q_kc)`. For `h` alone this is the inverse on the factor's
//!    pattern of Takahashi, Fagan and Chen (*Formation of a sparse bus impedance matrix and its application to short circuit
//!    study*, 8th PICA Conference, 1973; Erisman and Tinney, *On computing certain elements of the inverse of a sparse matrix*, Comm. ACM
//!    18(3), 1975).
//!
//! Only the rows on the paths of those asked for are gone down, and each costs the square of how many are above it, two or three in a
//! circuit, however many are asked for. Nothing is taken from anything in a matrix whose off-diagonals are all against its diagonal, as a
//! network's are, so nothing cancels.

use super::Lu;
use crate::Scalar;

/// Where the factors are that [`Lu::squares_at`] goes through, row by row in order.
#[derive(Clone, Debug, Default)]
pub(super) struct Places {
    /// For every two of the rows above a row, each with itself first: the upper one's column in the lower one's row.
    pairs: Vec<usize>,
    /// Where each row's pairs begin.
    starts: Vec<usize>,
    /// For each of the rows above a row, at the place of its column there: the row's column in its row.
    under: Vec<usize>,
}

/// Between two rows that touch: the answers at the one for a unit at the other, both ways, and their squares.
#[derive(Clone, Copy, Debug, Default)]
struct Between<S> {
    /// At the lower row for a unit at the upper one, and the other way about.
    down: S,
    up: S,
    square: S,
}

/// A row above the one that is being looked at.
#[derive(Clone, Copy, Debug, Default)]
struct Above<S> {
    /// `t_c`, `f_kc` and `s_c`.
    tie: S,
    form: S,
    stands: S,
    /// The sums `Σ_d t_d h_dc`, `Σ_d h_cd s_d`, `Σ_d f_kd h_dc` and `Σ_d s_d q_dc`.
    down: S,
    up: S,
    across: S,
    square: S,
}

/// What [`Lu::squares_at`] works in.
#[derive(Clone, Debug, Default)]
pub struct Squares<S> {
    /// The form, where the factors are.
    form: Vec<S>,
    /// The answers there, each what the last asking left until its row is gone down.
    between: Vec<Between<S>>,
    above: Vec<Above<S>>,
    /// Whether each row is on a path that is asked for.
    asked: Vec<bool>,
}

impl<S: Scalar> Lu<S> {
    /// For a unit at each unknown of `at` (original indices) alone, `A x = e_i` with the last factorisation: `x_i`, and `Σ_k w_k x_k²`
    /// over all the unknowns, `weights` in original order; into `out`, one a unit.
    pub fn squares_at(&self, weights: &[f64], at: &[usize], work: &mut Squares<S>, out: &mut Vec<(S, S)>) {
        out.clear();
        if self.factors.is_empty() {
            out.resize(at.len(), (S::ZERO, S::ZERO));
            return;
        }
        let places = self.places.get_or_init(|| self.find_places());
        self.take_together(weights, places, work);
        work.asked.clear();
        work.asked.resize(self.len(), false);
        for &i in at {
            let mut next = self.pos.get(i).copied();
            while let Some(asked) = next.and_then(|k| work.asked.get_mut(k)).filter(|asked| !**asked) {
                *asked = true;
                next = next.and_then(|k| self.parent(k));
            }
        }
        self.go_down(places, work);
        out.extend(at.iter().map(|i| {
            let own = self.pos.get(*i).and_then(|&k| self.diag.get(k)).and_then(|&d| work.between.get(d));
            own.map_or((S::ZERO, S::ZERO), |own| (own.down, own.square))
        }));
    }

    /// Row `k`'s diagonal's place in the factors, and its row's end.
    fn upper(&self, k: usize) -> (usize, usize) {
        let (_, e) = self.range(k);
        (self.diag.get(k).copied().unwrap_or(e), e)
    }

    /// Every row and column is where the pattern has it: the rows above a row touch one another, and the pattern is symmetric.
    fn find_places(&self) -> Places {
        let mut places = Places { under: vec![usize::MAX; self.cols.len()], ..Places::default() };
        for k in 0..self.len() {
            places.starts.push(places.pairs.len());
            let (d, e) = self.upper(k);
            let cols = self.cols.get(d + 1..e).unwrap_or(&[]);
            for (a, &c) in cols.iter().enumerate() {
                let (start, _) = self.range(c);
                let (own, end) = self.upper(c);
                if let Some(under) = places.under.get_mut(d + 1 + a) {
                    let row = self.cols.get(start..own).unwrap_or(&[]);
                    *under = row.binary_search(&k).map_or(usize::MAX, |at| start + at);
                }
                let mut row = (own..end).zip(self.cols.get(own..end).unwrap_or(&[]));
                let found =
                    cols.iter().skip(a).map(|to| row.find(|(_, col)| *col == to).map_or(usize::MAX, |(at, _)| at));
                places.pairs.extend(found);
            }
        }
        places
    }

    /// The squares taken together from the leaves up.
    fn take_together(&self, weights: &[f64], places: &Places, work: &mut Squares<S>) {
        let Squares { form, above, .. } = work;
        form.clear();
        form.resize(self.cols.len(), S::ZERO);
        let mut pairs = places.pairs.iter();
        for (k, &i) in self.perm.iter().enumerate() {
            let (d, e) = self.upper(k);
            let (Some(own), Some(&inverse)) = (form.get_mut(d), self.inverse.get(k)) else { continue };
            // What is below has left its part here by now.
            *own += S::real(weights.get(i).copied().unwrap_or(0.0));
            let own = *own;
            above.clear();
            let row = self.factors.get(d + 1..e).unwrap_or(&[]).iter().zip(form.get(d + 1..e).unwrap_or(&[]));
            above.extend(row.map(|(&u, &form)| Above { tie: -(u * inverse), form, ..Above::default() }));
            let mut left = above.as_slice();
            while let Some((c, rest)) = left.split_first() {
                let here = own * c.tie + c.form;
                for (d, &to) in left.iter().zip(&mut pairs) {
                    if let Some(f) = form.get_mut(to) {
                        *f += here * d.tie + c.tie * d.form;
                    }
                }
                left = rest;
            }
        }
    }

    /// The answers from the root down, at the rows asked for.
    fn go_down(&self, places: &Places, work: &mut Squares<S>) {
        let Squares { form, between, above, asked } = work;
        between.resize(self.cols.len(), Between::default());
        for (k, _) in asked.iter().enumerate().rev().filter(|(_, asked)| **asked) {
            let (d, e) = self.upper(k);
            let Some(&inverse) = self.inverse.get(k) else { continue };
            above.clear();
            let factors =
                self.factors.get(d + 1..e).unwrap_or(&[]).iter().zip(places.under.get(d + 1..e).unwrap_or(&[]));
            above.extend(factors.zip(form.get(d + 1..e).unwrap_or(&[])).map(|((&u, &under), &form)| Above {
                tie: -(u * inverse),
                form,
                stands: -self.factors.get(under).copied().unwrap_or(S::ZERO),
                ..Above::default()
            }));
            let mut pairs =
                places.pairs.get(places.starts.get(k).copied().unwrap_or(usize::MAX)..).unwrap_or(&[]).iter();
            let mut left = above.as_mut_slice();
            while let Some((c, rest)) = left.split_first_mut() {
                if let Some(b) = pairs.next().and_then(|&p| between.get(p)) {
                    c.down += c.tie * b.down;
                    c.up += b.down * c.stands;
                    c.across += c.form * b.down;
                    c.square += c.stands * b.square;
                }
                for (d, &p) in rest.iter_mut().zip(&mut pairs) {
                    let Some(b) = between.get(p) else { continue };
                    // `b.down` is at `c` for a unit at `d`, `b.up` at `d` for one at `c`.
                    d.down += c.tie * b.down;
                    c.down += d.tie * b.up;
                    d.up += b.up * c.stands;
                    c.up += b.down * d.stands;
                    d.across += c.form * b.down;
                    c.across += d.form * b.up;
                    d.square += c.stands * b.square;
                    c.square += d.stands * b.square;
                }
                left = rest;
            }
            let own = form.get(d).copied().unwrap_or(S::ZERO);
            let (mut raised, mut square) = (inverse, own * inverse * inverse);
            for (c, b) in above.iter().zip(between.get_mut(d + 1..e).unwrap_or(&mut [])) {
                let r = (own * c.down + c.across) * inverse;
                (b.down, b.up, b.square) = (c.down, c.up, r + c.square);
                raised += c.stands * c.down;
                square += c.stands * (r + b.square);
            }
            if let Some(b) = between.get_mut(d) {
                (b.down, b.up, b.square) = (raised, raised, square);
            }
        }
    }
}
