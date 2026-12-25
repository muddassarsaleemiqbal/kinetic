//! A tangential contact's series row (`kn_articulation::ExternalKind::Series`; `tyres-tracks-rail.md` §4.2): a
//! carcass spring `k` and damper `c` in series with the tread's damper `c_s`, bounded by a cap, and two such rows
//! sharing one friction ellipse.
//!
//! **The row.** The carcass deflects by `u` while the tread slips at `w`, so the rim point's rate is `J v = u̇ + w`;
//! the force `F` along `J` is the carcass's, `F = −k u − c u̇`, and the tread's, `F = −c_s w`. Backward Euler on the
//! carcass over a substep `h` (`u̇ = (u₁ − u₀) / h`) gives `u₁ = (c u₀ − h F) / (h k + c)`, and with `λ = h F`,
//!
//! ```text
//! J v + γ λ + b = 0,      γ = 1 / (h (h k + c)) + 1 / (h c_s),      b = k u₀ / (h k + c)
//! ```
//!
//! the series form of a tyre's carcass and brush (Pacejka, *Tire and Vehicle Dynamics*, 3rd ed. 2012, §7.2, the
//! relaxation length `σ = C / k` of a carcass spring in series with the slip's damper). `γ` is positive whatever the
//! coefficients, so the row is unconditionally stable. With `1 / c_s` zero the tread sticks and the carcass alone
//! holds: compliant, so a vehicle's wheels share its weight uniquely and none fights another (§3.2). With no carcass
//! (`k` and `c` both zero) the carcass is rigid and the row is the tread's damper alone, a rail wheel's creep (`c_s = G
//! a b C₁₁ / V`). A tread that slips on its own at `d` with the rim still (a cambered tyre's thrust as equivalent slip,
//! `d = V_r k_γ sin γ`) adds `−d` to `b`. The free motion's curvature along the row, a move of the rim point its rates
//! never carry (`Scene::free_motion`), is added to the carcass's deflection at the substep's start: read from the rates
//! alone, a parked car's tyres held their carcasses still while the free motion of its sprung, damped corners carried
//! the wheels on uphill, 0.17 mm a minute on 20° (`kn-couple-traction`, VH-05).
//!
//! **The carried deflection.** While the tread holds, the carcass is carried on by the rim point's travel as the
//! positions move it, less the tread's slip, `u₁ = u₀ + Δx + λ / c_s` ([`carry`]): what holds a stuck patch to its
//! ground spot is where the rim has gone, so the patch cannot drift. Read from the force the solve gave instead, `u₁ =
//! (c u₀ − λ) / (h k + c)`, it is the same only where the row's equation is met exactly; in a car's coupled blocks it
//! was not, and a rocked car's locked rear wheels walked down the slope, 0.17 mm a minute, their carcasses never seeing
//! it (`docs/decisions.md` §282). Once the row, or its pair, stands on its friction ellipse the tread slides and the
//! force alone says how far the carcass is bent. The rate the solve reads is the row's true rate while biased and `J v`
//! while relaxing, as every external row's (`external.rs`); while biased the row gives half its impulse, the end
//! force's, so that the positions move as under a steady force by the mean of the substep's start and end rates
//! (Newmark's `β = 1/2`, `γ = 1`, as a compliant row's), and the relaxing pass gives the rest.
//!
//! **The ellipse.** A paired longitudinal and lateral row share one friction ellipse, `(F_x / a)² + (F_y / b)² ≤ 1`,
//! its semi-axes their caps. It is met by a return mapping (Simo and Hughes, *Computational Inelasticity*, 1998,
//! §1.2 and §2.4; for friction regularised by an elastic tangential spring, as the carcass is here: Wriggers,
//! *Computational Contact Mechanics*, 2nd ed. 2006, §5.2): the pair is first solved as if it stuck, with no bound, and
//! a trial force outside the ellipse is returned onto it along the ray from its centre. Then each sliding pair is
//! turned against its own slip and the block solved again, and a pair whose proximal step falls back inside the
//! ellipse is let stick, until nothing moves ([`within_ellipses`]): on a body several pairs hold, the stuck trial's ray
//! is the force that would stop the whole body, not each contact's Coulomb force (`docs/decisions.md`, the sliding
//! friction's entry). Where that turning does not settle, the block is taken to its minimum whole
//! (`block/slides.rs`), or by proximal steps on the pairs ([`stepped`]).

use crate::block::Terms;
use crate::block::ball::Balls;
use crate::block::slides::Pair;
use crate::external::At;
use crate::rows::{Kind, Owner, Row};

#[cfg(test)]
mod tests;

/// How many times a block's pairs are returned onto their ellipses, released to stick or turned against their slips
/// before its answer is kept.
const MAX_SLIDES: usize = 64;

/// How many of those are tried before the block is taken whole (`block/slides.rs`), where it can be: each solves the block afresh, and pairs on
/// one body that have not settled by then seldom do soon.
const TURNS: usize = 8;

/// A sliding pair's force is settled once no pair's force moves by more than this share of its ellipse in a pass.
const SLIDE_SETTLED: f64 = 1e-12;

/// A series row's coefficients (`ExternalKind::Series`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Carcass {
    pub(crate) stiffness: f64,
    pub(crate) damping: f64,
    pub(crate) deflection: f64,
    pub(crate) tread: f64,
    pub(crate) drift: f64,
    pub(crate) cap: f64,
}

/// A series row's terms (`block.rs`, `Terms`) at its velocity `v`, over a substep `h`, biased or `relaxing`.
pub(crate) fn terms(carcass: Carcass, at: &At, h: f64, v: f64, relaxing: bool) -> Terms {
    let Carcass { stiffness, damping, deflection, tread, drift, cap } = carcass;
    let most = h * kn_math::det::max(cap, 0.0);
    if h <= 0.0 {
        return Terms { r: v, lo: 0.0, hi: 0.0, soft: 0.0 };
    }
    let s = h * stiffness + damping;
    // The free motion's curvature moved the rim point without a rate (`At::curve`): the carcass takes it, as the
    // positions did.
    let moved = deflection + at.curve;
    let (carcass_soft, carcass_b) = if s > 0.0 { (1.0 / (h * s), stiffness * moved / s) } else { (0.0, 0.0) };
    // The tread's own slip: with the rim still it slips at `drift`, so the force it carries is `c_s` times that.
    let b = carcass_b - drift;
    let soft = carcass_soft + kn_math::det::max(tread, 0.0) / h;
    let true_rate = v + (at.c - at.start) / h;
    if relaxing {
        return Terms { r: v + b, lo: -most, hi: most, soft };
    }
    if at.whole {
        // Biased, on sides that move by their end rates: the whole of it, and that rate the end's.
        return Terms { r: true_rate + b, lo: -most, hi: most, soft };
    }
    // Biased: half the substep's impulse of the end force `F₁`, with the end rate `u₁ = 2 u − u₀`, `u` the true (mean)
    // rate and `u₀` the rate at the substep's start: `(2 u − u₀) + γ h F₁ + b = 0`, halved. What the free motion held,
    // `h F_h`, moved the positions as a steady force already, so half of what is new comes on top of it: `λ_b = h (F₁ +
    // F_h) / 2`, whose ellipse stands about `h F_h / 2`.
    let held = h * at.held;
    let r = true_rate + 0.5 * (b - at.was - soft * held);
    Terms { r, lo: 0.5 * (held - most), hi: 0.5 * (held + most), soft }
}

/// What a series row's carcass is carried on by, read as the positions are about to move (`Scene::move_externals`).
#[derive(Clone, Copy, Debug)]
pub(crate) struct Carried {
    /// The row, by its index among the externals.
    pub(crate) row: usize,
    /// The impulse of the end force the positions move under: twice the biased pass's less what the free motion held,
    /// or that whole on sides that move by their end rates.
    pub(crate) end: f64,
    /// The free motion's curvature along the row (`At::curve`).
    pub(crate) curve: f64,
    /// The rim point's travel along the row over the substep, as the positions move it.
    pub(crate) travel: f64,
    /// How much of its cap it used, for a row tied to the push of another solved with it (`block/coulomb.rs`): the cap in its kind is
    /// none of its own then.
    pub(crate) used: Option<f64>,
}

/// Carries each series row's carcass deflection over a substep `h` (module documentation): by the rim point's travel
/// less the tread's slip while the tread holds, `u₁ = u₀ + Δx + λ / c_s − d h` (`d` its own slip rate, `drift`); by the
/// end force alone once the row, or its
/// pair, stands on its friction ellipse and the tread slides, `u₁ = (c (u₀ + δ) − λ) / (h k + c)`. A tread that may hold nothing
/// slides (`docs/decisions.md` §1544). Returns the rows whose treads held.
pub(crate) fn carry(externals: &mut [kn_articulation::ExternalEntry], carried: &[Carried], h: f64) -> Vec<usize> {
    let mut stuck = Vec::new();
    // The first carried of each row.
    let mut places: Vec<(usize, usize)> = carried.iter().enumerate().map(|(i, c)| (c.row, i)).collect();
    places.sort_unstable();
    let entry = |row: usize| first(&places, row).and_then(|i| carried.get(i));
    let cap = |externals: &[kn_articulation::ExternalEntry], row: usize| match externals.get(row).map(|e| e.kind) {
        Some(kn_articulation::ExternalKind::Series { cap, .. }) => h * kn_math::det::max(cap, 0.0),
        _ => 0.0,
    };
    // How much of its cap a row uses, `none` for one that may hold nothing.
    let share = |externals: &[kn_articulation::ExternalEntry], c: &Carried, none: f64| {
        let most = cap(externals, c.row);
        c.used.unwrap_or(if most > 0.0 { c.end / most } else { none })
    };
    for c in carried {
        let partner = externals.get(c.row).and_then(|e| e.partner);
        let other = partner.and_then(|p| entry(p).map(|o| share(externals, o, 0.0)));
        let used = kn_math::det::hypot(share(externals, c, 1.0), other.unwrap_or(0.0));
        let slides = used >= 1.0 - 1e-9;
        let Some(e) = externals.get_mut(c.row) else { continue };
        if let kn_articulation::ExternalKind::Series { stiffness, damping, deflection, tread, drift, .. } = &mut e.kind
        {
            let s = h * *stiffness + *damping;
            *deflection = if slides || s <= 0.0 {
                deflected(*stiffness, *damping, *deflection + c.curve, c.end, h)
            } else {
                stuck.push(c.row);
                *deflection + c.travel + kn_math::det::max(*tread, 0.0) * c.end - *drift * h
            };
        }
    }
    stuck
}

/// A carcass's deflection after a substep `h` that carried the impulse `lambda`: `u₁ = (c u₀ − λ) / (h k + c)`; 0 for
/// a rigid carcass.
pub(crate) fn deflected(stiffness: f64, damping: f64, deflection: f64, lambda: f64, h: f64) -> f64 {
    let s = h * stiffness + damping;
    if s > 0.0 { (damping * deflection - lambda) / s } else { 0.0 }
}

/// The least place that goes with `key` among `places`, sorted by both.
fn first(places: &[(usize, usize)], key: usize) -> Option<usize> {
    let &(found, place) = places.get(places.partition_point(|&(k, _)| k < key))?;
    (found == key).then_some(place)
}

/// A block's paired series rows, by their places in it, each pair once.
pub(crate) fn pairs(rows: &[Row], block_rows: &[usize]) -> Vec<(usize, usize)> {
    let series = |r: &Row| matches!(r.kind, Kind::External { kind: kn_articulation::ExternalKind::Series { .. }, .. });
    // The first place of each external one.
    let mut places: Vec<(usize, usize)> = block_rows
        .iter()
        .enumerate()
        .filter_map(|(l, &r)| match rows.get(r) {
            Some(o) if series(o) => {
                if let Owner::External(e) = o.owner {
                    Some((e, l))
                } else {
                    None
                }
            }
            _ => None,
        })
        .collect();
    places.sort_unstable();
    let mut out = Vec::new();
    for (k, row) in block_rows.iter().enumerate().filter_map(|(k, &r)| rows.get(r).map(|row| (k, row))) {
        let (Kind::External { partner: Some(p), .. }, Owner::External(me)) = (row.kind, row.owner) else { continue };
        if p <= me || !series(row) {
            continue;
        }
        if let Some(l) = first(&places, p) {
            out.push((k, l));
        }
    }
    out
}

/// Solves a block with `solve` (its impulses for its rows' terms, and whether its set settled), each pair of `pairs` within its friction ellipse,
/// the semi-axes the pair's bounds in `terms` (module documentation). A pair with a zero semi-axis keeps its box.
///
/// **A sliding pair opposes its own slip.** The radial return finds which pairs slide, but the direction it returns
/// along is the stuck trial's, which on a body several pairs hold is the force that would stop the whole body, not
/// the one each contact's slip calls for. Coulomb's law with maximum dissipation (Moreau, *Unilateral contact and dry
/// friction in finite freedom dynamics*, 1988; Stewart, *SIAM Review* 42(1), 2000) puts a sliding pair's force where
/// it does most work against the pair's slip `w`, its residual `w = r + M x` (`residual`): on the ellipse,
/// `λ = −(a² w_x, b² w_y) / √(a² w_x² + b² w_y²)`. So each sliding pair's force is turned against the slip the solve
/// leaves it, and the block solved again, until none moves (a fixed point, as a projected Gauss–Seidel sweep's
/// friction is: Jean, *Comput. Methods Appl. Mech. Engrg.* 177, 1999).
///
/// **A pair at the limit.** A pair let stick that then leaves its ellipse again stands where sticking and sliding meet:
/// its proximal step falls inside the ellipse and its stuck trial outside, and turned against a slip that vanishes
/// there it swung between the two to the last pass (the braked crawler parked on 30°, `docs/decisions.md` §358). Its
/// slip is zero, so Coulomb's law puts its force on the ellipse in the stuck force's direction, the limit of both, and
/// it is held there for the rest of the solve.
///
/// **The block's `balls`** are turned beside its pairs, each in its sphere (`block/ball.rs`).
///
/// **Where turning them does not settle** in [`TURNS`] passes, or the rows' own set does not in one (`block/active.rs`), the block's rows, pairs
/// and balls are taken together by `whole` (`block/slides.rs`), given the pairs with their ellipses and the impulses so far. Where that is not to be had they are turned on, and then taken on by [`stepped`].
pub(crate) fn within_ellipses(
    terms: &[Terms],
    pairs: &[(usize, usize)],
    mut solve: impl FnMut(&[Terms]) -> (Vec<f64>, bool),
    (residual, diag): (impl Fn(&[f64]) -> Vec<f64>, &[f64]),
    whole: impl Fn(&Balls, &[Pair], &[f64]) -> Option<Vec<f64>>,
    balls: &mut Balls,
) -> Vec<f64> {
    // Where each pair's ellipse stands, half of what its rows held through the free motion (`terms`): solved about there.
    let mut about = vec![0.0; terms.len()];
    for k in pairs.iter().flat_map(|&(i, j)| [i, j]) {
        if let (Some(c), Some(t)) = (about.get_mut(k), terms.get(k)) {
            *c = middle(t);
        }
    }
    if about.iter().all(|&c| c == 0.0) {
        return returned(terms, pairs, solve, (residual, diag), whole, balls);
    }
    let on = |x: &[f64], sign: f64| -> Vec<f64> { x.iter().zip(&about).map(|(x, c)| x + sign * c).collect() };
    let by = |terms: &[Terms], sign: f64| -> Vec<Terms> {
        terms.iter().zip(&about).map(|(t, c)| Terms { lo: t.lo + sign * c, hi: t.hi + sign * c, ..*t }).collect()
    };
    let x = returned(
        &by(terms, -1.0),
        pairs,
        |t| {
            let (x, settled) = solve(&by(t, 1.0));
            (on(&x, -1.0), settled)
        },
        (|x: &[f64]| residual(&on(x, 1.0)), diag),
        |balls, round, x| whole(balls, round, &on(x, 1.0)).map(|x| on(&x, -1.0)),
        balls,
    );
    on(&x, 1.0)
}

/// The middle of a row's bounds, where they are finite.
pub(crate) fn middle(t: &Terms) -> f64 {
    let c = 0.5 * (t.lo + t.hi);
    if c.is_finite() { c } else { 0.0 }
}

/// [`within_ellipses`] with every ellipse about nothing.
fn returned(
    terms: &[Terms],
    pairs: &[(usize, usize)],
    mut solve: impl FnMut(&[Terms]) -> (Vec<f64>, bool),
    (residual, diag): (impl Fn(&[f64]) -> Vec<f64>, &[f64]),
    whole: impl Fn(&Balls, &[Pair], &[f64]) -> Option<Vec<f64>>,
    balls: &mut Balls,
) -> Vec<f64> {
    let axis = |k: usize| terms.get(k).map_or(0.0, |t| t.hi);
    let round: Vec<Pair> =
        pairs.iter().map(|&(i, j)| (i, j, axis(i), axis(j))).filter(|&(_, _, a, b)| a > 0.0 && b > 0.0).collect();
    if round.is_empty() && balls.is_empty() {
        let (x, settled) = solve(terms);
        return if settled { x } else { whole(balls, &round, &x).unwrap_or(x) };
    }
    let mut trial = terms.to_vec();
    let free = |trial: &mut [Terms], k: usize| {
        if let Some(t) = trial.get_mut(k) {
            t.lo = f64::NEG_INFINITY;
            t.hi = f64::INFINITY;
        }
    };
    for &(i, j, _, _) in &round {
        free(&mut trial, i);
        free(&mut trial, j);
    }
    balls.hold(&mut trial);
    let hold = |trial: &mut [Terms], k: usize, value: f64| {
        if let Some(t) = trial.get_mut(k) {
            t.lo = value;
            t.hi = value;
        }
    };
    let (mut x, mut settled) = solve(&trial);
    // Each pair's history this solve: whether it was let stick after sliding, and whether it then left its ellipse
    // again and so stands at the limit, held on its stuck trial's ray.
    let mut released = vec![false; round.len()];
    let mut limit = vec![false; round.len()];
    for n in 0..MAX_SLIDES {
        if (n == TURNS || !settled)
            && let Some(x) = whole(balls, &round, &x)
        {
            return x;
        }
        kn_body::profile::count("slides: rounds", 1);
        let slides = !balls.is_empty() || round.iter().any(|&(i, ..)| held(&trial, i));
        let w = if slides { residual(&x) } else { Vec::new() };
        let at = |v: &[f64], k: usize| v.get(k).copied().unwrap_or(0.0);
        let mut moved: f64 = 0.0;
        for (r, &(i, j, a, b)) in round.iter().enumerate() {
            let (xi, xj) = (at(&x, i), at(&x, j));
            if limit.get(r).copied().unwrap_or(false) {
                continue;
            }
            if !held(&trial, i) {
                // A stuck pair whose force leaves its ellipse slides: returned onto it along its ray.
                let n = kn_math::det::hypot(xi / a, xj / b);
                if n > 1.0 {
                    hold(&mut trial, i, xi / n);
                    hold(&mut trial, j, xj / n);
                    moved = 1.0;
                    // Let stick, it left its ellipse again: it stands at the limit between sticking and sliding,
                    // where its slip vanishes and the stuck force's direction is the one both call for.
                    if released.get(r).copied().unwrap_or(false)
                        && let Some(l) = limit.get_mut(r)
                    {
                        *l = true;
                    }
                }
                continue;
            }
            let (wi, wj) = (at(&w, i), at(&w, j));
            // The proximal step `λ − ρ w` (`ρ` the row's own compliance to its impulse): inside the ellipse, the pair
            // would stick; outside, it slides and its force turns to do most work against its slip.
            let step = |k: usize, l: f64, wk: f64| {
                let d = at(diag, k);
                if d > 0.0 { l - wk / d } else { l }
            };
            if kn_math::det::hypot(step(i, xi, wi) / a, step(j, xj, wj) / b) <= 1.0 {
                free(&mut trial, i);
                free(&mut trial, j);
                if let Some(f) = released.get_mut(r) {
                    *f = true;
                }
                moved = 1.0;
                continue;
            }
            let d = kn_math::det::hypot(a * wi, b * wj);
            if d.is_nan() || d <= 0.0 {
                continue;
            }
            let (li, lj) = (-a * a * wi / d, -b * b * wj / d);
            moved = moved.max((li - xi).abs() / a).max((lj - xj).abs() / b);
            hold(&mut trial, i, li);
            hold(&mut trial, j, lj);
        }
        let rest = balls.turn(&x, &w);
        if moved <= SLIDE_SETTLED && rest {
            return x;
        }
        balls.hold(&mut trial);
        (x, settled) = solve(&trial);
    }
    let mut terms = terms.to_vec();
    balls.hold(&mut terms);
    stepped(&round, (&terms, x), solve, (residual, diag))
}

/// How many proximal steps [`stepped`] takes at most.
const MAX_STEPS: usize = 256;

/// The pairs of `round` (their rows and semi-axes) carried on from the impulses `x` where turning them against their
/// slips does not settle. Just past the start of a slide a pair's slip `w = r + M λ` is small beside the part its own
/// force makes, and turned straight against it the force swings from one side to the other for ever (a braked tyre's
/// whole grip thrown sideways, first left, then right). Here each force takes the proximal step `λ − ρ w` and is
/// returned to the nearest point of its ellipse, in the axes that make the ellipse a circle: projected gradient steps
/// on the block's convex energy, whose rest point is the same Coulomb's law (Jean and Moreau's projection form,
/// *Comput. Methods Appl. Mech. Engrg.* 177, 1999; Parikh and Boyd, *Proximal Algorithms*, 2014, §4.2). `ρ` starts at
/// one over the pair's own diagonal, enough where no other pair shares its body, and is halved whenever the forces move
/// further than the step before.
fn stepped(
    round: &[Pair],
    (terms, mut x): (&[Terms], Vec<f64>),
    mut solve: impl FnMut(&[Terms]) -> (Vec<f64>, bool),
    (residual, diag): (impl Fn(&[f64]) -> Vec<f64>, &[f64]),
) -> Vec<f64> {
    let at = |v: &[f64], k: usize| v.get(k).copied().unwrap_or(0.0);
    // Each pair's force as a share of its semi-axes, inside the unit circle.
    let within = |[p, q]: [f64; 2]| {
        let n = kn_math::det::hypot(p, q);
        if n > 1.0 { [p / n, q / n] } else { [p, q] }
    };
    let mut trial = terms.to_vec();
    let mut force: Vec<[f64; 2]> = round.iter().map(|&(i, j, a, b)| within([at(&x, i) / a, at(&x, j) / b])).collect();
    let (mut share, mut last) = (1.0, f64::INFINITY);
    for _ in 0..MAX_STEPS {
        kn_body::profile::count("slides: steps", 1);
        for (&(i, j, a, b), f) in round.iter().zip(&force) {
            for (k, value) in [(i, a * f[0]), (j, b * f[1])] {
                if let Some(t) = trial.get_mut(k) {
                    (t.lo, t.hi) = (value, value);
                }
            }
        }
        x = solve(&trial).0;
        let w = residual(&x);
        let mut moved: f64 = 0.0;
        for (&(i, j, a, b), f) in round.iter().zip(force.iter_mut()) {
            let stiff = (a * a * at(diag, i)).max(b * b * at(diag, j));
            if stiff.is_nan() || stiff <= 0.0 {
                continue;
            }
            let rho = share / stiff;
            let next = within([f[0] - rho * a * at(&w, i), f[1] - rho * b * at(&w, j)]);
            moved = moved.max((next[0] - f[0]).abs()).max((next[1] - f[1]).abs());
            *f = next;
        }
        if moved <= SLIDE_SETTLED {
            break;
        }
        if moved > last {
            share *= 0.5;
        }
        last = moved;
    }
    x
}

/// Whether a row is held at one value (a pair returned onto its ellipse).
fn held(trial: &[Terms], k: usize) -> bool {
    trial.get(k).is_some_and(|t| t.lo == t.hi)
}
