//! The contact rows of a part all at once, by which points bear and which of those slide ([`super`], decisions §1370).
//!
//! Most of what stands, stands still: a boot's corners bear and none of them slides. Sweeping such a set to rest took every
//! sweep it was given, since its rows all but repeat one another, and since they do not quite: four corners of a rigid sole
//! whose anchors were each set down at their own time ask for velocities 1e-7 m/s apart, which no motion of the sole gives,
//! and the sweeps push them against one another for ever. But which rows bear is known, or nearly, and with that the rest is
//! one linear system over the bearing normals and the friction of the points that stick, `(W + Γ) λ = −(v₀ + b)`, `v₀` the
//! velocities without them. So it is solved whole, by Newton's method on the contact's own law with its jumps (Alart and
//! Curnier, "A mixed formulation for frictional contact problems prone to Newton like solution methods", *Computer Methods in
//! Applied Mechanics and Engineering* 92, 1991): a point bears where its normal, pushed by what its velocity asks, still
//! pushes; it sticks where its friction, pushed so, is within its cone, and otherwise slides, its friction on the cone and
//! along that push, which turns with its slip. The set stands when the answer gives it back. Where it does not in a few
//! rounds, the sweeps go on from where the rows stood.
//!
//! The rows of one sole are dependent, and their answer is not unique. A small compliance chooses: a point's friction yields
//! by a hundred-thousandth of its response, in inverse proportion to what it bears, as the asperities of a face do (Mindlin,
//! "Compliance of elastic bodies in contact", *J. Appl. Mech.* 16, 1949), so that a load along the ground is shared as the
//! weight is, and anchors 1e-7 m/s apart hold one another by next to nothing.

use kn_math::det::max;

use super::onto::{Gives, NONE, Onto, Six};
use super::{Near, Point, What};
use crate::part::Part;
use crate::rows::Row;

/// The most times it is solved.
const ROUNDS: usize = 12;
/// The compliance of a normal beside its own softness, of the rows' mean response: what keeps rows that repeat one another
/// from being singular.
const SHARE: f64 = 1e-6;
/// A point's friction's, where it bears as much as the most loaded.
const YIELDS: f64 = 1e-5;
/// The share of the most loaded point's load below which a point's friction yields no more.
const LIGHT: f64 = 1e-2;
/// How far past its cone a point's friction may stand for it to be taken for stuck, and how far a sliding one's may be from
/// the way it was taken to push, of the cone's own size.
const PAST: f64 = 1e-6;

/// What a point does.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Does {
    /// It bears nothing.
    Nothing,
    /// It is held by as much as it may be, one way or the other: a grip that slips.
    All(f64),
    /// It bears, and its friction holds, or is not asked for.
    Holds,
    /// It bears and slides: the way its friction pushes, and how much of a change across that way turns it.
    Slides([f64; 2], f64),
}

/// A point: its normal's row and that row's compliance, its first friction row, how many it has, their compliance, and its
/// coefficient.
#[derive(Clone, Copy, Debug)]
struct At {
    normal: usize,
    give: f64,
    k: usize,
    rubs: usize,
    yields: f64,
    mu: f64,
    does: Does,
    /// Of a row that is no contact but a joint's stop or a grip ([`What::Held`]), the least and the most it may push.
    held: Option<(f64, f64)>,
}

/// Where the rows stand between two rounds: each one's impulse, its velocity with what its position adds, and that without the
/// rows solved here.
#[derive(Clone, Debug)]
struct Stand {
    to: Vec<f64>,
    v: Vec<f64>,
    free: Vec<f64>,
}

/// What a solve writes in, kept from round to round: the rows' compliances on the coordinates and their impulse.
#[derive(Debug, Default)]
struct Room {
    k: Gives,
    f: Vec<Six>,
}

fn get(of: &[f64], k: usize) -> f64 {
    of.get(k).copied().unwrap_or_default()
}

fn set(of: &mut [f64], k: usize, to: f64) {
    if let Some(slot) = of.get_mut(k) {
        *slot = to;
    }
}

impl At {
    /// Its rows that are solved here.
    fn rows(&self) -> impl Iterator<Item = usize> + use<> {
        core::iter::once(self.normal).chain(self.k..self.k + self.rubs)
    }

    /// What it does next, by what its rows would push with what each one's velocity asks of it alone.
    fn next(&self, onto: &Onto, stand: &Stand) -> Does {
        let gives = onto.own(self.normal) + self.give;
        if let Some((lo, hi)) = self.held {
            let was = get(&stand.to, self.normal);
            let to = was - (get(&stand.v, self.normal) + self.give * was) / gives;
            return match (to <= lo, to >= hi) {
                (false, false) => Does::Holds,
                (true, _) if lo == 0.0 => Does::Nothing,
                (true, _) => Does::All(lo),
                _ => Does::All(hi),
            };
        }
        let bears = if gives > 0.0 {
            -(get(&stand.v, self.normal) - (gives - self.give) * get(&stand.to, self.normal))
        } else {
            0.0
        };
        let (bears, limit) = (bears > 0.0, self.mu * bears / gives);
        if !bears {
            return Does::Nothing;
        }
        if self.rubs == 0 {
            return Does::Holds;
        }
        let most = (self.k..self.k + self.rubs).map(|k| onto.own(k)).fold(0.0, max);
        // A sliding point's answer goes along the tangent of its cone: it is taken from the cone itself.
        let has = (self.k..self.k + self.rubs).map(|k| get(&stand.to, k)).fold(0.0, |s, x| s + x * x).sqrt();
        let onto = if matches!(self.does, Does::Slides(..)) && has > limit { limit / has } else { 1.0 };
        let asks = |k: usize| {
            let lacks = if most > 0.0 { (get(&stand.v, k) + self.yields * get(&stand.to, k)) / most } else { 0.0 };
            get(&stand.to, k) * onto - lacks
        };
        let (one, two) = (asks(self.k), if self.rubs > 1 { asks(self.k + 1) } else { 0.0 });
        let size = (one * one + two * two).sqrt();
        if size > limit * (1.0 + PAST) { Does::Slides([one / size, two / size], limit / size) } else { Does::Holds }
    }

    /// Whether it does as it was taken to.
    fn keeps(&self, does: Does) -> bool {
        match (self.does, does) {
            (Does::Slides(a, _), Does::Slides(b, _)) => max((a[0] - b[0]).abs(), (a[1] - b[1]).abs()) <= PAST,
            (a, b) => a == b,
        }
    }
}

impl Near {
    /// Row `k`'s target, the velocity its position adds.
    fn target(&self, k: usize) -> f64 {
        match self.points.get(k).map(|p| p.what) {
            Some(What::Normal { b, .. } | What::Friction { b, .. }) => b,
            Some(What::Held(t)) => t.r,
            _ => 0.0,
        }
    }

    /// Puts row `k` where a solve of all the rows left it: at the impulse `to`, moving at `v` with its target.
    fn stand_at(&mut self, k: usize, to: f64, v: f64) {
        let v = v - self.target(k);
        let (Some(p), Some(pushed), Some(slot)) = (self.points.get_mut(k), self.pushed.get_mut(k), self.v.get_mut(k))
        else {
            return;
        };
        *slot = v;
        if to != p.lambda {
            *pushed += to - p.lambda;
            p.lambda = to;
            p.moved = true;
        }
    }
}

/// How stiff a sliding point's friction is across the way it pushes. With `d` that way, `L` its cone and `z` its friction pushed by what
/// its velocity asks, all as they were, its friction is `μ λₙ d + (L / |z|) (1 − d dᵀ) z`, `z` now that of the answer: across `d` a
/// compliance like any other's.
fn across(onto: &Onto, p: &At, turns: f64) -> f64 {
    if p.rubs < 2 {
        return 0.0;
    }
    let most = (p.k..p.k + p.rubs).map(|k| onto.own(k) + p.yields).fold(0.0, max);
    turns / (most * (1.0 - turns) + turns * p.yields)
}

/// Solves the points' rows whole, each as it is taken to do; false where they are singular (`onto.rs`).
fn solve_whole(onto: &Onto, stand: &mut Stand, points: &[At], room: &mut Room) -> bool {
    let Room { k: gives, f } = room;
    stand.v.clone_from(&stand.free);
    // What moves them is what is left without them, and with those that push all they may.
    f.clear();
    f.resize(onto.sixes(), NONE);
    let mut fixed = false;
    for p in points {
        p.rows().for_each(|k| set(&mut stand.to, k, 0.0));
        if let Does::All(to) = p.does {
            set(&mut stand.to, p.normal, to);
            onto.push(f, p.normal, to);
            fixed = true;
        }
    }
    if fixed {
        onto.read_all(&mut stand.v, f);
    }
    f.fill(NONE);
    onto.clear(gives);
    for p in points {
        let of = (p.normal, 1.0 / p.give, get(&stand.v, p.normal));
        let mut push = |(k, by): (usize, f64), (from, stiff, v): (usize, f64, f64)| {
            onto.outer(gives, (k, from), by * stiff);
            onto.push(f, k, -by * stiff * v);
        };
        match p.does {
            Does::Nothing | Does::All(_) => {}
            Does::Holds => {
                push((p.normal, 1.0), of);
                for k in p.k..p.k + p.rubs {
                    push((k, 1.0), (k, 1.0 / p.yields, get(&stand.v, k)));
                }
            }
            Does::Slides(way, turns) => {
                push((p.normal, 1.0), of);
                let stiff = across(onto, p, turns);
                let (rows, over) = ([p.k, p.k + 1], [-way[1], way[0]]);
                if stiff > 0.0 {
                    for (&k, &e) in rows.iter().zip(&over).take(p.rubs) {
                        for (&l, &o) in rows.iter().zip(&over).take(p.rubs) {
                            push((k, e * o), (l, stiff, get(&stand.v, l)));
                        }
                    }
                }
                // Its friction by what it bears.
                let (_, borne, v) = of;
                let rubs = || rows.iter().zip(&way).take(p.rubs).map(|(&k, d)| (k, p.mu * d * borne));
                onto.slide(gives, p.normal, rubs());
                rubs().for_each(|(k, by)| onto.push(f, k, -by * v));
            }
        }
    }
    if !onto.solve(gives, f) {
        return false;
    }
    onto.read_all(&mut stand.v, f);
    for p in points {
        let bears = -get(&stand.v, p.normal) / p.give;
        match p.does {
            Does::Nothing | Does::All(_) => {}
            Does::Holds => {
                set(&mut stand.to, p.normal, bears);
                (p.k..p.k + p.rubs).for_each(|k| set(&mut stand.to, k, -get(&stand.v, k) / p.yields));
            }
            Does::Slides(way, turns) => {
                set(&mut stand.to, p.normal, bears);
                let over = [-way[1], way[0]];
                let slips: f64 = over.iter().enumerate().take(p.rubs).map(|(i, e)| e * get(&stand.v, p.k + i)).sum();
                let side = -across(onto, p, turns) * slips;
                for (i, (d, e)) in way.iter().zip(over).enumerate().take(p.rubs) {
                    set(&mut stand.to, p.k + i, p.mu * bears * d + side * e);
                }
            }
        }
    }
    true
}

/// Solves `points`, the rows of `near` that push, as `onto` has them; false, with nothing moved, where they do not come to stand.
fn stand_on(near: &mut Near, onto: &Onto, points: &mut [At]) -> bool {
    let n = near.points.len();
    let mut stand = Stand {
        to: near.points.iter().map(|p| p.lambda).collect(),
        v: (0..n).map(|k| near.velocity(k) + near.target(k)).collect(),
        free: Vec::new(),
    };
    // Their velocities without what they push now.
    let mut room = Room::default();
    room.f.resize(onto.sixes(), NONE);
    for k in points.iter().flat_map(At::rows) {
        onto.push(&mut room.f, k, -get(&stand.to, k));
    }
    stand.free.clone_from(&stand.v);
    onto.read_all(&mut stand.free, &room.f);
    let contacts = n - points.iter().filter(|p| p.held.is_some()).count();
    let sum: f64 = (0..contacts).map(|k| onto.own(k)).sum();
    let mean = sum / f64::from(u32::try_from(contacts.max(1)).unwrap_or(1));
    for p in points.iter_mut() {
        p.give += SHARE * if p.held.is_some() { onto.own(p.normal) } else { mean };
        p.does = p.next(onto, &stand);
    }
    for round in 0..ROUNDS {
        // Shared by the loads as they were, and as they are once that is known.
        if round < 2 {
            let borne = points.iter().filter(|p| p.held.is_none());
            let most = borne.fold(0.0, |most, p| max(most, get(&stand.to, p.normal)));
            for p in points.iter_mut().filter(|p| p.held.is_none()) {
                let yields = YIELDS * mean * most / max(get(&stand.to, p.normal), LIGHT * most);
                p.yields = if yields.is_finite() { yields } else { YIELDS * mean / LIGHT };
            }
        }
        if !solve_whole(onto, &mut stand, points, &mut room) {
            return false;
        }
        let mut same = true;
        for p in points.iter_mut() {
            let does = p.next(onto, &stand);
            same &= p.keeps(does);
            p.does = does;
        }
        if same {
            for (k, (to, v)) in stand.to.iter().zip(&stand.v).enumerate() {
                near.stand_at(k, *to, *v);
            }
            return true;
        }
    }
    false
}

impl Part<'_> {
    /// Solves the contact rows, with their `friction` or their normals alone; false, with nothing moved, where the points that
    /// bear, or those that slide, do not come to stand.
    pub(super) fn stand(&mut self, rows: &mut [Row], near: &mut Near, friction: bool) -> bool {
        let n = near.points.len();
        if near.points.iter().any(|p| matches!(p.what, What::Loose { .. })) {
            return false;
        }
        let mut points = self.bearing(rows, near, friction);
        // The rows that stand on a few bodies, by those; else each for itself.
        let onto = near.among.onto.take().unwrap_or_else(|| Onto::plain(n, near.matrix()));
        let stood = stand_on(near, &onto, &mut points);
        near.among.onto = (near.among.beside == 0).then_some(onto);
        stood
    }

    /// The points whose normals are solved, with their friction or without.
    fn bearing(&mut self, rows: &mut [Row], near: &mut Near, friction: bool) -> Vec<At> {
        let mut points: Vec<At> = Vec::with_capacity(near.points.len() / 3);
        let bears = |k, give, held| At { normal: k, give, k, rubs: 0, yields: 0.0, mu: 0.0, does: Does::Nothing, held };
        for k in 0..near.points.len() {
            match near.points.get(k).map(|p| (p.what, p.mass)) {
                Some((What::Normal { .. }, mass)) if mass != 0.0 => {
                    let mass = self.weigh(rows, near, k);
                    let Some(Point { what: What::Normal { soft, .. }, .. }) = near.points.get(k) else { continue };
                    let scale = mass * soft.mass_scale;
                    if scale > 0.0 {
                        points.push(bears(k, soft.impulse_scale / scale, None));
                    }
                }
                Some((What::Held(t), mass)) if mass > 0.0 => points.push(bears(k, t.soft, Some((t.lo, t.hi)))),
                Some((What::Friction { normal, mu, .. }, _)) if friction && mu > 0.0 => {
                    if let Some(p) = points.iter_mut().rev().find(|p| p.normal == normal) {
                        (p.k, p.mu) = if p.rubs == 0 { (k, mu) } else { (p.k, p.mu) };
                        p.rubs += 1;
                    }
                }
                _ => {}
            }
        }
        points
    }
}
