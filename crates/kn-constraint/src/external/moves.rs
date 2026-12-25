//! An external row carried on through a substep: to where the biased pass moves it, and to where the projection left it.
//! The rows are read side by side, an island's together, and what they moved their entries by is put down after, in their order.

use rayon::prelude::*;

use super::{At, base, holds_in_projection, moved_on, spring_force};
use crate::Scene;
use crate::home::islands_a_task;
use crate::rows::{Kind, Owner, Row, Side};
use crate::view::View;
use kn_articulation::ExternalKind;

impl Scene<'_> {
    /// Moves each external row's gap or position on to where the substep leaves it, `c + h J v` at the velocities the
    /// positions are about to be moved with (after the biased pass), with the free motion's drift in `c` (`drift.rs`),
    /// so it follows its sides as the joints' coordinates do. Read from `h J v` alone, a free body's spring missed the
    /// free motion's own travel and held a 62.8 kg cube 16 mm short of its `m g / k`.
    /// The row keeps that end for the relaxing pass. Each series row's carcass is carried on with it (`series::carry`).
    ///
    /// A rigid row on joints' coordinates alone that bound its sides here is held there by the projection too
    /// (`holds_in_projection`).
    ///
    /// The rows are read side by side, an island's together, and what they moved their entries by put down after.
    pub(crate) fn move_externals(&mut self, rows: &mut [Vec<Row>], h: f64) {
        self.settle_trees();
        let (scene, grain) = (&*self, islands_a_task(rows));
        let moved: Vec<Vec<_>> = rows
            .par_iter_mut()
            .with_min_len(grain)
            .map(|rows| {
                let tied = crate::block::coulomb::used(rows, h);
                let mut moved: Vec<_> = rows.iter_mut().filter_map(|row| moved_external(scene, row, h)).collect();
                for (ei, share) in tied {
                    let its = moved.iter_mut().find(|(e, ..)| *e == ei).and_then(|(_, _, on)| on.as_mut());
                    if let Some(on) = its {
                        on.used = Some(share);
                    }
                }
                moved
            })
            .collect();
        let mut carried = Vec::new();
        for (ei, to, on) in moved.into_iter().flatten() {
            if let Some(e) = self.externals.get_mut(ei) {
                e.moved = to;
            }
            carried.extend(on);
        }
        let mut stuck = crate::series::carry(self.externals, &carried, h);
        stuck.sort_unstable();
        if carried.is_empty() {
            return;
        }
        for row in rows.iter_mut().flatten() {
            if let (Owner::External(ei), Kind::External { stuck: held, .. }) = (row.owner, &mut row.kind) {
                *held = stuck.binary_search(&ei).is_ok();
            }
        }
    }

    /// Gives every tree's links the velocities its pending impulses leave them, for them to be read side by side.
    fn settle_trees(&mut self) {
        if self.trees.iter().any(kn_articulation::Tree::is_pushed) {
            self.trees.iter_mut().for_each(kn_articulation::Tree::flush);
        }
    }

    /// Reads each external row on joints' coordinates alone where the substep's projection left its joints (a
    /// coupling's, a stop's or a loop's, `project.rs`): its position at the substep's start and its joints' travel
    /// since, `start + Σ jₓ (q − q_start)`, both its carried position and the end its spring is read at while relaxing.
    /// Moved on by `h J v` alone, it missed what the projection moved its joints by: a spring across a shaft in a ratio
    /// coupling read its twist short by the coupling's share of each substep's correction, which built up over the
    /// steps, and a stop on a coupled shaft read a gap the coupling had taken (issue #114). A row with a body's side
    /// has no coordinate to read its travel from: where the loops' and couplings' projection moved its bodies, its end
    /// was read again after it ([`Part::external_moves`]), and the difference goes to its move and, while its tread
    /// holds, to its carcass.
    pub(crate) fn measure_externals(&mut self, rows: &mut [Vec<Row>], h: f64) {
        // A row along a line between two bodies finds which way it lies, and keeps it.
        let lined = self.lone.roster.told && self.externals.iter().any(|e| e.line.is_some());
        let places: Vec<Vec<Option<f64>>> = if lined {
            let mut place = |row: &Row| match row.owner {
                Owner::External(ei) => self.line_place(ei),
                _ => None,
            };
            rows.iter().map(|rows| rows.iter().map(&mut place).collect()).collect()
        } else {
            Vec::new()
        };
        let (scene, grain) = (&*self, islands_a_task(rows));
        let moved: Vec<Vec<_>> = rows
            .par_iter_mut()
            .with_min_len(grain)
            .enumerate()
            .map(|(i, rows)| {
                let line = |k: usize| places.get(i).and_then(|p| *p.get(k)?);
                rows.iter_mut()
                    .enumerate()
                    .filter_map(|(k, row)| measured_external(scene, row, (line(k), None), h))
                    .collect()
            })
            .collect();
        for (ei, moved, shift) in moved.into_iter().flatten() {
            if let Some(e) = self.externals.get_mut(ei) {
                e.moved = moved;
                if let (Some(shift), ExternalKind::Series { deflection, .. }) = (shift, &mut e.kind) {
                    *deflection += shift;
                }
            }
        }
    }
}

/// Moves external row `row` on ([`Scene::move_externals`]): its entry, how far that stands moved then, and what carries on
/// its carcass if it is a series row. None for any other row.
pub(crate) fn moved_external(
    view: &impl View,
    row: &mut Row,
    h: f64,
) -> Option<(usize, f64, Option<crate::series::Carried>)> {
    let Owner::External(ei) = row.owner else { return None };
    let e = view.externals().get(ei)?;
    let rate = external_rate(view, row, Some(h));
    let on_coordinates = view.coordinate_travel(row).is_some();
    let moved = e.moved + h * rate;
    let at_end = base(e.kind) + moved;
    let lambda = row.lambda;
    let Kind::External {
        kind, start, was, curve, end, spring, gives, turns, saturated, mean, whole, hold, stuck, ..
    } = &mut row.kind
    else {
        return Some((ei, moved, None));
    };
    let carried = matches!(e.kind, ExternalKind::Series { .. }).then(|| crate::series::Carried {
        row: ei,
        end: if *whole { lambda } else { 2.0 * lambda - row.held },
        curve: *curve,
        travel: h * rate,
        used: None,
    });
    *stuck = false;
    *end = Some(at_end);
    let at = At {
        c: row.c,
        start: *start,
        was: *was,
        curve: *curve,
        spring: None,
        held: if h > 0.0 { row.held / h } else { 0.0 },
        gives: *gives,
        turns: false,
        saturated: *saturated,
        mean: *mean,
        whole: *whole,
    };
    *spring = spring_force(*kind, &at, lambda, h, (rate, at_end));
    // It goes on at `2 u − u₀` where the positions went at the mean rate `u`; and one whose force
    // is its mean may ring in its place too, its force turning about as its rate does.
    *turns = *was * (2.0 * rate - *was) < 0.0 || *mean && *start * (*start + h * rate) < 0.0;
    // Where something else turned it round, a gear that took up its first rate, the mean of that rate and
    // the one it leaves is not the one its place went by: its damper pushed it on, 335 kJ from 228
    // (decisions §1303). It then reads the mean of the rate it went by and the one it leaves.
    if *mean && *was * rate < 0.0 {
        *was = rate;
    }
    let v = if h > 0.0 { rate - (row.c - *start) / h } else { rate };
    *hold = on_coordinates && holds_in_projection(kind, &at, lambda, h, v);
    Some((ei, moved, carried))
}

/// Reads external row `row` where it is now ([`Scene::measure_externals`]), at `line` if it lies along one, its entry `moved` so far (as
/// it says itself, if it was put down there): its entry, how far that stands moved then, and how far its carcass goes with it.
pub(crate) fn measured_external(
    view: &impl View,
    row: &mut Row,
    (line, moved): (Option<f64>, Option<f64>),
    h: f64,
) -> Option<(usize, f64, Option<f64>)> {
    let Owner::External(ei) = row.owner else { return None };
    let e = view.externals().get(ei)?;
    let travelled = |row: &Row| match row.kind {
        Kind::External { start, .. } => view.coordinate_travel(row).map(|travel| start + travel),
        _ => None,
    };
    let Some(at) = line.or_else(|| travelled(row)) else {
        let Kind::External { end: Some(at), stuck, .. } = row.kind else { return None };
        let moved = moved.unwrap_or(e.moved);
        let shift = at - (base(e.kind) + moved);
        return Some((ei, moved + shift, stuck.then_some(shift)));
    };
    let Kind::External { kind, start, curve, end, spring, gives, mean, .. } = &mut row.kind else { return None };
    *curve += end.map_or(0.0, |end| at - end);
    if let (Some(force), Some(was)) = (spring.as_mut(), *end) {
        *force = moved_on(*force, *kind, (*mean, *gives, h), *start, (was, at));
    }
    *end = Some(at);
    Some((ei, at - base(e.kind), None))
}

/// A row's `J v` now, on trees with no impulses pending ([`Scene::settle_trees`]); over a substep `h`, its true rate, with the
/// free motion's travel beyond `h J v` (`Kind::External`).
pub(crate) fn external_rate(view: &impl View, row: &Row, h: Option<f64>) -> f64 {
    let mut v = match (row.kind, h) {
        (Kind::External { start, .. }, Some(h)) if h > 0.0 => (row.c - start) / h,
        _ => 0.0,
    };
    let link_of = |tree: usize, link: usize| view.tree(tree).and_then(|t| t.links.get(link));
    for s in &row.sides {
        v += match *s {
            Side::Still => 0.0,
            Side::Body { tree, link, j, .. } => link_of(tree, link).map_or(0.0, |l| l.v.dot(j)),
            Side::Dof { tree, link, j } => link_of(tree, link).map_or(0.0, |l| l.qd.dot(j)),
        };
    }
    v
}
