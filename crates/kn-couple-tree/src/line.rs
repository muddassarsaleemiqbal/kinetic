//! A tree that falls on an overhead line: the wire holds it up as a loaded rope does, and parts.
//!
//! A wire hangs between two poles by its own tension law, which its owner has (`kn_couple_weather::Overhead` for a power line). A
//! stem laid across it at `a` from one pole and `b` from the other, `d` under the line between them, is held up by
//! `F = H d (1/a + 1/b)` less what of the wire's own weight it had there, and the wire is that much longer than it hung:
//! `√(a² + d²) + √(b² + d²)`, measured from the same at rest. Both are exact where it hangs by itself, and for a push deep
//! enough that its own weight counts for little.

use kn_math::{DVec3, det};
use kn_physics::{BodyId, ExternalKind, ExternalRowId, Pose, RowSide, World};
use kn_units::{Meters, Newtons};

use crate::look::onto;
use crate::tree::Tree;

/// How close to a pole a stem has to come to be the pole's matter and not the wire's, a share of the span.
const POLES: f64 = 0.03;
/// The depth the wire's stiffness is read over, m.
const FINE: f64 = 1e-3;

/// What a wire's owner knows of it now: how far its middle hangs under its ends as it is, and its tension with its ends so much
/// further apart than they are.
pub struct Hangs<'a> {
    /// That sag.
    pub sag: Meters,
    /// That tension.
    pub pull: &'a dyn Fn(Meters) -> Newtons,
}

/// A wire between two poles, and the tree on it.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Wire {
    /// Where its poles hold it (world), as high as one another.
    pub ends: [DVec3; 2],
    /// The tension it parts at.
    pub parts: Newtons,
    /// Whether it has.
    pub parted: bool,
    /// Its tension after the last step, and whether a tree has been on it.
    pub tension: Newtons,
    /// Whether one has.
    pub touched: bool,
    /// Where a tree pushes it down: its share of the way along and how far under the line between its ends, m.
    pub bent: Option<(f64, f64)>,
    row: Option<ExternalRowId>,
    /// Whether the stem was over it last step.
    over: bool,
}

/// A stem over a wire.
struct Across {
    body: BodyId,
    /// Where they cross, how far along the wire, m, and how far under the line between its ends the stem's lower side is.
    at: DVec3,
    along: f64,
    depth: f64,
}

impl Wire {
    /// A wire between `ends` that parts at a tension of `parts`.
    #[must_use]
    pub const fn new(ends: [DVec3; 2], parts: Newtons) -> Self {
        let tension = Newtons::new(0.0);
        Self { ends, parts, parted: false, tension, touched: false, bent: None, row: None, over: false }
    }

    /// Its span, m.
    fn span(&self) -> f64 {
        (self.ends[1] - self.ends[0]).length()
    }

    /// How far it hangs at rest, `along` of its span, m, with its middle `sag` down.
    fn rests(&self, along: f64, sag: f64) -> f64 {
        let share = along / det::max(self.span(), 1e-6);
        4.0 * sag * share * (1.0 - share)
    }

    /// What holds up a stem `depth` down `along` it, N, and its tension there.
    fn holds(&self, along: f64, depth: f64, hangs: &Hangs<'_>) -> [f64; 2] {
        let (a, b, rest) = (along, self.span() - along, self.rests(along, hangs.sag.value()));
        let path = |d: f64| det::hypot(a, d) + det::hypot(b, d);
        let still = (hangs.pull)(Meters::ZERO).value();
        let tension = (hangs.pull)(Meters::new(path(depth) - path(rest))).value();
        let each = 1.0 / a + 1.0 / b;
        [(tension * depth - still * rest) * each, tension]
    }

    /// Where the tree's stem crosses the upright plane it hangs in.
    fn crossed(&self, tree: &Tree, world: &World) -> Option<Across> {
        let (body, axes, [low, high]) = tree.lies(world)?;
        let along = (self.ends[1] - self.ends[0]) / det::max(self.span(), 1e-6);
        let square = along.cross(DVec3::Y);
        let [foot, tip] = [low, high].map(|up| axes.transform_point(DVec3::Y * up));
        let [from, to] = [foot, tip].map(|p| (p - self.ends[0]).dot(square));
        if from * to >= 0.0 {
            return None;
        }
        let share = from / (from - to);
        let at = foot + (tip - foot) * share;
        let run = (at - self.ends[0]).dot(along);
        let radius = 0.5 * tree.planted.stem.width(Meters::new(low + (high - low) * share)).value();
        let clear = POLES * self.span();
        let depth = self.ends[0].y - (at.y - radius);
        (clear..self.span() - clear).contains(&run).then_some(Across { body, at, along: run, depth })
    }

    /// Before a step: sets what holds `tree` up, where that lies on it as it `hangs`. False where the world refused it.
    pub fn before(&mut self, world: &mut World, tree: &Tree, hangs: &Hangs<'_>) -> bool {
        if self.parted {
            return true;
        }
        let crossed = self.crossed(tree, world);
        let over = crossed.as_ref().is_some_and(|c| c.depth <= self.rests(c.along, hangs.sag.value()));
        // A stem that comes from below, or already lies under it, is not on it.
        let on = crossed.filter(|_| !over && (self.over || self.row.is_some()));
        self.over = over;
        let Some(Across { body, at, along, depth }) = on else {
            self.off(world);
            self.tension = (hangs.pull)(Meters::ZERO);
            return true;
        };
        self.touched = true;
        self.bent = Some((along / self.span(), depth));
        let [holds, tension] = self.holds(along, depth, hangs);
        let [more, _] = self.holds(along, depth + FINE, hangs);
        self.tension = Newtons::new(tension);
        let (holds, k) = (det::max(holds, 0.0), det::max((more - holds) / FINE, 1.0));
        let side = [RowSide::Body { body, force: DVec3::Y, point: at, moment: DVec3::ZERO }];
        let most = 1.0e9;
        let kind = ExternalKind::Compliant { stiffness: k, damping: 0.0, position: -holds / k, least: 0.0, most };
        match self.row {
            Some(row) => world.set_external_row_sides(row, &side) && world.set_external_row(row, kind),
            None => {
                self.row = world.add_external_row(&side, kind).ok();
                self.row.is_some()
            }
        }
    }

    /// After a step: whether it parts now.
    pub fn after(&mut self, world: &mut World) -> bool {
        if self.parted || self.tension.value() <= self.parts.value() {
            return false;
        }
        self.off(world);
        self.parted = true;
        self.tension = Newtons::new(0.0);
        true
    }

    /// Takes its hold on the tree away.
    fn off(&mut self, world: &mut World) {
        self.bent = None;
        if let Some(row) = self.row.take() {
            let _ = world.remove_external_row(row);
        }
    }
}

impl Tree {
    /// Its body, its own axes in the world and from where to where up them its stem goes, m, once it has one.
    pub(crate) fn lies(&self, world: &World) -> Option<(BodyId, Pose, [f64; 2])> {
        let (body, axes, from) = self.body_axes()?;
        Some((body, onto(world.pose(body)?, &axes), [from.value(), self.planted.stem.height.value()]))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A wire that keeps its tension, 60 m between poles, its middle 1 m down: it holds nothing up where it hangs, and 2 m under
    /// that at its middle `H (d − 1) · 4 / L`.
    #[test]
    fn a_wire_of_one_tension_holds_as_a_loaded_string() {
        let wire = Wire::new([DVec3::Y * 8.0, DVec3::new(60.0, 8.0, 0.0)], Newtons::new(1e4));
        let hangs = Hangs { sag: Meters::new(1.0), pull: &|_| Newtons::new(3_000.0) };
        assert!(wire.holds(30.0, 1.0, &hangs)[0].abs() < 1e-9);
        assert!((wire.holds(30.0, 3.0, &hangs)[0] - 3_000.0 * 2.0 * 4.0 / 60.0).abs() < 1e-9);
        assert!(wire.holds(10.0, wire.rests(10.0, 1.0), &hangs)[0].abs() < 1e-9);
    }
}
