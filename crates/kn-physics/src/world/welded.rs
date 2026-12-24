//! The loads of the welds inside composite links (`composite.rs`), from each composite's motion by tree statics
//! (`kn-articulation`, `Tree::weld_forces`).

use rayon::prelude::*;

use super::World;
use kn_articulation::{JointPlace, Parent, Tree};
use kn_body::Pose;
use kn_structure::JointLoad;

impl World {
    /// Every weld inside an awake composite link, with its load over the last substep of `h`, after the trees'
    /// transmitted forces are found (`read_loads`).
    pub(super) fn welded_loads(&self, h: f64) -> Vec<(usize, JointLoad)> {
        // The general solver's trees, and the composites the packed solver stepped whole (`kn-constraint`,
        // `lone_finish`, leaves their links as the general solver does for the readout).
        let general = self.general_mask();
        let packed = |ti: usize| self.lone.index.get(ti).is_some_and(|&i| i != kn_constraint::STILL);
        // The trees with welds, gathered first so the pass is split over them alone (`readout::general_awake`).
        let welded: Vec<&Tree> = self
            .trees
            .iter()
            .zip(&general)
            .enumerate()
            .filter(|(ti, (t, g))| {
                (**g || packed(*ti) || (t.rigid && t.is_fixed_world()))
                    && !t.asleep
                    && t.links.iter().any(|l| !l.riders.is_empty())
            })
            .map(|(_, (t, _))| t)
            .collect();
        welded.into_par_iter().flat_map_iter(|t| self.tree_weld_loads(t, h)).collect()
    }

    /// One tree's welds' loads, composite by composite.
    pub(super) fn tree_weld_loads(&self, t: &Tree, h: f64) -> Vec<(usize, JointLoad)> {
        // The links hanging from each composite, each with the rider its joint's parent body is.
        let mut children: Vec<Vec<(usize, usize)>> = vec![Vec::new(); t.links.len()];
        for (k, l) in t.links.iter().enumerate() {
            let (Parent::Link(p), Some((j, _))) = (l.parent, l.joint) else { continue };
            let rider = self.joints.get(j).and_then(|e| self.bodies.get(e.parent)).and_then(|b| b.rider);
            if let (Some(r), Some(list)) = (rider, children.get_mut(p)) {
                list.push((k, r.index));
            }
        }
        let g = self.settings.gravity;
        let mut out = Vec::new();
        for (li, l) in t.links.iter().enumerate() {
            if l.riders.is_empty() {
                continue;
            }
            let forces = t.weld_forces(li, g, h, children.get(li).map_or(&[][..], Vec::as_slice));
            for (r, f) in l.riders.iter().zip(forces) {
                let Some((weld, _)) = r.weld else { continue };
                let Some(e) = self.joints.get(weld) else { continue };
                if !matches!(e.place, JointPlace::Welded { .. }) {
                    continue;
                }
                // The child side's joint frame, where a tree joint's load is given (`readout.rs`).
                let frame = l.pose.compose(&r.offset).compose(&Pose::new(e.desc.anchor_child, e.desc.frame_child));
                let p = frame.position - l.dyn_.at;
                let inv = frame.rotation.inverse();
                out.push((weld, JointLoad { force: inv * f.lin, moment: inv * (f.ang - p.cross(f.lin)) }));
            }
        }
        out
    }
}
