//! A projection's blocks on one large free tree, replayed branch by branch (the `monster` spike; decisions §38).
//!
//! Every block's displacement moves the tree's free root, and through it every branch: propagated through the whole
//! tree block by block, scene A-monster's 1,084-link carrier made position projection 6 ms a frame. Here the root's
//! sequence of displacements is kept serial, in the blocks' Gauss-Seidel order, and each is replayed, in order, only
//! on the branches a block reads before it reads them; the rest are caught up in parallel, a window of blocks ahead,
//! and all of them at the end. Within a branch the replay is the outward pass of `kn-articulation`'s `response.rs`
//! followed by `rk4.rs`'s joint displacement, with each ball's pre-move parent frame as `kinematics.rs` takes it: no
//! addition or quaternion product is reassociated, so the joints end bit for bit as propagating each displacement
//! through the whole tree leaves them (Featherstone, *Rigid Body Dynamics Algorithms*, 2008, sections 7.3 and 10.2;
//! Cline & Pai, "Post-stabilization for rigid body simulation with contact and constraints", ICRA 2003).

use super::{Block, Part, Source};
use kn_articulation::{JointPos, Parent, Tree, u_mul, ut};
use kn_body::Sv;
use kn_math::{DQuat, DVec3};
use rayon::prelude::*;

/// A tree replayed so: at least this many links, its free root's children its branches.
const LINKS: usize = 256;
/// And at least this many blocks reaching it.
const BLOCKS: usize = 24;
/// Blocks whose branches are caught up together, in parallel, before they are read.
pub(super) const WINDOW: usize = 12;

/// One root displacement: its spatial change and the root's rotation before it.
struct Event {
    dv: Sv,
    before: DQuat,
}

/// A link of a branch, with its replay state.
struct Node {
    link: usize,
    /// Its parent's place in the branch (`None`: the root).
    parent: Option<usize>,
    q: JointPos,
    dv: Sv,
    rot: DQuat,
    /// Whether a ball below it reads its pre-move frame.
    need_rot: bool,
    /// Its own block's impulse on its joint, pending: at most one, since a branch is caught up just before the block
    /// that gives it one.
    su: DVec3,
}

/// A branch: a child of the root and everything below it, in tree order.
#[derive(Default)]
struct Branch {
    nodes: Vec<Node>,
    /// The events it has replayed.
    through: usize,
    upcoming: bool,
}

impl Branch {
    /// Replays `events` from where it stands.
    fn advance(&mut self, t: &Tree, events: &[Event]) {
        for event in events.get(self.through..).unwrap_or(&[]) {
            for i in 0..self.nodes.len() {
                let (prior, rest) = self.nodes.split_at_mut(i);
                let Some(n) = rest.first_mut() else { continue };
                let Some(link) = t.links.get(n.link) else { continue };
                let dy = &link.dyn_;
                let (p, dv, rot) = match n.parent.and_then(|k| prior.get(k)) {
                    Some(pn) => (pn.link, pn.dv, pn.rot),
                    None => (0, event.dv, event.before),
                };
                let parent_at = t.links.get(p).map_or(dy.at, |l| l.dyn_.at);
                let parent = dv.shift_motion(dy.at - parent_at);
                let dq = dy.dinv * (n.su - ut(&dy.u, parent));
                n.su = DVec3::ZERO;
                n.dv = parent + u_mul(&dy.s, dq);
                // Only a ball, and the ancestors of balls, need a pre-displacement frame.
                if (n.need_rot || matches!(n.q, JointPos::Rot(_)))
                    && let Some((_, desc)) = link.joint.as_ref()
                {
                    let frame = rot * desc.frame_parent;
                    if n.need_rot {
                        let local = match n.q {
                            JointPos::Angle(a) => DQuat::from_rotation_x(a),
                            JointPos::Rot(r) => r,
                            _ => DQuat::IDENTITY,
                        };
                        n.rot = frame * local * desc.frame_child.inverse();
                    }
                    if let JointPos::Rot(r) = n.q {
                        n.q = JointPos::Rot((DQuat::from_scaled_axis(frame.inverse() * dq) * r).normalize());
                    }
                }
                if let JointPos::Angle(a) | JointPos::Travel(a) = &mut n.q {
                    *a += dq.x;
                }
            }
        }
        self.through = events.len();
    }

    /// Writes its joint positions into the tree.
    fn write(&self, t: &mut Tree) {
        for n in &self.nodes {
            if let Some(l) = t.links.get_mut(n.link) {
                l.q = n.q;
            }
        }
    }
}

/// A projection's replay of one tree.
pub(super) struct Replay {
    pub tree: usize,
    branches: Vec<Branch>,
    /// Each link's branch and its place in it.
    place: Vec<(usize, usize)>,
    events: Vec<Event>,
    span: Vec<usize>,
    last: Vec<Source>,
}

impl Replay {
    /// The replay of the largest free tree of `part` that `blocks` reach often enough, if one is worth it: every link
    /// jointed, parents before children.
    pub fn plan(part: &mut Part<'_>, blocks: &[Block]) -> Option<Self> {
        if blocks.len() < BLOCKS {
            return None;
        }
        let (tree, t) = part
            .trees
            .mine_mut()
            // A bushing's slide is the serial projection's alone (`kn-articulation`, `slide.rs`).
            .filter(|(_, t)| t.is_free() && t.links.len() >= LINKS && !t.has_slides())
            .max_by_key(|(_, t)| t.links.len())?;
        if blocks.iter().filter(|b| b.spans.iter().any(|(k, _)| *k == tree)).count() < BLOCKS {
            return None;
        }
        let mut branches = Vec::<Branch>::new();
        let mut place = vec![(0, 0); t.links.len()];
        for (i, l) in t.links.iter().enumerate().skip(1) {
            let Parent::Link(p) = l.parent else { return None };
            l.joint.as_ref()?;
            let (b, parent) = if p == 0 {
                branches.push(Branch::default());
                (branches.len() - 1, None)
            } else {
                let &(b, j) = place.get(p)?;
                (b, Some(j))
            };
            let nodes = &mut branches.get_mut(b)?.nodes;
            *place.get_mut(i)? = (b, nodes.len());
            nodes.push(Node {
                link: i,
                parent,
                q: l.q,
                dv: Sv::ZERO,
                rot: DQuat::IDENTITY,
                need_rot: false,
                su: DVec3::ZERO,
            });
        }
        for branch in &mut branches {
            for j in (0..branch.nodes.len()).rev() {
                let mark = branch
                    .nodes
                    .get(j)
                    .filter(|n| n.need_rot || matches!(n.q, JointPos::Rot(_)))
                    .and_then(|n| n.parent);
                if let Some(pn) = mark.and_then(|p| branch.nodes.get_mut(p)) {
                    pn.need_rot = true;
                }
            }
        }
        Some(Self {
            tree,
            branches,
            place,
            events: Vec::with_capacity(blocks.len()),
            span: Vec::new(),
            last: Vec::new(),
        })
    }

    /// Once a window: brings the branches its blocks read up to the window's start, in parallel. Later events within
    /// the window are replayed on a branch just before a block reads it ([`Replay::before`]).
    pub fn prepare(&mut self, part: &Part<'_>, window: &[Block]) {
        if self.events.is_empty() {
            return;
        }
        for block in window {
            if let Some((_, links)) = block.spans.iter().find(|(k, _)| *k == self.tree) {
                for &i in links.iter().filter(|&&i| i != 0) {
                    if let Some(b) = self.place.get(i).and_then(|&(b, _)| self.branches.get_mut(b)) {
                        b.upcoming = true;
                    }
                }
            }
        }
        let Some(t) = part.trees.get(self.tree) else { return };
        let events = &self.events;
        self.branches.par_iter_mut().for_each(|b| {
            if b.upcoming {
                b.advance(t, events);
                b.upcoming = false;
            }
        });
    }

    /// Brings the branches `block` reads up to date, joint positions written, before it reads them.
    pub fn before(&mut self, part: &mut Part<'_>, block: &Block) {
        let Some((_, links)) = block.spans.iter().find(|(k, _)| *k == self.tree) else { return };
        let Some(t) = part.trees.get_mut(self.tree) else { return };
        if self.events.is_empty() {
            return;
        }
        for &i in links.iter().filter(|&&i| i != 0) {
            if let Some(&(b, 0)) = self.place.get(i)
                && let Some(branch) = self.branches.get_mut(b)
            {
                branch.advance(t, &self.events);
                branch.write(t);
            }
        }
    }

    /// A block's displacement of the tree: its own joints' impulses kept on their branches, the root moved now.
    pub fn push(&mut self, t: &mut Tree, sources: Vec<Source>) {
        t.span(
            sources.iter().map(|s| match *s {
                Source::Joint(i, _) | Source::Link(i, _) => i,
            }),
            &mut self.span,
        );
        // Every branch the sources touch was caught up by `before`; one that was not is caught up here, before the
        // response reads its joints.
        for &i in self.span.iter().filter(|&&i| i != 0) {
            if let Some(branch) = self.place.get(i).and_then(|&(b, _)| self.branches.get_mut(b))
                && branch.through != self.events.len()
            {
                branch.advance(t, &self.events);
                branch.write(t);
            }
        }
        let dv = t.respond(&self.span, &sources);
        for &i in self.span.iter().filter(|&&i| i != 0) {
            if let Some(&(b, k)) = self.place.get(i)
                && let Some(node) = self.branches.get_mut(b).and_then(|br| br.nodes.get_mut(k))
                && let Some(l) = t.links.get(i)
            {
                node.su = l.dyn_.su;
            }
        }
        if let Some(root) = t.links.first_mut() {
            self.events.push(Event { dv, before: root.pose.rotation });
            root.pose.position += dv.lin;
            root.pose.rotation = (DQuat::from_scaled_axis(dv.ang) * root.pose.rotation).normalize();
        }
        t.stale.clear();
        t.stale.resize(t.links.len(), true);
        if let Some(root) = t.stale.first_mut() {
            *root = false;
        }
        self.last = sources;
    }

    /// Replays every branch to the end, in parallel, and writes them; the tree's response scratch is left as the
    /// last block's whole-tree pass leaves it (the state carries it).
    pub fn finish(self, part: &mut Part<'_>) {
        let Self { tree, mut branches, events, last, .. } = self;
        if events.is_empty() {
            return;
        }
        let Some(t) = part.trees.get_mut(tree) else { return };
        let shared: &Tree = t;
        branches.par_iter_mut().for_each(|b| b.advance(shared, &events));
        for b in &branches {
            b.write(t);
        }
        t.propagate(&last);
    }
}
