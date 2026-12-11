//! A large tree split into a trunk and branches, so its articulated-body passes run branch by branch on the thread
//! pool.
//!
//! A branch is a subtree of at most [`BRANCH`] links hanging from the trunk; the trunk is every link whose subtree is
//! larger. An outward pass (root to leaves) takes the trunk first, then every branch side by side, each link reading
//! its parent's result: from the trunk, or from earlier in its own branch. An inward pass (leaves to root) takes the
//! branches first, then the trunk. Each link's arithmetic is the serial pass's, and a link sums its children's
//! contributions itself, in descending index as the serial pass added them, so the results are the same bit for bit
//! on any number of threads. Independent subtrees are what Featherstone's divide-and-conquer articulated-body
//! algorithm runs in parallel ("A divide-and-conquer articulated-body algorithm for parallel O(log n) calculation of
//! rigid-body dynamics", *Int. J. Robotics Research* 18(9), 1999); here the subtrees are the tree's own branches and
//! the trunk's recursion stays serial.

use rayon::prelude::*;

use crate::{Link, Parent};

/// The most links a branch holds.
const BRANCH: usize = 128;
/// Trees with fewer links run every pass serially: handing out tasks would cost more than it saves.
const PARALLEL_FROM: usize = 256;

/// The split, valid for the parents it was made from.
#[derive(Clone, Debug, Default)]
pub struct Branches {
    parents: Vec<Parent>,
    /// Trunk links, ascending.
    trunk: Vec<usize>,
    /// Each branch's links, ascending.
    branches: Vec<Vec<usize>>,
    /// Each link's branch and place in it (`usize::MAX` for the trunk).
    place: Vec<(usize, usize)>,
    /// Each link's children, descending.
    children: Vec<Vec<usize>>,
}

impl Branches {
    /// The split for `links`, kept from the last call while their parents are unchanged.
    pub(crate) fn update(&mut self, links: &[Link]) {
        let same = self.parents.len() == links.len() && self.parents.iter().zip(links).all(|(p, l)| *p == l.parent);
        if same {
            return;
        }
        let n = links.len();
        self.parents = links.iter().map(|l| l.parent).collect();
        let mut size = vec![1_usize; n];
        let mut children = vec![Vec::new(); n];
        for (i, l) in links.iter().enumerate().rev() {
            if let Parent::Link(p) = l.parent
                && p < i
            {
                let s = size.get(i).copied().unwrap_or(1);
                if let Some(x) = size.get_mut(p) {
                    *x += s;
                }
                if let Some(c) = children.get_mut(p) {
                    c.push(i);
                }
            }
        }
        self.children = children;
        self.trunk.clear();
        self.branches.clear();
        self.place = vec![(usize::MAX, 0); n];
        for (i, l) in links.iter().enumerate() {
            let in_trunk = n < PARALLEL_FROM || size.get(i).copied().unwrap_or(0) > BRANCH;
            let parent_branch = match l.parent {
                Parent::Link(p) => self.place.get(p).map_or(usize::MAX, |b| b.0),
                _ => usize::MAX,
            };
            let branch = if in_trunk {
                usize::MAX
            } else if parent_branch == usize::MAX {
                self.branches.push(Vec::new());
                self.branches.len() - 1
            } else {
                parent_branch
            };
            match self.branches.get_mut(branch) {
                Some(b) => {
                    b.push(i);
                    if let Some(x) = self.place.get_mut(i) {
                        *x = (branch, b.len() - 1);
                    }
                }
                None => self.trunk.push(i),
            }
        }
    }

    /// Whether the tree has branches to run side by side.
    pub(crate) fn parallel(&self) -> bool {
        self.branches.len() > 1 && std::env::var_os("KN_SERIAL").is_none()
    }

    /// Runs `one` for every link from the root out: `one(i, parent)` is link `i`'s result given its parent's (`None`
    /// for a root or a parent with none). Returns every link's result.
    pub(crate) fn outward<T, F>(&self, links: &[Link], one: F) -> Vec<Option<T>>
    where
        T: Copy + Send + Sync,
        F: Fn(usize, Option<T>) -> Option<T> + Sync,
    {
        let mut out: Vec<Option<T>> = vec![None; links.len()];
        let parent_of = |i: usize| match links.get(i).map(|l| l.parent) {
            Some(Parent::Link(p)) => Some(p),
            _ => None,
        };
        for &i in &self.trunk {
            let parent = parent_of(i).and_then(|p| out.get(p).copied().flatten());
            let r = one(i, parent);
            if let Some(x) = out.get_mut(i) {
                *x = r;
            }
        }
        let run = |(b, branch): (usize, &Vec<usize>)| {
            let mut local: Vec<Option<T>> = Vec::with_capacity(branch.len());
            for &i in branch {
                let parent = parent_of(i).and_then(|p| match self.place.get(p) {
                    Some(&(pb, k)) if pb == b => local.get(k).copied().flatten(),
                    _ => out.get(p).copied().flatten(),
                });
                local.push(one(i, parent));
            }
            local
        };
        let done: Vec<Vec<Option<T>>> = if self.branches.len() > 1 {
            self.branches.par_iter().enumerate().map(run).collect()
        } else {
            self.branches.iter().enumerate().map(run).collect()
        };
        self.scatter(&mut out, done);
        out
    }

    /// Runs `one` for every link from the leaves in: `one(i, children)` is link `i`'s result given its children's,
    /// in descending index. Returns every link's result.
    pub(crate) fn inward<T, F>(&self, links: &[Link], one: F) -> Vec<Option<T>>
    where
        T: Copy + Send + Sync,
        F: Fn(usize, &mut dyn Iterator<Item = T>) -> Option<T> + Sync,
    {
        let mut out: Vec<Option<T>> = vec![None; links.len()];
        let none = Vec::new();
        let kids = |i: usize| self.children.get(i).unwrap_or(&none);
        let run = |(b, branch): (usize, &Vec<usize>)| {
            let mut local: Vec<Option<T>> = vec![None; branch.len()];
            for (k, &i) in branch.iter().enumerate().rev() {
                let mut from = kids(i).iter().filter_map(|&c| match self.place.get(c) {
                    Some(&(cb, ck)) if cb == b => local.get(ck).copied().flatten(),
                    _ => None,
                });
                let r = one(i, &mut from);
                if let Some(x) = local.get_mut(k) {
                    *x = r;
                }
            }
            local
        };
        let done: Vec<Vec<Option<T>>> = if self.branches.len() > 1 {
            self.branches.par_iter().enumerate().map(run).collect()
        } else {
            self.branches.iter().enumerate().map(run).collect()
        };
        self.scatter(&mut out, done);
        for &i in self.trunk.iter().rev() {
            let mut from = kids(i).iter().filter_map(|&c| out.get(c).copied().flatten());
            let r = one(i, &mut from);
            if let Some(x) = out.get_mut(i) {
                *x = r;
            }
        }
        out
    }

    /// Puts each branch's results at its links.
    fn scatter<T: Copy>(&self, out: &mut [Option<T>], done: Vec<Vec<Option<T>>>) {
        for (branch, local) in self.branches.iter().zip(done) {
            for (&i, r) in branch.iter().zip(local) {
                if let Some(x) = out.get_mut(i) {
                    *x = r;
                }
            }
        }
    }
}
