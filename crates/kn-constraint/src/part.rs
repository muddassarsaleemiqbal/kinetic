//! Islands solved in parallel, bit for bit as on one thread.
//!
//! The general solver's rows are solved by Gauss-Seidel: each row reads the velocities the rows before it left, so
//! the order matters to the last bit. But rows on different islands (sets of trees no row joins) never read what
//! each other change, so the passes over two islands commute. Each substep the rows are grouped by island, in
//! the order they were built, and each island's passes run as one task on the thread pool over a [`Part`]: its own
//! trees, borrowed mutably, and every other tree it may read (a sleeping one under a contact), borrowed shared.
//! Within an island the rows keep their order, so every tree sees the same sequence of impulses, responses and
//! displacements as in one serial pass over all the rows, and the results do not depend on the number of threads.

mod passes;
mod split;
mod trees;

pub(crate) use split::{Islands, Members};
#[cfg(test)]
pub(crate) use trees::Trees;
pub(crate) use trees::{NO_PART, Part, SIDE_BY_SIDE};
