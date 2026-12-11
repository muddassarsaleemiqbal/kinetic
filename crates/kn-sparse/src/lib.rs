//! The sparse direct solver shared by every solver (plan, section 19.2: foundation): a fill-reducing order found
//! once, the symbolic factorisation (where fill-in lands) found once, and only the numbers refactorised while a
//! network's topology holds. Generic over the [`Scalar`] it works in: real (DC, fluids, heat) or complex (AC phasors).
//!
//! It depends only on `kn-math`: it is in the foundation layer, below every solver.
//!
//! - **Order:** minimum degree on the symmetric pattern (Tinney & Walker, "Direct solutions of sparse network
//!   equations by optimally ordered triangular factorization", *Proc. IEEE* 55(11), 1967, scheme 2), ties broken by
//!   the lowest index, so the order is deterministic.
//! - **Pattern:** the factors' entries from the elimination tree (Liu, 1990), in time in proportion to them.
//! - **Factorisation:** row-oriented Doolittle LU without pivoting. A nodal matrix whose every element is passive or
//!   has a source behind its own impedance is diagonally dominant by columns, and Gaussian elimination needs no
//!   pivoting on such a matrix (Golub & Van Loan, *Matrix Computations*, 4th ed., theorem 3.4.3). A shunt of
//!   `gmin` from every node to the reference keeps an isolated node from making it singular.

mod lu;
mod order;
mod scalar;

pub use lu::{Lu, SolveError};
pub use order::{AMD_FROM, approximate_minimum_degree, fill_reducing, minimum_degree};
pub use scalar::Scalar;
