//! The sparse direct solver: a fill-reducing order found once, the symbolic factorisation (where fill-in lands)
//! found once, and only the numbers refactorised while the network's topology holds.
//!
//! - **Order:** minimum degree on the symmetric pattern (Tinney & Walker, "Direct solutions of sparse network
//!   equations by optimally ordered triangular factorization", *Proc. IEEE* 55(11), 1967, scheme 2), ties broken by
//!   the lowest index, so the order is deterministic.
//! - **Factorisation:** row-oriented Doolittle LU without pivoting. A nodal matrix whose every element is passive or
//!   has a source behind its own impedance is diagonally dominant by columns, and Gaussian elimination needs no
//!   pivoting on such a matrix (Golub & Van Loan, *Matrix Computations*, 4th ed., theorem 3.4.3). A shunt of
//!   `gmin` from every node to the reference keeps an isolated node from making it singular.

mod lu;
mod order;

pub(crate) use lu::Lu;
pub use lu::SolveError;
