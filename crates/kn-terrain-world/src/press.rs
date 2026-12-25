//! A contact pressing the ground (`terrain.md` §3.3, §3.7): the rut it leaves and the ground's memory of the
//! pressure that made it.

mod heap;
mod memory;
mod rut;

#[cfg(test)]
mod tests;

pub(crate) use heap::HEAPED;
pub(crate) use memory::decode;
pub use memory::{PRESSURE_HIGH, PRESSURE_LOW, as_remembered};

/// `n` as an `f64` (exact below 2³¹; the ground's heights and steps are far inside it).
pub(crate) fn f64_of(n: i64) -> f64 {
    i32::try_from(n).map_or_else(|_| if n < 0 { f64::from(i32::MIN) } else { f64::from(i32::MAX) }, f64::from)
}
