//! The sparse block `LDLᵀ` of the tick's system over the graph of bodies and row groups: the order and the pattern
//! found once (`pattern`), the numbers factorised each tick (`factor`) with small dense kernels (`dense`).

mod dense;
mod factor;
mod pattern;
mod split;

pub(crate) use factor::Factor;
pub(crate) use pattern::Pattern;
