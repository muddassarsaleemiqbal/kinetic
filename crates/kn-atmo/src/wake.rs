//! Rotor downwash and fixed-wing wake vortices (`air-water-atmosphere.md` §5): fields the caller sums at a point,
//! each emitter's or segment's in ID order, so the result does not hang on threads.

mod downwash;
mod vortex;

pub use downwash::DownwashEmitter;
pub use vortex::{VortexSegment, core_radius, decay_time, effective_span, initial_circulation, sink_speed, swirl};

#[cfg(test)]
mod tests;
