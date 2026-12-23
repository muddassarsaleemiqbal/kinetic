//! The running gear (`tracks.md` §3): the sprocket and the belt's path, the grease adjuster and recoil spring with the
//! top run's catenary, the spans' tensions under drive, and the running gear's internal resistance.

mod adjuster;
mod gear;
mod jam;
mod mesh;
mod path;
mod resistance;
mod spans;
#[cfg(test)]
mod tests;
mod worn;

pub use adjuster::{Recoil, Settled, Undercarriage, catenary_tension, sag};
pub use gear::{chordal_speed, open_belt_length, pitch_radius, worn_pitch};
pub use jam::{bridged, caked};
pub use mesh::{Meeting, Sprocket, Tread};
pub use path::{Circle, link_pins};
pub use resistance::{bekker_internal, pin_articulation, roller_bearing};
pub use spans::{Spans, spans};
pub use worn::{Flank, Flat, Joint, Seal, WORN_OUT, hooked, seized_roller};
