//! The flicker lab (`--lab flicker`, `docs/design/look-stability.md` §4.1; plan 1.43): what the flicker test is itself
//! tested on.
//!
//! Bench 1 is clean: blocks, thin posts, a striped wheel turning, a crate driving to and fro and a patch of ground made
//! again twice a second, all placed as every lab places things. Benches 2 to 6 are bench 1 with one fault planted, each
//! a kind the first game had: two surfaces in one plane, a mesh gone for the frame it is rebuilt in, a body drawn aside
//! for one frame, a light that is not a number, and a block placed in single precision far from the origin. The test
//! must find each of them, and nothing on bench 1.
//!
//! Keys: `1` to `6` the bench, `Space` holds it, and the camera flies as in the other labs.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy, `kn-shell` and `kn-math`.

mod benches;
mod faults;
mod plugin;
mod scene;

pub use benches::benches;
pub use plugin::FlickerLabPlugin;
