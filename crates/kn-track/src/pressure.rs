//! Ground pressure under the road wheels (`tracks.md` §4.1): the track between its rollers as a flexible belt under
//! tension resting on the soil, after Garber and Wong ("Prediction of ground pressure distribution under tracked
//! vehicles", *J. Terramechanics* 18(1), 1981) and the NTVPM (Wong & Preston-Thomas 1988; Wong, *Theory of Ground
//! Vehicles*, 4th ed., 2008, §4.3).
//!
//! Between two road wheels the belt carries the soil's pressure on its tension alone. With `z` its sinkage, `T` the
//! ground run's tension, `b` its width and `p(z)` Bekker's law, a weightless belt obeys the membrane equation
//!
//! ```text
//! T z'' = b p(z)
//! ```
//!
//! so it bows up between the wheels, lowest under each wheel and highest midway. A steel track is a chain of rigid
//! links on frictionless pins (the NTVPM's own idealisation), so each wheel stands on one flat shoe a pitch long and
//! the belt leaves the shoe's ends with a kink at the pins. A tight belt bridges the soft soil between the wheels and
//! spreads the load; a slack one lets each wheel press its own shoe in, and the peak pressure rises towards the
//! wheel's load over one shoe. The belt between the shoes is taken as continuous; at full detail it is the links.
//!
//! **The cell.** The run is taken as `N` equal cells, a wheel at the middle of each, all at one sinkage: a level frame
//! on uniform soil, the case TR-02 states. By symmetry half a cell is solved, from the span's middle (`z = z_m`,
//! `z' = 0`) to the end of the wheel's shoe, by fourth-order Runge–Kutta at fixed steps. The middle's sinkage is the
//! one at which the belt reaches the shoe's sinkage there, found by the Illinois method; the wheels' sinkage is the one at which the cells carry the track's load, found the same way. The
//! ends of the run, where the belt climbs to the idler and the sprocket, and the multi-pass reloading of the soil
//! behind the first wheel are the full-detail links' (`docs/decisions.md` §231).

mod cable;
mod cell;
#[cfg(test)]
mod tests;

pub use cell::{Cell, Rollers};
