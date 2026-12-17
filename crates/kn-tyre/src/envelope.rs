//! Multi-sample enveloping (`tyres.md` §5.1): the tyre never casts one ray. It samples the ground on a 3 × 3 grid
//! (4 × 4 past 0.45 m wide) and reads the road's edges as line features, then runs Schmeitz's tandem cams (Schmeitz,
//! PhD thesis, TU Delft, 2004; Pacejka 2012 §10.1.3) along each lateral row to give the effective road plane: its
//! height, its longitudinal slope (the normal tilting back as the tyre mounts a kerb) and its cross slope.

mod cam;
mod road;
#[cfg(test)]
mod tests;

pub use cam::{Cam, TandemCam};
pub use road::{EffectiveRoad, MAX_EDGES, RoadEdge, layout};
