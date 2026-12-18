//! C2's excavator (`tyres-tracks-rail.md` §6.1): T1's dig (`terrain.md` §7.1) by a 20 t crawler excavator that stands
//! on its own tracks. Where T1's carrier rested on the ground's columns and was driven by an ideal row, and its bucket
//! was driven against the world, this one's undercarriage is two tracks of nine road-wheel stations on the terrain's
//! ground (`kn_couple_traction::GroundTrack`, as C2's dozer's), and its bucket's drives push against the carrier, as a
//! hydraulic arm carries the bucket's weight, the soil's draft and the slew to the spoil line into the machine that
//! holds it: the stations under the bucket's side carry more, the tracks' grousers hold the draft, and the whole sinks
//! and leaves its ruts. Its operator holds the sprockets still while it digs and moves the machine back along the
//! trench, as T1's does, to stand ahead of the face; `k` excavators in trenches 12 m apart at scale `k`.

pub mod machine;

pub use machine::{Scene, Stand, scene};

#[cfg(test)]
mod tests;
