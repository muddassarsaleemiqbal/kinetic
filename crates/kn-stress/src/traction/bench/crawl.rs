//! Bench 3: C2's two crawlers bare and a tractor on rubber belts, a 20 t excavator's undercarriage and a 40 t bulldozer's (`tyres-tracks-rail.md` §8.2),
//! driving straight, turning and pivoting on loam, on mud and across a 25° slope, each track kept on its wheels by its
//! grease adjuster (`kn_couple_traction::Guides`). Bled of its grease, a track hangs slack and comes off in a turn on
//! the slope, as TR-05 has it (`tracks.md` §8).

mod gear;
mod look;
mod run;

#[cfg(test)]
mod tests;

pub use kn_couple_traction::End;
pub use run::{Crawl, Frame, Lie, Machine, Move, Reading, Side};
