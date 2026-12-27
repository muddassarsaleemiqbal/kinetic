//! The machine scenes' saves (plan 1.06): each island in order, a machine-solver island as its solver's save and its
//! network's, a stage island as [`crate::save::save_stage`] gives it.

use kn_implicit::Solver;

use super::{FleetIsland, ImplicitScene};
use crate::save::{Reader, load_network, load_stage, save_stage};

impl ImplicitScene {
    /// Every island's saves, in order.
    pub(super) fn save_islands(&self) -> Result<Vec<Vec<u8>>, String> {
        let mut out = Vec::new();
        for isl in &self.islands {
            match isl {
                FleetIsland::Implicit(imp) => {
                    out.push(imp.solver.save().map_err(|e| format!("saving a machine solver: {e}"))?);
                    out.push(imp.coupled.net.save().map_err(|e| format!("saving a network: {e}"))?);
                    out.push(imp.pace_saved()?);
                }
                FleetIsland::Stage(s) => save_stage(&s.stage, &mut out)?,
            }
        }
        Ok(out)
    }

    /// Reads [`ImplicitScene::save_islands`]'s saves back.
    pub(super) fn load_islands(&mut self, saves: &[Vec<u8>]) -> Result<(), String> {
        let mut reader: Reader<'_> = saves.iter();
        for isl in &mut self.islands {
            match isl {
                FleetIsland::Implicit(imp) => {
                    let bytes = reader.next().ok_or("too few saves")?;
                    imp.solver = Solver::restore(bytes).map_err(|e| format!("reading a machine solver: {e}"))?;
                    imp.lost = !imp.solver.whole();
                    load_network(&mut imp.coupled.net, &mut reader)?;
                    imp.set_pace_saved(reader.next().ok_or("too few saves")?)?;
                }
                FleetIsland::Stage(s) => load_stage(&mut s.stage, &mut reader)?,
            }
        }
        if reader.next().is_some() { Err("too many saves".to_owned()) } else { Ok(()) }
    }
}
