//! Full-state save and restore (plan 1.06, 1.19): a driveline written to bytes and read back over a driveline built the
//! same way is the same driveline, bit for bit. As a network's elements do (`kn-net-core`, `network/save.rs`), its
//! parts register themselves (R5), so no list of their types exists to read a boxed part back by: each part's state is
//! saved on its own and read into the same part of the driveline the builder made.

use super::{Coupling, Driveline, Row, ShaftDrive};

/// A part's save: every part is plain data that `serde` can write, read back into its own type.
pub trait PartSave {
    /// Writes it.
    ///
    /// # Errors
    ///
    /// If a part of it cannot be written ([`kn_save::Error`]).
    fn save(&self) -> Result<Vec<u8>, kn_save::Error>;
    /// Reads it back from what [`PartSave::save`] wrote, over itself.
    ///
    /// # Errors
    ///
    /// If `bytes` is not the save of a part of its type.
    fn load(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error>;
}

impl<T: serde::Serialize + serde::de::DeserializeOwned> PartSave for T {
    fn save(&self) -> Result<Vec<u8>, kn_save::Error> {
        kn_save::to_bytes(self)
    }

    fn load(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        *self = kn_save::from_bytes(bytes)?;
        Ok(())
    }
}

/// A driveline's save as read back: how many shafts, its rows and couplings, its drives and those put on it from
/// outside, and each part's own save in order.
type Saved = (usize, Vec<Row>, Vec<Coupling>, [Vec<ShaftDrive>; 2], Vec<Vec<u8>>);

impl Driveline {
    /// The driveline as bytes: its rows, couplings and drives, and every part's state.
    ///
    /// # Errors
    ///
    /// If a part of it cannot be written ([`kn_save::Error`]).
    pub fn save(&self) -> Result<Vec<u8>, kn_save::Error> {
        let parts = self.parts.iter().map(|p| p.save()).collect::<Result<Vec<_>, _>>()?;
        kn_save::to_bytes(&(self.shafts, &self.rows, &self.couplings, [&self.drives, &self.applied], parts))
    }

    /// Reads [`Driveline::save`]'s bytes back over this driveline, which must have been built the same way (the same
    /// shafts and the same parts in the same order).
    ///
    /// # Errors
    ///
    /// If `bytes` is not a whole save, or its shafts or parts are not this driveline's ([`kn_save::Error`]); after a
    /// part that cannot be read, those before it are read and the driveline is not to be stepped.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        let (shafts, rows, couplings, [drives, applied], parts): Saved = kn_save::from_bytes(bytes)?;
        if (shafts, parts.len()) != (self.shafts, self.parts.len()) {
            return Err(kn_save::Error::Message(format!(
                "the save has {shafts} shafts and {} parts, the driveline {} and {}",
                parts.len(),
                self.shafts,
                self.parts.len()
            )));
        }
        for (part, bytes) in self.parts.iter_mut().zip(&parts) {
            part.as_mut().load(bytes)?;
        }
        (self.rows, self.couplings, self.drives, self.applied) = (rows, couplings, drives, applied);
        Ok(())
    }
}
