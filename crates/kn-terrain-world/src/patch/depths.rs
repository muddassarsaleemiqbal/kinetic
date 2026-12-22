//! What a cell's moisture byte and frost centimetres are too coarse to keep as the weather's seconds add up: the water its topsoil holds over its
//! byte, and where the frost in it starts and ends.

/// One cell's, in nanometres.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct Depths {
    /// The water in its topsoil over what its moisture byte stands for.
    pub damp: u32,
    /// How deep the frost reaches, nothing where there is none.
    pub frozen: u32,
    /// How deep it has thawed again from the top, less than `frozen`.
    pub thawed: u32,
}

impl Depths {
    /// The frost's depth as [`super::FinePatch::moisture_frost`] keeps it: whole centimetres, one for the first of it.
    #[must_use]
    pub fn frost_cm(self) -> u8 {
        u8::try_from(self.frozen.div_ceil(10_000_000)).unwrap_or(u8::MAX)
    }
}
