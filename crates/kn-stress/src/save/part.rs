//! A scene's parts as bytes: a crew's or a thing's state is plain data, written whole and read back over one built the
//! same way.

/// A part's state `value` as bytes; `what` names it in the error.
pub(crate) fn write<T: serde::Serialize>(value: &T, what: &str) -> Result<Vec<u8>, String> {
    kn_save::to_bytes(value).map_err(|e| format!("saving {what}: {e}"))
}

/// Reads [`write`]'s bytes back.
pub(crate) fn read<T: serde::de::DeserializeOwned>(bytes: &[u8], what: &str) -> Result<T, String> {
    kn_save::from_bytes(bytes).map_err(|e| format!("reading {what}: {e}"))
}

/// Whether a save of `saved` things is read into a scene of `here` of them.
pub(crate) fn same(what: &str, saved: usize, here: usize) -> Result<(), String> {
    if saved == here { Ok(()) } else { Err(format!("the save has {saved} of {what}, this scene {here}")) }
}

/// Reads a list saved by [`write`] over a list of as many things.
pub(crate) fn over<T: serde::de::DeserializeOwned>(bytes: &[u8], here: &mut Vec<T>, what: &str) -> Result<(), String> {
    let saved: Vec<T> = read(bytes, what)?;
    same(what, saved.len(), here.len())?;
    *here = saved;
    Ok(())
}
