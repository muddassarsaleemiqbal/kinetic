//! An entity's persistent id.

/// A simulated entity's id: given once, never reused, and the tie-break of every order the manager makes, so two
/// entities with the same priority are always taken in the same order (`lod.md` §3.2). A cluster's phase key, never
/// a body index, which changes when promotion rebuilds bodies (§4.1).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize)]
pub struct SimEntityId(pub u64);
