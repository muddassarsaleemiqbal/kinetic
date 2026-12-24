//! A region's delta as it is kept while it is away: packed on a thread of its own.

use std::sync::mpsc::{Sender, channel};
use std::sync::{Arc, Mutex, OnceLock, PoisonError};

use serde::{Deserialize, Deserializer, Serialize, Serializer};

/// The thread that packs what is put away, started by the first region that is; none where it could not be. Four fifths of putting a region
/// away is its compression, and nothing waits for it (`docs/decisions.md` §1276).
static PACKER: OnceLock<Option<Sender<Arc<Kept>>>> = OnceLock::new();

/// A delta's bytes: packed once, by whichever thread comes to it first.
#[derive(Debug, Default)]
struct Kept {
    raw: Mutex<Vec<u8>>,
    packed: OnceLock<Vec<u8>>,
}

impl Kept {
    /// The compressed bytes; a caller that comes before the packing thread packs them itself.
    fn bytes(&self) -> &[u8] {
        self.packed.get_or_init(|| {
            let raw = core::mem::take(&mut *self.raw.lock().unwrap_or_else(PoisonError::into_inner));
            compress(&raw)
        })
    }
}

/// A region's delta, compressed or on its way to be: the bytes are the same whoever packs them.
#[derive(Clone, Debug)]
pub(crate) struct Packed(Arc<Kept>);

impl Packed {
    /// Takes the delta `raw` to be compressed.
    pub(crate) fn new(raw: Vec<u8>) -> Self {
        let kept = Arc::new(Kept { raw: Mutex::new(raw), packed: OnceLock::new() });
        if let Some(packer) = PACKER.get_or_init(packer) {
            // Where the thread has gone, whoever reads them packs them.
            let _ = packer.send(Arc::clone(&kept));
        }
        Self(kept)
    }

    /// Its compressed bytes.
    pub(crate) fn bytes(&self) -> &[u8] {
        self.0.bytes()
    }
}

impl PartialEq for Packed {
    fn eq(&self, other: &Self) -> bool {
        self.bytes() == other.bytes()
    }
}

impl Serialize for Packed {
    fn serialize<S: Serializer>(&self, to: S) -> Result<S::Ok, S::Error> {
        self.bytes().serialize(to)
    }
}

impl<'de> Deserialize<'de> for Packed {
    fn deserialize<D: Deserializer<'de>>(from: D) -> Result<Self, D::Error> {
        let packed = OnceLock::from(Vec::<u8>::deserialize(from)?);
        Ok(Self(Arc::new(Kept { packed, ..Kept::default() })))
    }
}

/// The packing thread, by what it is sent.
fn packer() -> Option<Sender<Arc<Kept>>> {
    let (to, from) = channel::<Arc<Kept>>();
    let pack = move || {
        for kept in from {
            let _ = kept.bytes();
        }
    };
    std::thread::Builder::new().name("ground-packer".to_owned()).spawn(pack).ok().map(|_| to)
}

/// `raw` compressed.
pub(crate) fn compress(raw: &[u8]) -> Vec<u8> {
    ruzstd::encoding::compress_to_vec(raw, ruzstd::encoding::CompressionLevel::Fastest)
}
