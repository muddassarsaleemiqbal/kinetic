//! Full-state save and restore (plan 1.06): a network written to bytes and read back over a network built the same
//! way is the same network, bit for bit (`Network::write_state` agrees step after step).
//!
//! Its elements are parts that register themselves (R5): no list of their types exists to read a boxed element back
//! by, so a save holds the network's own state and each element's state on its own ([`crate::ElementSave`]), and a load
//! reads them into the elements of a network the builder made from the same design, each into its own type.

use crate::{Network, Scalar};

/// A network's save: the network without its elements, and each element's own save in order.
#[derive(serde::Serialize, serde::Deserialize)]
struct Saved {
    network: Vec<u8>,
    elements: Vec<Vec<u8>>,
}

impl<S: Scalar + serde::Serialize + serde::de::DeserializeOwned> Network<S> {
    /// The network as bytes: every node's potential, every element's state and the solver's kept state.
    ///
    /// # Errors
    ///
    /// If a part of it cannot be written ([`kn_save::Error`]).
    pub fn save(&self) -> Result<Vec<u8>, kn_save::Error> {
        let elements = self.elements.iter().map(|e| e.save()).collect::<Result<Vec<_>, _>>()?;
        kn_save::to_bytes(&Saved { network: kn_save::to_bytes(self)?, elements })
    }

    /// Reads [`Network::save`]'s bytes back over this network, which must have been built the same way (the same
    /// elements in the same order). Nothing changes if they cannot be read.
    ///
    /// # Errors
    ///
    /// If `bytes` is not a whole save, or its elements are not this network's ([`kn_save::Error`]).
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        let saved: Saved = kn_save::from_bytes(bytes)?;
        if saved.elements.len() != self.elements.len() {
            return Err(kn_save::Error::Message(format!(
                "the save has {} elements, the network {}",
                saved.elements.len(),
                self.elements.len()
            )));
        }
        let mut network: Self = kn_save::from_bytes(&saved.network)?;
        let mut elements: Vec<_> = self.elements.iter().map(|e| e.clone_box()).collect();
        for (element, bytes) in elements.iter_mut().zip(&saved.elements) {
            element.load(bytes)?;
        }
        network.elements = elements;
        *self = network;
        Ok(())
    }
}
