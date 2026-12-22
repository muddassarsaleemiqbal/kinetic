//! A network put away while nobody is near and taken out again (`docs/design/lod.md` §2, LOD3): what it holds, its
//! nodes' potentials, its stores' contents and its elements' states, without anything it is solved with. Its parts and
//! their factors, the most of its memory, are made again at its first solve after it is taken out, so it goes on to the
//! solver's tolerance, not bit for bit as from [`Network::save`].

use crate::{Network, Scalar};

/// What a network holds.
#[derive(serde::Serialize, serde::Deserialize)]
struct Kept<S> {
    x: Vec<S>,
    stores: Vec<(f64, f64)>,
    omega: kn_units::RadiansPerSecond,
    parked: Vec<bool>,
    elements: Vec<Vec<u8>>,
}

impl<S: Scalar + serde::Serialize + serde::de::DeserializeOwned> Network<S> {
    /// What the network holds, as bytes.
    ///
    /// # Errors
    ///
    /// If an element's state cannot be written ([`kn_save::Error`]).
    pub fn put_away(&self) -> Result<Vec<u8>, kn_save::Error> {
        let elements = self.elements.iter().map(|e| e.save()).collect::<Result<Vec<_>, _>>()?;
        let (x, stores, parked) = (self.x.clone(), self.stores.clone(), self.parked.clone());
        kn_save::to_bytes(&Kept { x, stores, omega: self.ctx.omega, parked, elements })
    }

    /// Reads [`Network::put_away`]'s bytes back into this network, which must have been built the same way (the same
    /// nodes, stores and elements in the same order). Nothing changes if they cannot be read.
    ///
    /// # Errors
    ///
    /// If `bytes` is not a network put away, or not this one ([`kn_save::Error`]).
    pub fn take_out(&mut self, bytes: &[u8]) -> Result<(), kn_save::Error> {
        let kept: Kept<S> = kn_save::from_bytes(bytes)?;
        let (had, has) = (
            [kept.x.len(), kept.stores.len(), kept.elements.len()],
            [self.x.len(), self.stores.len(), self.elements.len()],
        );
        if had != has {
            let text = format!("put away with {had:?} nodes, stores and elements, taken out into {has:?}");
            return Err(kn_save::Error::Message(text));
        }
        let mut elements: Vec<_> = self.elements.iter().map(|e| e.clone_box()).collect();
        for (element, bytes) in elements.iter_mut().zip(&kept.elements) {
            element.load(bytes)?;
        }
        let mut network = Self::new(self.settings);
        network.domains.clone_from(&self.domains);
        network.grouping = self.grouping;
        network.ctx.omega = kept.omega;
        (network.x, network.stores, network.parked) = (kept.x, kept.stores, kept.parked);
        network.elements = elements;
        *self = network;
        Ok(())
    }
}
