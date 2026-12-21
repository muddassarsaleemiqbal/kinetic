//! A relay's contacts wearing in the network: each opening under load and each closing erodes them
//! ([`kn_wear::Contact`]), their resistance rises in the relay's contact, and a closing into more than the making
//! capacity welds the relay shut. The relay's state moves at a step's end, so a closing's current is read on the
//! step after it closed, the first step that carries it.

use kn_net_core::{Handle, Network};
use kn_net_dc::Relay;
use kn_units::Amps;
use kn_wear::{Contact, Load};

/// A relay with its contacts' wear.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct RelayWear {
    /// The contacts' wear.
    pub contact: Contact,
    /// What the contacts switch.
    pub load: Load,
    relay: Handle<Relay>,
    /// Whether the relay was closed at the last sample.
    was: bool,
    /// Whether a closing waits for its current.
    closing: bool,
    /// The contact current at the last sample.
    last: f64,
}

impl RelayWear {
    /// Wear for the relay at `relay`.
    #[must_use]
    pub const fn new(contact: Contact, load: Load, relay: Handle<Relay>) -> Self {
        Self { contact, load, relay, was: false, closing: false, last: 0.0 }
    }

    /// After a network step: erodes for a closing or an opening, sets the contact's resistance and welds it on an
    /// inrush. Gives whether it welded now.
    pub fn sample(&mut self, net: &mut Network<f64>) -> bool {
        let Some(relay) = net.get(self.relay) else { return false };
        let (closed, current) = (relay.closed(), relay.contact_current().value().abs());
        let mut welded = false;
        if self.closing && closed {
            welded = self.contact.close(Amps::new(current), self.load);
            self.closing = false;
        }
        if closed && !self.was {
            self.closing = true;
        }
        if !closed && self.was {
            self.contact.open(Amps::new(self.last), self.load);
            self.closing = false;
        }
        self.was = closed;
        self.last = current;
        let resistance = self.contact.resistance();
        if let Some(relay) = net.get_mut(self.relay) {
            relay.set_contact(resistance);
            if welded {
                relay.weld();
            }
        }
        welded
    }
}
