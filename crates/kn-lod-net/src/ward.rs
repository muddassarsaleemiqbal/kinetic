//! A far circuit's Ward equivalent (`lod-networks.md` §4, §6.2): all its elements but its reservoirs and active ports
//! (a battery, an alternator, a pump, a tank, a motor on a shaft) linearised at their operating point and stood in for
//! by one Norton equivalent on the ports kept, the network stepped at a coarser cadence. The reservoirs keep stepping
//! for real, so a battery's coulombs and a tank's oil are counted exactly at any rate.
//!
//! A Ward equivalent is a linearisation, so it holds only while the ports stay near where it was taken: after each
//! step the band is checked, and outside it (an engine started, a load thrown, a fault) the interior is returned and
//! the equivalent taken again at the new operating point (Ward 1949; Tinney & Powell 1973; Kundur 1994, section 12).
//! The parked elements' own state (a filament's heat, a fuse's, a valve poppet's lag) waits until they return, so a
//! circuit is demoted once it has settled: a poppet frozen mid-stroke would keep passing what it passed then.

use kn_net_core::{Element, Network, Norton, Scalar};
use kn_sparse::SolveError;
use kn_units::Seconds;

use crate::{Cadence, Reduction};

/// A network's far circuit at LOD2.
pub struct Ward<S: Scalar> {
    elements: Vec<usize>,
    reduction: Option<Reduction<S>>,
    cadence: Cadence,
    key: u64,
    band: f64,
    taken: u32,
}

impl<S: Scalar> Ward<S>
where
    Norton<S>: Element<S>,
{
    /// Demotes `elements` of `net` to a Ward equivalent at master tick `now`, the network stepped every `divisor`
    /// ticks at its cluster's `key`'s phase, the equivalent taken again whenever a port leaves `band` (a share) of
    /// where it was taken.
    ///
    /// # Errors
    ///
    /// [`SolveError::Singular`] if the interior cannot be factorised.
    pub fn demote(
        net: &mut Network<S>,
        elements: &[usize],
        (divisor, key, now): (u64, u64, u64),
        band: f64,
    ) -> Result<Self, SolveError> {
        let reduction = Reduction::attach(net, elements)?;
        let cadence = Cadence::new(divisor, key, now);
        Ok(Self { elements: elements.to_vec(), reduction: Some(reduction), cadence, key, band, taken: 1 })
    }

    /// Steps `net` at master tick `now` if its cadence is due, covering the ticks (each `tick` long) since its last
    /// step, then takes the equivalent again if a port has left the band. Gives whether it stepped.
    ///
    /// # Errors
    ///
    /// As [`Network::step`], or [`SolveError::Singular`] if the equivalent cannot be taken again (the interior is then
    /// left whole in the network).
    pub fn tick(&mut self, net: &mut Network<S>, now: u64, tick: Seconds) -> Result<bool, SolveError> {
        let Some(ticks) = self.cadence.due(now) else { return Ok(false) };
        net.step(span(tick, ticks))?;
        self.cadence.stepped(now);
        if self.reduction.as_ref().is_some_and(|r| !r.holds(net, self.band)) {
            if let Some(old) = self.reduction.take() {
                old.detach(net);
            }
            self.reduction = Some(Reduction::attach(net, &self.elements)?);
            self.taken += 1;
        }
        Ok(true)
    }

    /// Promotes it at master tick `now`: the ticks since its last step are caught up under the equivalent, then the
    /// interior is restored exactly from the ports and its elements return to the network, which steps every tick
    /// from here.
    ///
    /// # Errors
    ///
    /// As [`Network::step`].
    pub fn promote(mut self, net: &mut Network<S>, now: u64, tick: Seconds) -> Result<(), SolveError> {
        if let Some(ticks) = self.cadence.set_divisor(1, self.key, now) {
            net.step(span(tick, ticks))?;
        }
        if let Some(r) = self.reduction.take() {
            r.detach(net);
        }
        Ok(())
    }

    /// How many times the equivalent has been taken, the first included.
    #[must_use]
    pub const fn taken(&self) -> u32 {
        self.taken
    }

    /// The master tick its network stands at.
    #[must_use]
    pub const fn last(&self) -> u64 {
        self.cadence.last()
    }
}

/// `ticks` ticks of `tick` each.
fn span(tick: Seconds, ticks: u64) -> Seconds {
    Seconds::new(tick.value() * f64::from(u32::try_from(ticks).unwrap_or(u32::MAX)))
}
