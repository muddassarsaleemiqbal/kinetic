//! A cylinder's worn seals (`damage-wear-wear-faults.md` §2.5): its rod's travel and its chambers' pressures wear the
//! piston's [`Seal`] and the rod's, and the gaps they open are real orifices, the piston's from the one chamber to the
//! other, the rod's from the rod end to the ground.
//!
//! What a worn piston does to a boom it holds up is then the oil's own doing, and not always what is said of it. With
//! both of its ports shut the load only sinks until the two chambers stand at one pressure, `W / (A_cap − A_rod end)`,
//! which holds it on the rod's own area; it is where the rod end can drain, through a spool with its ports open to tank
//! in the middle or past a relief, that it keeps sinking, at the gap's flow over the cap's area.

use kn_net_core::{Handle, Network, Node};
use kn_net_fluid::{Cylinder, Fluid, Orifice};
use kn_units::{CubicMetersPerSecond, Meters, Pascals};
use kn_wear::Seal;

/// A cylinder's two seals on their cylinder.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct WornSeals {
    /// The piston's.
    pub piston: Seal,
    /// The rod's.
    pub rod: Seal,
    cylinder: Handle<Cylinder>,
    /// The piston's gap, and the rod's.
    gaps: [Handle<Orifice>; 2],
    /// The rod's travel at the last step, m.
    travel: Option<f64>,
}

impl WornSeals {
    /// The seals of `cylinder`, whose cap end and rod end are the nodes `ends`: nothing passes them while they are
    /// sound.
    pub fn new(
        net: &mut Network<f64>,
        (cylinder, ends): (Handle<Cylinder>, [Node; 2]),
        piston: Seal,
        rod: Seal,
        fluid: Fluid,
    ) -> Self {
        let [cap, annulus] = ends;
        let across = Orifice::new(cap, annulus, piston.leak(), fluid);
        let out = Orifice::new(annulus, Node::REFERENCE, rod.leak(), fluid);
        Self { piston, rod, cylinder, gaps: [net.add(across), net.add(out)], travel: None }
    }

    /// After a network step: wears both by the rod's way since the last, under the pressures the chambers stand at, and
    /// opens the gaps they have now.
    pub fn sample(&mut self, net: &mut Network<f64>) {
        let Some(cylinder) = net.get(self.cylinder) else { return };
        let (travel, [cap, annulus]) = (cylinder.travel().value(), cylinder.pressures());
        let slide = Meters::new(self.travel.map_or(0.0, |was| travel - was));
        self.travel = Some(travel);
        self.piston.slide(Pascals::new((cap - annulus).value().abs()), slide);
        self.rod.slide(annulus, slide);
        for (gap, seal) in self.gaps.into_iter().zip([&self.piston, &self.rod]) {
            if let Some(orifice) = net.get_mut(gap) {
                orifice.set_area(seal.leak());
            }
        }
    }

    /// The oil passing the piston, from the cap end, and leaving past the rod, at the last step.
    #[must_use]
    pub fn flows(&self, net: &Network<f64>) -> [CubicMetersPerSecond; 2] {
        self.gaps.map(|gap| net.get(gap).map_or(CubicMetersPerSecond::ZERO, Orifice::flow))
    }
}
