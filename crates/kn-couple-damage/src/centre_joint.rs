//! A hydraulic centre joint, or rotary union: the spool and sleeve that carry a digger's or a crane's oil through its slewing
//! ring (`docs/catalogue/hydraulics.md` `rotary_union`). Its passages are grooves one above the other, a ring [`Seal`]
//! between each and the next, one over the top and one under the bottom. Each seal rubs round as the house slews, pressed on
//! by the pressure across it, and wears; what the house's sand gets past the dirt seal at its top grinds the top ones
//! soonest.
//!
//! While a seal has any squeeze left its passages keep their own oil. Past it, the oil goes by through the running
//! clearance of the spool in its sleeve, as between two plates (`Q = π d h³ Δp / 12 μ L`, Hamrock, Schmid & Jacobson,
//! *Fundamentals of Fluid Film Lubrication*, 2nd ed. 2004, ch. 13's flow factor; the oil's thickness is its circuit's own).
//! So one track's motor is short of oil and the machine pulls to that side, the top passage weeps down its middle, and what
//! goes by the lowest seal is caught by the drain.

use kn_net_core::{Handle, Network, Node};
use kn_net_fluid::{Fluid, Leak};
use kn_units::{CubicMetersPerSecond, Meters, Pascals, Radians};
use kn_wear::Seal;

/// A centre joint's measures.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CentreJointSpec {
    /// Its seals, new: their diameter is the spool's.
    pub seal: Seal,
    /// The spool's running clearance in its sleeve, on the radius.
    pub clearance: Meters,
    /// The length of spool between one groove and the next.
    pub land: Meters,
    /// How many times faster the top seal wears for the sand that gets in there; each one down, half of that, to clean.
    pub sand: f64,
}

impl CentreJointSpec {
    /// A 20 t digger's: a 120 mm spool with 10 mm between its grooves, 0.06 mm to run in: the loose end of an H8/f7 fit
    /// (ISO 286-2). Its filled PTFE rings have
    /// 0.4 mm of squeeze and wear 10⁻¹⁵ m²/N, an estimate that gives clean ones the machine's ten thousand hours or so.
    pub const DIGGER: Self = Self {
        seal: Seal::new(Meters::new(0.12), Meters::new(4e-4), Pascals::new(1e6), 1e-15),
        clearance: Meters::new(6e-5),
        land: Meters::new(0.01),
        sand: 8.0,
    };
}

/// A centre joint in its circuit.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CentreJoint {
    /// Its seals, from the top.
    pub seals: Vec<Seal>,
    clearance: f64,
    /// What each seal stands between, and the gap past it.
    gaps: Vec<([Node; 2], Handle<Leak>)>,
    /// How far round the house was at the last step, rad.
    turned: Option<f64>,
}

impl CentreJoint {
    /// A new joint carrying `passages`, from the top down, over a `drain`: nothing passes from one to another while its
    /// seals are sound. What goes by its top one is out on the ground.
    pub fn new(net: &mut Network<f64>, passages: &[Node], drain: Node, spec: &CentreJointSpec, oil: Fluid) -> Self {
        let CentreJointSpec { seal, clearance, land, sand } = *spec;
        let cube = clearance.value() * clearance.value() * clearance.value();
        let bar = Pascals::from_bar(1.0);
        let bare = core::f64::consts::PI * seal.diameter.value() * cube * bar.value()
            / (12.0 * oil.viscosity.value() * land.value());
        let stack: Vec<Node> =
            core::iter::once(Node::REFERENCE).chain(passages.iter().copied()).chain(core::iter::once(drain)).collect();
        let mut grit = sand;
        let (mut seals, mut gaps) = (Vec::new(), Vec::new());
        for pair in stack.array_windows::<2>() {
            let mut leak = Leak::new(pair[0], pair[1], CubicMetersPerSecond::new(bare), bar);
            leak.set_open(0.0);
            gaps.push((*pair, net.add(leak)));
            let mut ring = seal;
            ring.grit = grit.max(1.0);
            seals.push(ring);
            grit *= 0.5;
        }
        Self { seals, clearance: clearance.value(), gaps, turned: None }
    }

    /// After a network step, its house `turned` so far round: wears its seals by the way since the last, under what the
    /// passages stand at, and opens the gaps they have now.
    pub fn sample(&mut self, net: &mut Network<f64>, turned: Radians) {
        let by = self.turned.map_or(0.0, |was| turned.value() - was);
        self.turned = Some(turned.value());
        self.turn(net, Radians::new(by), None);
    }

    /// Works it `turned` round, any way, as in the hours nobody watches: its passages standing, on the whole, at `mean`
    /// over the next.
    pub fn work(&mut self, net: &mut Network<f64>, turned: Radians, mean: Pascals) {
        self.turn(net, turned, Some(mean));
    }

    fn turn(&mut self, net: &mut Network<f64>, by: Radians, mean: Option<Pascals>) {
        for (seal, (sides, gap)) in self.seals.iter_mut().zip(&self.gaps) {
            let [a, b] = sides.map(|n| net.potential(n));
            let across = mean.unwrap_or_else(|| Pascals::new((a - b).abs()));
            seal.slide(across, Meters::new(0.5 * seal.diameter.value() * by.value()));
            let share = (seal.gap().value() / self.clearance).min(1.0);
            if let Some(leak) = net.get_mut(*gap) {
                leak.set_open(share * share * share);
            }
        }
    }

    /// Fits it with new seals.
    pub fn renew(&mut self, net: &mut Network<f64>) {
        self.seals.iter_mut().for_each(Seal::renew);
        self.turn(net, Radians::ZERO, None);
    }

    /// What passed each seal downward at the last step, from the top: the first, negative, is what it lost to the ground.
    #[must_use]
    pub fn flows(&self, net: &Network<f64>) -> Vec<CubicMetersPerSecond> {
        self.gaps.iter().map(|(_, gap)| net.get(*gap).map_or(CubicMetersPerSecond::ZERO, Leak::flow)).collect()
    }
}
