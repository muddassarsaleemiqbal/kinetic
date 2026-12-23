//! Rust that weakens what it eats (`damage-wear-wear-faults.md` §3.2): a joint's member and a steel pipe, each losing
//! wall by ISO 9224 at the air's class ([`Surface`]), and told to what carries them every 0.05 mm.
//!
//! - [`RustedMember`]: the member a joint holds ([`World::set_joint_member`]) keeps its steel and loses its section, so
//!   a neglected frame rail bends and breaks under a load it carried new; eaten through, it breaks.
//! - [`RustedPipe`]: a brake or fuel pipe bursts where the line's pressure is above what its wall now holds, thin-walled
//!   `p = 2 σ_u t / (D − t)` (Barlow's formula on the mean diameter; Gere & Goodno, *Mechanics of Materials*, 8th ed.,
//!   §8.3), and drains through a hole of half its bore, as a split hose does.

use kn_corrosion::{Class, Segment, Surface};
use kn_net_core::{Handle, Network, Node};
use kn_net_fluid::{Fluid, Orifice};
use kn_physics::{JointId, World};
use kn_structure::{Member, Section};
use kn_units::{Meters, Pascals, Seconds, SquareMeters};

/// The wall lost before a part's joint is told of it, m.
const TOLD: f64 = 50e-6;

/// A joint's member that rusts.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RustedMember {
    /// The joint.
    pub joint: JointId,
    /// The member as it was new.
    pub new: Member,
    /// Its surface.
    pub surface: Surface,
    /// Whether a tube rusts from within as fast: its drain blocked, or its ends open to the wet.
    pub within: bool,
    /// The loss its joint has been told of, m.
    told: f64,
}

/// `section` with `loss` gone from every face, and from a tube's bore too where it rusts `within`; `None` where nothing
/// is left of it.
#[must_use]
pub fn thinned(section: &Section, loss: Meters, within: bool) -> Option<Section> {
    let both = loss * 2.0;
    let some = |m: Meters| m.value() > 0.0;
    match *section {
        Section::Rectangle { y, z } => {
            let (y, z) = (y - both, z - both);
            (some(y) && some(z)).then_some(Section::Rectangle { y, z })
        }
        Section::Round { diameter } => {
            let diameter = diameter - both;
            some(diameter).then_some(Section::Round { diameter })
        }
        Section::Tube { outer_diameter, wall } => {
            let (outer_diameter, wall) = (outer_diameter - both, wall - if within { both } else { loss });
            (some(outer_diameter) && some(wall)).then_some(Section::Tube { outer_diameter, wall })
        }
        Section::I { depth, width, web, flange } => {
            let (depth, width) = (depth - both, width - both);
            let (web, flange) = (web - both, flange - both);
            (some(web) && some(flange) && some(width)).then_some(Section::I { depth, width, web, flange })
        }
        Section::Box { height, width, wall } => {
            let (height, width, wall) = (height - both, width - both, wall - if within { both } else { loss });
            (some(wall) && some(height) && some(width)).then_some(Section::Box { height, width, wall })
        }
        Section::Channel { depth, width, web, flange } => {
            let (depth, width) = (depth - both, width - both);
            let (web, flange) = (web - both, flange - both);
            (some(web) && some(flange) && some(width)).then_some(Section::Channel { depth, width, web, flange })
        }
        Section::Angle { high, wide, wall } => {
            let (high, wide, wall) = (high - both, wide - both, wall - both);
            (some(wall) && some(high) && some(wide)).then_some(Section::Angle { high, wide, wall })
        }
        Section::Hat { depth, crown, lip, wall } => {
            // The crown stands between two walls that lose their outer faces; the lips lose their edges and gain what the walls' faces lost.
            let (depth, crown, wall) = (depth - both, crown - both, wall - both);
            (some(wall) && some(crown) && some(depth)).then_some(Section::Hat { depth, crown, lip, wall })
        }
    }
}

impl RustedMember {
    /// The member `new` of `joint` under `surface`.
    #[must_use]
    pub const fn new(joint: JointId, new: Member, surface: Surface) -> Self {
        Self { joint, new, surface, within: false, told: 0.0 }
    }

    /// The member as it stands: `None` once it is eaten through.
    #[must_use]
    pub fn now(&self) -> Option<Member> {
        thinned(&self.new.section, self.surface.loss(), self.within).map(|section| Member { section, ..self.new })
    }

    /// `step` passes in air of `class`.
    pub fn tick(&mut self, world: &mut World, step: Seconds, class: Class) {
        self.surface.tick(step, class);
        self.tell(world);
    }

    /// `elapsed` passes at once through `segments` ([`Surface::advance_calendar`]).
    pub fn advance_calendar(&mut self, world: &mut World, elapsed: Seconds, segments: &[Segment]) {
        self.surface.advance_calendar(elapsed, segments);
        self.tell(world);
    }

    /// Gives its joint the member it has left, once it has lost enough since it was last told; eaten through, it breaks.
    fn tell(&mut self, world: &mut World) {
        let loss = self.surface.loss().value();
        if loss - self.told < TOLD || world.is_broken(self.joint) {
            return;
        }
        self.told = loss;
        match self.now() {
            Some(member) => world.set_joint_member(self.joint, member),
            None => world.break_joint_now(self.joint),
        };
    }
}

/// A steel pipe that rusts, on a line.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct RustedPipe {
    /// Its outside diameter, new.
    pub diameter: Meters,
    /// Its wall, new.
    pub wall: Meters,
    /// Its steel's ultimate strength.
    pub ultimate: Pascals,
    /// Its surface.
    pub surface: Surface,
    /// Whether it has burst.
    burst: bool,
    orifice: Handle<Orifice>,
    line: Node,
}

impl RustedPipe {
    /// A pipe of `size` (its outside diameter and its wall) and strength `ultimate` on `line`, sound.
    pub fn new(
        net: &mut Network<f64>,
        (diameter, wall): (Meters, Meters),
        ultimate: Pascals,
        surface: Surface,
        (line, fluid): (Node, Fluid),
    ) -> Self {
        let orifice = net.add(Orifice::new(line, Node::REFERENCE, SquareMeters::new(0.0), fluid));
        Self { diameter, wall, ultimate, surface, burst: false, orifice, line }
    }

    /// The wall it has left.
    #[must_use]
    pub fn wall_now(&self) -> Meters {
        Meters::new((self.wall - self.surface.loss()).value().max(0.0))
    }

    /// The pressure it bursts at now: none once it is eaten through.
    #[must_use]
    pub fn burst_pressure(&self) -> Pascals {
        let t = self.wall_now().value();
        // The bore stays; the outside goes.
        let mean = self.diameter.value() - 2.0 * self.wall.value() + t;
        Pascals::new(if t > 0.0 { 2.0 * self.ultimate.value() * t / mean } else { 0.0 })
    }

    /// Whether it has burst.
    #[must_use]
    pub const fn burst(&self) -> bool {
        self.burst
    }

    /// After a network step: bursts it where the line is above what it holds, and opens its hole. Gives whether it burst
    /// now.
    pub fn sample(&mut self, net: &mut Network<f64>) -> bool {
        let now = !self.burst && net.potential(self.line) > self.burst_pressure().value();
        if now {
            self.burst = true;
            let bore = self.diameter.value() - 2.0 * self.wall.value();
            if let Some(orifice) = net.get_mut(self.orifice) {
                orifice.set_area(SquareMeters::new(0.125 * core::f64::consts::PI * bore * bore));
            }
        }
        now
    }
}
