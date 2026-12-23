//! A machine's engine on its own circuits: an [`EngineRoom`] carried by one of its bodies, whose acceleration its fuel feels.

use kn_couple_machines::{EngineRoom, Surroundings};
use kn_engine::engine::{Engine, Inputs, Outputs};
use kn_math::DVec3;
use kn_physics::{BodyId, World};
use kn_storage::tank::{Tank, TankSpec};
use kn_terrain_world::GRAVITY;
use kn_units::{CubicMeters, Kelvin, KilogramsPerSecond, RadiansPerSecond, Seconds};

/// The circuits, and how fast the body went when they were last stepped.
pub struct Plumbed {
    /// The circuits.
    pub room: EngineRoom,
    body: BodyId,
    was: Option<DVec3>,
}

impl Plumbed {
    /// The circuits of `engine`, which draws `air` kg/s at `rated` rad/s, on `body` with `litres` of fuel in `tank`, warm and with
    /// their pressures up at `idle` rad/s. `None` if they cannot be laid.
    #[must_use]
    pub fn new(
        body: BodyId,
        engine: &Engine,
        (air, rated, idle): (f64, f64, f64),
        (tank, litres): (TankSpec, f64),
    ) -> Option<Self> {
        let rating = (KilogramsPerSecond::new(air), RadiansPerSecond::new(rated));
        let tank = Tank::new(tank, CubicMeters::new(1e-3 * litres));
        let mut room = EngineRoom::diesel(engine, rating, tank, Kelvin::from_celsius(88.0)?)?;
        room.prime(engine, idle);
        Some(Self { room, body, was: None })
    }

    /// Steps `engine` over `h` on what they give it, its crank at `theta` turning at `omega`, and them behind it, with `heat`, W, more in its
    /// water: a retarder's. Its stop solenoid lets no fuel by while its key is `off`.
    pub fn step(
        &mut self,
        world: &World,
        engine: &mut Engine,
        ((theta, omega), heat): ((f64, f64), f64),
        (off, h): (bool, f64),
    ) -> Outputs {
        let mut i = Inputs::warm(theta, omega, h, 1.0);
        self.room.feed(&mut i);
        i.fuel_on &= !off;
        let out = engine.step(&i);
        let (Some(pose), Some((v, _))) = (world.pose(self.body), world.velocity(self.body)) else { return out };
        let gained = self.was.replace(v).map_or(DVec3::ZERO, |was| (v - was) / h);
        let into = pose.rotation.inverse();
        let around =
            Surroundings { felt: into * (gained + DVec3::Y * GRAVITY), wind: into * -v, ..Surroundings::still() };
        let heated = Outputs { q_coolant: out.q_coolant + heat, ..out };
        let _ = self.room.run(engine, (&i, &heated), omega, &around, Seconds::new(h));
        out
    }

    /// Their save.
    ///
    /// # Errors
    ///
    /// A part that cannot be written.
    pub fn save(&self) -> Result<Vec<u8>, String> {
        let room = self.room.save().map_err(|e| format!("saving an engine's circuits: {e}"))?;
        crate::save::part::write(&(room, self.was), "an engine's circuits")
    }

    /// Reads [`Self::save`]'s bytes back into circuits laid the same way.
    ///
    /// # Errors
    ///
    /// Bytes that are not such a save.
    pub fn load(&mut self, bytes: &[u8]) -> Result<(), String> {
        let (room, was): (Vec<u8>, _) = crate::save::part::read(bytes, "an engine's circuits")?;
        self.room.load(&room).map_err(|e| format!("reading an engine's circuits: {e}"))?;
        self.was = was;
        Ok(())
    }
}
