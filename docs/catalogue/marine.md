# Marine

Hulls are body designer shells with the buoyancy and hydrodynamics of their drawn shape (plan, section 8). These are
the parts that drive, steer, moor and plumb a boat. The old game's outboard was one part with an engine, starter,
ignition, pump, cooling and gearcase; here an outboard is a sub-assembly: an `engine_piston` power head, a `drive_leg`
(its gearcase and propeller shaft), a `propeller_marine`, a raw-water `pump_liquid`, a `starter_motor`, an
`ignition`, a steering link and its mounting bracket.

### `propeller_marine`: marine propeller

- **Covers:** fixed-pitch propellers (three to five blades, 200 mm on small outboards to 1.5 m on workboats),
  stainless and aluminium, controllable-pitch propellers, surface-piercing propellers, ducted (nozzle) propellers.
- **Parameters:** diameter; pitch; blade count; blade area ratio; rotation (left or right hand); hub (spline for
  outboards and drives, taper and key for shafts per ISO 4566); duct.
- **Stretch and snap:** diameter, pitch and area stretch freely; hub snaps to the shaft or spline standard.
- **Presets (8):** outboard 3-blade 14 × 19 in aluminium, stainless 4-blade, shaft propeller 600 mm, workboat 1,200
  mm in a nozzle.
- **Options:** cupping; rubber hub (protects the gearcase).
- **Interfaces:** accepts the shaft at `M-SPLINE` or `M-KEY` taper.
- **Simulation:** open-water curves from blade-element theory (thrust and torque against advance ratio); cavitation and
  ventilation; strikes bend blades and slip the rubber hub; fouling.
- **Look:** curved blades with real pitch, spinning in the water with bubbles.
- **Use:** changed for load and speed.
- **Vehicles:** BT.
- **Phase:** 6 A.

### `stern_gear`: stern gear

- **Covers:** propeller shafts, stern tubes, cutless bearings, shaft seals (lip and face seals, packing glands),
  P- and A-brackets, shaft couplings to the gearbox.
- **Parameters:** shaft diameter and length; material; bearing positions; seal type.
- **Stretch and snap:** length free; diameter snaps to shaft sizes; bearing spacing limited by whirl.
- **Presets (4):** 30 mm shaft set, 50 mm shaft set with P-bracket, 80 mm workboat set.
- **Options:** shaft anode; rope cutter.
- **Interfaces:** accepts the gearbox output at `M-FLANGE`; offers the propeller taper; seals at the hull.
- **Simulation:** shaft whirl and misalignment vibration; seals drip and leak (packing should drip slowly); bearings
  wear.
- **Look:** bronze and stainless shaft line.
- **Use:** gland adjusted.
- **Vehicles:** BT.
- **Phase:** 6 B.

### `rudder`: rudder

- **Covers:** spade, skeg-hung and balanced rudders, flap rudders, kick-up rudders, outboard steering links (tiller,
  cable and hydraulic helm).
- **Parameters:** outline; section (NACA symmetric); balance; stock diameter; steering (tiller, quadrant with cable,
  hydraulic cylinder with helm pump).
- **Stretch and snap:** outline stretches freely; stock snaps to sizes.
- **Presets (4):** spade rudder 0.3 m², balanced rudder, hydraulic helm kit, cable helm kit.
- **Options:** rudder angle sensor.
- **Interfaces:** stock at `M-BEARING` through the hull; accepts a tiller or cylinder.
- **Simulation:** lift and stall of the section in the propeller wash; steering load fed back to the helm.
- **Look:** rudder blade and stock.
- **Use:** steering.
- **Vehicles:** BT.
- **Phase:** 6 A.

### `drive_leg`: drive leg

- **Covers:** outboard gearcases and stern drive legs: bevel gears with forward, neutral and reverse dog clutch,
  vertical driveshaft, water pickup; trim and tilt.
- **Parameters:** gear ratio (1.6 to 2.6:1); shaft length (short, long, extra long: 15, 20, 25 in transom heights);
  rotation; trim and tilt (hydraulic cylinder module).
- **Stretch and snap:** shaft length snaps to the transom heights; ratio from gear sets.
- **Presets (4):** outboard leg for 20 to 60 kW, outboard leg for 100 to 150 kW, stern drive leg.
- **Options:** power trim and tilt; counter-rotation.
- **Interfaces:** accepts the power head's crank at `M-SPLINE`; offers the propeller spline; mounts to the transom
  bracket at `M-PIN`.
- **Simulation:** gears and dog clutch shifting (shifting at high rpm chips the dogs); trim moves the thrust line;
  water in the gear oil from a failed seal; strikes break skegs.
- **Look:** streamlined leg with an anode, a skeg and a water pickup.
- **Use:** gear oil changed; anodes replaced.
- **Vehicles:** BT.
- **Phase:** 6 A.

### `waterjet`: waterjet

- **Covers:** waterjet units (impeller in a duct with steering nozzle and reverse bucket), 150 to 1,000 mm impellers.
  The engine is a separate module.
- **Parameters:** impeller diameter and pitch; intake grate; nozzle diameter; steering and reverse actuators.
- **Stretch and snap:** impeller diameter snaps to sizes; pitch stretches.
- **Presets (3):** 200 mm jet for 150 kW, 350 mm jet, 500 mm workboat jet.
- **Options:** grate rake.
- **Interfaces:** accepts the drive shaft at `M-FLANGE`; steering and bucket by `cylinder_hydraulic` or cable.
- **Simulation:** impeller curve with intake cavitation; blocked grate loses thrust; jet steering without a rudder.
- **Look:** nozzle swivelling, bucket dropping, spray.
- **Use:** grate cleared.
- **Vehicles:** BT.
- **Phase:** 6 B.

### `thruster`: thruster

- **Covers:** tunnel bow and stern thrusters (electric 12/24 V 2 to 10 kW, hydraulic), azimuth thrusters (as
  sub-assemblies of a motor, a `slewing_ring` and a ducted propeller).
- **Parameters:** tunnel diameter; motor; propeller.
- **Stretch and snap:** tunnel diameter snaps to sizes.
- **Presets (3):** 125 mm 3 kW electric bow thruster, 185 mm 6 kW, hydraulic 15 kW.
- **Options:** proportional control.
- **Interfaces:** tunnel through the hull; `E-PWR` or `F-PORT`.
- **Simulation:** side thrust by speed (falls as boat speed rises); motor heating (duty limits).
- **Look:** tunnel with grids.
- **Use:** joystick docking.
- **Vehicles:** BT.
- **Phase:** 7 B.

### `anchor`: anchor

- **Covers:** plough, claw, fluke and scoop-type generic anchors (5 to 100 kg), grapnels, drogues and sea anchors.
- **Parameters:** type; mass; shank length.
- **Stretch and snap:** mass snaps to sizes; shape follows the type.
- **Presets (5):** 10 kg plough, 20 kg scoop, 15 kg fluke, grapnel 5 kg, drogue.
- **Options:** swivel.
- **Interfaces:** `R-CHAIN` or `R-ROPE` (with `rigging_hardware`); stowed on a bow roller.
- **Simulation:** holding by seabed type (sand, mud, rock) and scope; drags when scope is short.
- **Look:** galvanised anchor with chain.
- **Use:** let go and weighed with the windlass.
- **Vehicles:** BT.
- **Phase:** 6 B.

### `through_hull`: through-hull fitting

- **Covers:** through-hulls and seacocks (ISO 9093), transducer housings, scuppers, cockpit drains, exhaust outlets,
  water pickups.
- **Parameters:** size; material (bronze, DZR brass, composite); valve.
- **Stretch and snap:** sizes snap.
- **Presets (5):** 3/4 in seacock, 1 1/2 in seacock, scupper, exhaust outlet 100 mm, transducer housing.
- **Options:** strainer.
- **Interfaces:** through the hull shell; `F-SPIGOT` or `F-PORT` inside.
- **Simulation:** water flow through it; corroded fittings fail and sink boats (a real cause); a shut seacock starves
  the raw-water pump.
- **Look:** flush flange outside, valve handle inside.
- **Use:** opened and closed.
- **Vehicles:** BT.
- **Phase:** 6 A.

### `mooring_fitting`: mooring fitting

- **Covers:** cleats, bollards, fairleads (with `sheave`), bow rollers, fenders, rubbing strakes, boarding ladders.
- **Parameters:** type; size; load.
- **Stretch and snap:** sizes snap; strakes stretch along the hull.
- **Presets (8):** 200 mm cleat, twin bollard, bow roller, fender 200 × 600 mm, rubbing strake.
- **Options:** backing plates.
- **Interfaces:** `M-BOLT`; accepts `R-ROPE`.
- **Simulation:** load into the deck; fenders compress.
- **Look:** stainless or galvanised fittings.
- **Use:** lines made fast.
- **Vehicles:** BT, W.
- **Phase:** 6 A.
