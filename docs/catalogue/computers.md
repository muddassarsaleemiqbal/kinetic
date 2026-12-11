# Computers, sensors, the data bus, cameras and radios

A program reads only wired sensors and drives only wired outputs (plan, 6.4). Every sensor here is a placed part that
measures at its mounting point with real noise, bias, lag and resolution (17.6a), and fails as real ones do. There is
one programmable controller family: the first game's 47 controller parts (`engine_control_unit`, `genset_controller`,
`crane_lmi_display`...) become presets of `controller`, each running its own program file.

## Computers and the bus

### `controller`: programmable controller

- **Covers:** every electronic control unit that runs a Luau program: engine, gearbox, body, brake, battery management,
  generator set, crane load moment, excavator, flight and autopilot controllers, tractor and implement controllers
  on ISOBUS (ISO 11783), and players' own computers; from a palm-sized 12-pin module to a 154-pin cast housing; and
  DIN-rail logic controllers with plug-on I/O modules (24 V DC inputs and outputs to IEC 61131-2, relay outputs, 4 to
  20 mA) for control panels.
- **Parameters:**
  - inputs: analogue (0 to 5 V, 0 to 10 V, 4 to 20 mA, resistive) with their converter resolution (10 to 16 bit);
    digital; frequency (for speed sensors);
  - outputs: low-side, high-side and H-bridge drivers with current limits (0.5 to 15 A), PWM;
  - bus ports: CAN, LIN, Ethernet, RS-485, with counts;
  - performance class: tick rate (10 to 1,000 Hz) and cycle budget per tick (plan, 6.4); memory;
  - supply (9 to 32 V) and standby draw; housing (sealed cast aluminium or plastic, IP67).
- **Stretch and snap:** pin counts and housing sizes grow together in real steps (the connector series); performance
  class snaps to a few classes so budgets stay comparable.
- **Presets (15):** engine controller (Pickup diesel), gearbox controller, body controller, brake controller (in the
  modulator), battery management controller, genset controller with screen, crane load moment controller, excavator
  main controller, tractor hitch and transmission controller, implement controller (ISOBUS), autopilot, small 12-pin
  general controller, DIN-rail logic controller with 12 I/O, DIN-rail I/O expansion module.
- **Options:** integrated screen and keys (`screen`); real-time clock (the game's time, never the wall clock);
  watchdog output.
- **Interfaces:** `E-CONN` headers; `M-BOLT` mounting; earth stud.
- **Simulation:** runs its program at its tick rate within its cycle budget (plan, 6.4); reads pins through its
  converters; outputs current-limited with short-circuit protection; brown-out resets under low supply; water ingress
  and heat kill it; a fault stops that controller, never the game.
- **Look:** cast housing with cooling ribs, connector headers, label with our part mark.
- **Use:** programmed in the builder; diagnosed over its bus with the diagnostic tool (`tools.md`).
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `bus_device`: bus terminator, gateway and switch

- **Covers:** CAN terminators (120 Ω, in-line or in a connector), T-pieces and splitters, CAN gateways between buses,
  Ethernet switches, RS-485 repeaters, diagnostic connectors as harness parts.
- **Parameters:** type; port counts; bus types.
- **Stretch and snap:** port counts whole.
- **Presets (8):** CAN terminator plug, CAN T-piece, two-bus gateway, 5-port T1 Ethernet switch, RS-485 repeater,
  16-pin diagnostic connector on a lead.
- **Options:** none.
- **Interfaces:** `E-CONN` with `D-CAN`, `D-ETH`, `D-485`.
- **Simulation:** the bus's physics: a missing terminator causes reflections and errors; a gateway forwards frames with
  latency and its own budget.
- **Look:** small moulded parts with bus colours.
- **Use:** plugged in.
- **Vehicles:** every vehicle with a bus.
- **Phase:** 2 A.

## Sensors

### `sensor_position`: position sensor

- **Covers:** rotary and linear position sensors: pedal and throttle sensors (dual track), steering angle sensors,
  crank and cam sensors (Hall and variable reluctance on target wheels), resolvers and encoders on motors, cylinder
  stroke sensors, ride height and boom angle sensors, slewing angle encoders, potentiometers.
- **Parameters:** principle (Hall, potentiometer, inductive, magnetostrictive, optical); range; resolution; output
  (analogue, PWM, SENT, CAN); mounting.
- **Stretch and snap:** stroke and range stretch within the principle's limits; housings snap to their series.
- **Presets (14):** crank sensor with 60-2 wheel, cam sensor, dual-track pedal sensor, steering angle sensor, cylinder
  stroke sensor 1,000 mm, rotary angle sensor, resolver, encoder 1,024 pulses.
- **Options:** redundant output.
- **Interfaces:** `M-BOLT`; `E-CONN` (`S-PIN` or bus).
- **Simulation:** measures the real angle or position of its target with noise, hysteresis and resolution; air gap
  too large and the signal drops out; a broken wire reads out of range and the program must notice.
- **Look:** small housings with connectors, target wheels with real teeth.
- **Use:** replaced when faulty.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `sensor_speed`: speed sensor

- **Covers:** wheel speed sensors (active Hall with tone rings or magnetic encoders, passive variable reluctance), shaft
  speed sensors for gearboxes, rotor speed sensors, turbocharger speed sensors.
- **Parameters:** principle; target (tooth count on its tone ring); air gap; output.
- **Stretch and snap:** sized by mounting; the tone ring tooth count is the target part's parameter.
- **Presets (6):** active wheel speed sensor, passive wheel sensor, gearbox output sensor, rotor speed pickup.
- **Options:** direction detection.
- **Interfaces:** `M-BOLT`; `E-CONN`.
- **Simulation:** counts the tone ring's teeth (17.6a: measures by its tone ring, not the true slip): tooth damage,
  dirt and gap give real errors.
- **Look:** sensor head facing a toothed ring.
- **Use:** cleaned and gapped.
- **Vehicles:** PU, SUV, SC, HE, CR, EX, TR, FT, DZ.
- **Phase:** 2 A.

### `sensor_pressure`: pressure sensor and switch

- **Covers:** pressure transducers and switches: manifold absolute pressure, oil pressure senders and switches, fuel
  rail, hydraulic (0 to 600 bar), air brake, refrigerant, tyre pressure sensors (valve-mounted with radio), barometric,
  differential (filters, DPF).
- **Parameters:** range; reference (absolute, gauge, differential); output (ratiometric, 4 to 20 mA, switch, radio
  for tyre sensors); thread (`F-PORT`).
- **Stretch and snap:** range snaps to the series; threads to ports.
- **Presets (14):** MAP 1 bar and 3 bar, oil pressure switch, oil pressure sender, rail 2,000 bar, hydraulic 400 bar,
  air 0 to 16 bar, tyre pressure sensor, DPF differential.
- **Options:** combined temperature.
- **Interfaces:** `F-PORT`; `E-CONN`.
- **Simulation:** reads its fluid's real pressure at its port with lag, drift and failure (open circuit, stuck).
- **Look:** hex body with connector.
- **Use:** replaced.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `sensor_temperature`: temperature sensor

- **Covers:** NTC thermistors (coolant, intake air, oil, battery), RTDs (Pt100, Pt1000 per IEC 60751), thermocouples
  (type K for exhaust per IEC 60584), temperature switches, cylinder head and exhaust gas temperature probes, winding
  sensors.
- **Parameters:** element; range; response time (probe mass); thread or clip.
- **Stretch and snap:** probe length stretches; elements snap to standards.
- **Presets (10):** coolant NTC, intake air NTC, EGT type K, Pt100 winding sensor, oil temperature switch, CHT probe.
- **Options:** dual element.
- **Interfaces:** `F-PORT` thread or clamp; `E-CONN`.
- **Simulation:** its own thermal lag; reads the fluid or surface it touches.
- **Look:** brass or stainless probe.
- **Use:** replaced.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `sensor_level`: level sensor

- **Covers:** float-arm fuel level senders, tube-type senders, capacitive and ultrasonic level sensors, level switches
  for coolant, washer, oil and hydraulic tanks, bilge float switches.
- **Parameters:** principle; length or arm geometry (follows the tank); output range (resistive ranges such as 0 to
  190 Ω or 240 to 33 Ω, or analogue).
- **Stretch and snap:** arm and tube lengths follow the tank depth freely.
- **Presets (8):** fuel sender with pump module, tube sender, coolant level switch, bilge float switch, ultrasonic tank
  sensor.
- **Options:** combined pump module.
- **Interfaces:** tank flange; `E-CONN`.
- **Simulation:** reads the sloshing surface at its location (so the gauge moves in corners, as real ones do).
- **Look:** float on an arm, sender plate.
- **Use:** replaced through the tank's access hatch.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `sensor_flow`: flow sensor

- **Covers:** hot-film air mass sensors, turbine and gear fuel flow meters (aviation, gensets), hydraulic flow meters,
  water flow meters.
- **Parameters:** principle; range; port size.
- **Stretch and snap:** range snaps to the series; ports to line sizes.
- **Presets (5):** air mass sensor 80 mm, aviation fuel flow, hydraulic turbine 100 L/min.
- **Options:** none.
- **Interfaces:** inline `F-GAS` or `F-PORT`; `E-CONN`.
- **Simulation:** reads real flow with contamination drift (a dirty air mass sensor under-reads).
- **Look:** sensor in a duct section.
- **Use:** cleaned or replaced.
- **Vehicles:** PU, SUV, SC, LA, G1M, FI, WL.
- **Phase:** 2 A.

### `sensor_gas`: gas and exhaust sensor

- **Covers:** narrow-band and wide-band oxygen sensors, NOx and particulate sensors, cabin CO and CO2 sensors, gas
  detectors (fuel vapour, hydrogen from batteries), smoke detectors.
- **Parameters:** type; heater; thread (M18 × 1.5 for oxygen sensors).
- **Stretch and snap:** snaps to the type.
- **Presets (6):** wide-band lambda, narrow-band lambda, NOx sensor, CO detector, smoke detector.
- **Options:** none.
- **Interfaces:** `F-GAS` boss; `E-CONN`.
- **Simulation:** reads the gas around it with its warm-up time and poisoning by oil and coolant.
- **Look:** threaded probe with louvred tip.
- **Use:** replaced.
- **Vehicles:** PU, SUV, SC, G250, G1M, CR, EX, BT, TR (coach CO₂).
- **Phase:** 2 A.

### `sensor_inertial`: inertial sensor

- **Covers:** accelerometers, gyroscopes, combined IMUs (stability control, airbags, autopilots, crane slope),
  inclinometers, magnetometers and compasses.
- **Parameters:** axes; range; noise density; bias stability; output.
- **Stretch and snap:** snaps to the grade (automotive, industrial, tactical).
- **Presets (6):** stability yaw-rate sensor, airbag crash sensor, 6-axis IMU, dual-axis inclinometer, magnetometer.
- **Options:** none.
- **Interfaces:** `M-BOLT` rigid mounting; `E-CONN` or bus.
- **Simulation:** reads at its mounting point with real noise, bias and lag (17.6a); vibration on a soft mount corrupts
  it.
- **Look:** small sealed box with arrow marks.
- **Use:** calibrated level.
- **Vehicles:** PU, SUV, SC, HE, LA, CR, EX.
- **Phase:** 2 B.

### `sensor_load`: force and load sensor

- **Covers:** load pins, load cells (compression, shear beam, S-type), strain gauges on members, torque sensors,
  hydraulic pressure-based load sensing.
- **Parameters:** type; capacity; geometry (pin diameter follows its joint).
- **Stretch and snap:** capacity snaps to the series; load pin sizes follow `pin_joint`.
- **Presets (6):** crane hoist load pin, outrigger load cell, shear beam 10 t, torque sensor.
- **Options:** dual bridge.
- **Interfaces:** in place of a pin (`M-PIN`); `E-CONN`.
- **Simulation:** reads the solver's force through the part with its accuracy and temperature drift.
- **Look:** pin with cable gland.
- **Use:** calibrated.
- **Vehicles:** CR, EX (option), FT, TH, W.
- **Phase:** 5 A.

### `sensor_electrical`: electrical sensor

- **Covers:** current sensors (shunts, Hall), battery sensors on the negative terminal, voltage dividers, insulation
  monitoring devices (IEC 61557-8) for high-voltage and IT systems, earth leakage sensors, and battery monitors (a
  shunt with a coulomb-counting display that shows state of charge, current and time remaining).
- **Parameters:** type; range; output.
- **Stretch and snap:** range snaps to the series.
- **Presets (7):** battery sensor (LIN), 500 A shunt, battery monitor with 500 A shunt, Hall 200 A, insulation monitor,
  residual current sensor.
- **Options:** none.
- **Interfaces:** `E-STUD` or around a conductor; `E-CONN`.
- **Simulation:** reads the network's real current or insulation resistance.
- **Look:** shunt block or ring.
- **Use:** fitted on cables.
- **Vehicles:** PU, SUV, SC, G1M, TR, MK.
- **Phase:** 2 B.

### `sensor_presence`: switch sensor

- **Covers:** limit switches, inductive and capacitive proximity switches, reed switches, door and bonnet switches, seat
  occupancy and belt switches, anti-two-block switches for cranes, chip detectors, rain and light sensors, keyless
  entry antennas.
- **Parameters:** principle; sensing range or actuator; output.
- **Stretch and snap:** snaps to the type.
- **Presets (12):** door switch, inductive M18 prox, limit switch with roller, anti-two-block switch with weight, seat
  belt switch, rain and light sensor, chip detector.
- **Options:** none.
- **Interfaces:** `M-BOLT`; `E-CONN`.
- **Simulation:** switches on the real position of its target; dirt, misalignment and wear cause faults.
- **Look:** small housings and actuators.
- **Use:** adjusted.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `sensor_ranging`: ranging sensor

- **Covers:** ultrasonic parking sensors (0.2 to 5 m), radar sensors (24 and 77 GHz) for distance and speed, lidar,
  radar altimeters.
- **Parameters:** type; range; field of view; output.
- **Stretch and snap:** snaps to the type.
- **Presets (5):** bumper ultrasonic, front radar, corner radar, radar altimeter.
- **Options:** heater.
- **Interfaces:** bumper or panel mount; `E-CONN` or bus.
- **Simulation:** sees what the world's geometry presents to it, with mud, snow and rain blinding it.
- **Look:** painted ultrasonic discs, radar behind a plain panel.
- **Use:** cleaned.
- **Vehicles:** PU, SUV, SC, HE (option), FT, FI.
- **Phase:** 2 B.

### `sensor_air_data`: air data and weather sensor

- **Covers:** pitot-static probes and static ports, angle-of-attack vanes, outside air temperature probes, stall warning
  vanes, anemometers and wind vanes (crane boom tips), humidity and rain sensors for gensets and buildings.
- **Parameters:** type; heating; range.
- **Stretch and snap:** snaps to the type.
- **Presets (6):** heated pitot, static port pair, OAT probe, stall warning vane, cup anemometer, wind vane.
- **Options:** heater.
- **Interfaces:** `F-SPIGOT` pitot-static lines; `E-CONN`.
- **Simulation:** reads the local airflow at its mounting (position error), ices up unheated (17.6a icing), blocked by
  insects or covers left on.
- **Look:** probes with red covers for parking.
- **Use:** covers removed before flight; heat switched on.
- **Vehicles:** LA, HE, CR.
- **Phase:** 5 A.

### `gnss_receiver`: satellite navigation receiver

- **Covers:** GNSS receivers with antennas for navigation, fleet tracking and machine guidance; aviation and marine
  receivers.
- **Parameters:** accuracy class; update rate; antenna.
- **Stretch and snap:** snaps to the class.
- **Presets (3):** vehicle receiver, aviation receiver, machine-guidance receiver.
- **Options:** dual antenna (heading).
- **Interfaces:** coaxial antenna lead; bus.
- **Simulation:** position with real error, lost under cover and in tunnels and valleys, multipath near buildings.
- **Look:** puck antenna on the roof.
- **Use:** none.
- **Vehicles:** SUV, LA, HE, BT, EX (option), FT, FI.
- **Phase:** 5 B.

### `laser_transmitter`: rotating laser transmitter

- **Covers:** self-levelling rotating construction lasers on a tripod that sweep a reference plane for machine
  guidance and site levelling: single-grade and dual-grade heads, and the interior levelling laser.
- **Parameters:** grade axes (level, one or two set grades); self-levelling range (about ±5°); accuracy class (about
  ±10 arc-seconds, about 1.5 mm at 30 m); working radius (a few hundred metres with a receiver); rotation speed;
  battery capacity (manufacturer-class figures; verify).
- **Stretch and snap:** snaps to the class.
- **Presets (3):** single-grade laser, dual-grade laser, interior levelling laser.
- **Options:** remote control; height-alert sensitivity; tripod (`structure.md`).
- **Interfaces:** sits on a tripod's 5/8-inch thread; charged on a placed charger through its charging socket.
- **Simulation:** the swept plane comes from the head's own true pose on its tripod, levelled by its own servo within
  its range, so a tripod on soft ground or a knocked leg tilts the plane until the height alert stops the beam. The beam
  is a ray against the world's geometry: anything solid between it and a receiver blocks it, and dust, rain and fog
  shorten its range. Its battery drains while it turns. It reads nothing and drives nothing; it only emits
  (`design/computers-hardware.md` §4.1).
- **Look:** a squat yellow or orange head with a rotating prism under a glass hood, a handle and a keypad.
- **Use:** none.
- **Vehicles:** EX, DZ (site equipment for their guidance).
- **Phase:** 5 B.

### `laser_receiver`: laser receiver

- **Covers:** machine-mounted laser receivers for grade guidance, and the hand-held staff receiver a surveyor clamps to
  a levelling staff.
- **Parameters:** detection window (about 100 to 300 mm of photodiodes); dead band (on-grade width); accuracy (about
  1–3 mm); output (discrete high, on-grade and low channels, or a deviation in mm on the bus); 360° or one-sided
  window (manufacturer-class figures; verify).
- **Stretch and snap:** snaps to the class.
- **Presets (2):** machine receiver, staff receiver.
- **Options:** magnetic or clamp mount; display and buzzer (staff receiver).
- **Interfaces:** machine receiver: supply 9–32 V, discrete outputs or bus, on a `guidance_mast` or a bracket; staff
  receiver: its own battery, clamped to a levelling staff.
- **Simulation:** reports where the transmitter's swept plane crosses its window, from its own pose on the body it is
  bolted to, only with a line of sight to the transmitter; outside the window or without a line of sight it reads
  nothing. A strobe or a reflection off glass gives a false hit, which it filters as real receivers do. The staff
  receiver is the surveyor's measuring instrument: a reading comes from where its staff stands, never from the
  terrain's true surface (`design/terrain.md` §4.4).
- **Look:** a ruggedised vertical bar with a strip of photodiode windows and three indicator lamps.
- **Use:** none.
- **Vehicles:** EX, DZ (option); site survey kit.
- **Phase:** 5 B.

### `guidance_mast`: guidance mast

- **Covers:** masts that carry a GNSS antenna or a laser receiver at a known offset above a blade's cutting edge or a
  bucket's linkage: fixed, telescopic and electric masts.
- **Parameters:** length (0.5 to 3 m); type (fixed, manually telescopic with detents, electric telescopic); section
  (round or square tube); mounting (blade bracket, isolated mount); the antenna or receiver mount at its top.
- **Stretch and snap:** stretches in length in 50 mm steps; telescopic masts snap to their detents.
- **Presets (3):** fixed mast, telescopic mast, electric mast.
- **Options:** vibration-isolated mount; quick-release top.
- **Interfaces:** bolts to a blade or boom bracket (`structure.md`); carries `gnss_receiver`'s antenna or a
  `laser_receiver` at its top; the electric mast takes a supply and a motor driver output and reports its extension.
- **Simulation:** a real structural member: its offset from the cutting edge is its geometry, so a bent mast, a wrong
  detent or a loose bracket moves the antenna and the computed edge is wrong by exactly that offset. Branches and
  doorways strike it; a strike bends or snaps it at its section's strength.
- **Look:** a yellow tube on a blade bracket, with the antenna or receiver on top and its cable coiled down the mast.
- **Use:** none.
- **Vehicles:** EX, DZ (option).
- **Phase:** 5 B.

## Cameras and radios

### `camera`: camera

- **Covers:** vehicle cameras (reversing, surround, mirror replacement, boom and hook cameras), dash cameras, security
  cameras; 0.3 to 8 megapixels; fisheye to telephoto.
- **Parameters:** sensor resolution; field of view; frame rate; low-light performance; housing; output (analogue,
  T1 Ethernet).
- **Stretch and snap:** snaps to the class.
- **Presets (6):** reversing camera 180°, hook camera, mirror camera, dash camera, CCTV dome.
- **Options:** washer; heater; infra-red illuminator.
- **Interfaces:** `M-BOLT` bracket; `D-ETH` or coaxial; `E-CONN` power.
- **Simulation:** the renderer draws its view from its mounting (plan, 12.3: cameras you place on vehicles); dirt and
  water on the lens blur it; low light adds noise; shown only where a screen's program displays it.
- **Look:** small housing with lens.
- **Use:** lens cleaned.
- **Vehicles:** PU, SUV, SC, CR, EX, TR, WL, AD, W.
- **Phase:** 2 B.

### `radio`: radio

- **Covers:** two-way radios (land mobile VHF and UHF, aviation airband 118 to 137 MHz with 8.33 kHz channels, marine
  VHF 156 to 162 MHz with DSC), broadcast receivers, aircraft transponders, keyless entry receivers (433.92 MHz), crane
  radio remote controls.
- **Parameters:** band; transmit power (0.5 to 25 W); channels; head (panel, remote); audio outputs.
- **Stretch and snap:** snaps to the band's channel plan.
- **Presets (8):** car radio receiver, airband transceiver, marine VHF 25 W, land mobile 25 W, transponder, keyless
  receiver, crane remote and receiver.
- **Options:** intercom; GNSS for DSC.
- **Interfaces:** coaxial antenna (`antenna`); `E-CONN`; bus.
- **Simulation:** range from power, antenna and terrain shadow; noise and squelch; radio traffic from the living world.
- **Look:** panel radio with display in the shared typeface.
- **Use:** tuned and keyed by the person.
- **Vehicles:** PU, SUV, SC, HE, LA, BT, CR, EX, TR, FT.
- **Phase:** 5 B.

### `antenna`: antenna

- **Covers:** whip, blade, shark-fin, patch, rubber duck and marine antennas.
- **Parameters:** band; length (follows the band's quarter or half wave); gain; mounting.
- **Stretch and snap:** length follows the band; mounts snap to their types.
- **Presets (6):** VHF whip, airband blade, marine 1 m whip, shark-fin combo, GNSS patch.
- **Options:** spring base.
- **Interfaces:** coaxial; `M-BOLT` or magnetic mount.
- **Simulation:** gain and pattern shaped by what surrounds it (a whip behind a cab shadows forward).
- **Look:** thin whips sway with motion.
- **Use:** none.
- **Vehicles:** PU, SUV, HE, LA, BT, CR, EX, TR.
- **Phase:** 5 B.
