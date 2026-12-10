# Electric machines

Motors, alternators and actuators. A motor turns only what its shaft reaches through placed parts, and only when a
placed drive or switch feeds it from a placed source. Generators for alternating-current installations (generating
sets) are `generator_synchronous` in `ac-power.md`; starter motors are in `engines.md`.

### `motor_pm`: permanent-magnet motor

- **Covers:** permanent-magnet synchronous and brushless DC machines, from 10 W fan and pump motors to 400 kW traction
  motors: surface and interior magnets, inner and outer rotors, axial flux (thin hybrid modules), 3,000 to 20,000 rpm;
  motoring and generating.
- **Parameters:**
  - stator outside diameter and stack length;
  - pole count; winding (turns, parallel paths, star or delta); magnet grade and arrangement;
  - cooling (air, water jacket, oil spray); rated voltage class (12 V to 800 V DC link);
  - shaft (spline, key, hollow); mounting (IEC 60072 flange, bespoke flange, bearingless rotor for hybrid modules).
- **Stretch and snap:** diameter and stack length stretch freely; torque and power follow from the electromagnetic
  model (torque scales with rotor volume times shear stress, about 20 to 60 kN/m² for traction motors); poles and
  turns are whole numbers; shafts and flanges snap to their standards.
- **Presets (16):**
  - 120 kW interior-PM traction motor (SUV rear axle);
  - 100 kW axial-flux hybrid module between engine and gearbox (SUV);
  - 15 kW belt or crank starter-generator (SUV);
  - 50 W cooling fan motor; 300 W pump motor; 2 kW drone and propeller motor; 350 kW sports traction motor.
- **Options:** resolver or encoder (with `sensor_position`); winding temperature sensors; integrated reduction (use
  `gearbox_fixed`).
- **Interfaces:** `M-SPLINE` or `M-KEY` shaft; `M-FLANGE`; `E-PWR` three-phase terminals; `E-CONN` sensors; `F-PORT`
  coolant.
- **Simulation:**
  - d-q machine model with field weakening above base speed (17.6a), torque from inverter-imposed currents only;
  - copper, iron and magnet losses heating the winding and magnets;
  - magnets demagnetise above their temperature limit; insulation ages with heat;
  - bearing currents and wear; back-EMF at speed even with the inverter off (a spinning PM motor is a generator).
- **Look:** cutaway shows the rotor turning, winding end-turns in copper, orange high-voltage cables at the terminal
  box, coolant hoses.
- **Use:** insulation tested with a meter; isolated before work.
- **Vehicles:** SUV, SC (option), W (pumps, fans); small sizes drive fans and pumps on every vehicle.
- **Phase:** 5 A.

### `motor_induction`: induction motor

- **Covers:** three-phase squirrel-cage induction motors to IEC 60034, in IEC 60072 frames 56 to 355 (0.09 to 315 kW at
  50 Hz, 2, 4, 6 and 8 poles, efficiency classes IE1 to IE4 per IEC 60034-30-1), single-phase capacitor motors, and
  induction traction motors for rail.
- **Parameters:** frame size; rated power; poles; voltage and connection (230/400 V star or delta); mounting (B3, B5,
  B14); efficiency class; enclosure (IP55 typical); cooling (TEFC, forced); details (optional): the nameplate's
  rated current, speed, efficiency and power factor, starting current ratio and torque.
- **Stretch and snap:** frame size and power snap to the IEC series, since standard motors exist in it; traction
  motors stretch freely in diameter and length like `motor_pm`.
- **Presets (24):** the IEC series 0.37 to 315 kW in 4-pole, plus 1.1 kW radiator fan (2-pole), 7.5 kW load bank fan,
  400 kW rail traction motor.
- **Options:** brake (spring-applied); encoder; thermistors; space heater.
- **Interfaces:** `M-FLANGE` IEC; `M-KEY` shaft; `E-STUD` terminal box (six terminals with links); `E-CONN`.
- **Simulation:** equivalent-circuit model with slip, starting current at 5 to 8 times rated (direct-on-line inrush
  dips a generating set's voltage, 17.6a), star-delta and drive starting; overheats when stalled or single-phased;
  bearings wear.
- **Look:** cooling fins at true pitch, fan cowl, rating plate in our style, terminal box with cable glands.
- **Use:** wired star or delta at its terminal box links.
- **Vehicles:** G1M (radiator fans), G250 (load bank fans), TR, CP, MK, W.
- **Phase:** 2 B.

### `motor_dc`: brushed DC motor

- **Covers:** permanent-magnet and wound-field brushed DC motors from 1 W to about 10 kW: wiper, window, seat, lock,
  mirror, blower and fan motors; winch, pump and hoist motors; worm-geared motors.
- **Parameters:** frame diameter and length; voltage (12, 24, 48 V); field type (PM, series, shunt); gearhead (worm,
  spur, planetary, with ratio); duty rating.
- **Stretch and snap:** size stretches freely within the type; gear ratios snap to whole-tooth ratios.
- **Presets (16):** wiper motor 12 V with park switch, window motor, blower motor 250 W, 6 kW winch motor, 12 V pump
  motor.
- **Options:** park switch; thermal cut-out; brake.
- **Interfaces:** `M-KEY` or `M-SPLINE` shaft; `M-BOLT`; `E-BLADE` or `E-STUD` terminals.
- **Simulation:** torque from current, back-EMF from speed, brush wear and sparking, stall current heating the winding;
  dies when its brushes wear out or it floods.
- **Look:** can with brush holders, worm gear visible on geared motors.
- **Use:** replaced when dead; brushes replaced on large ones.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `alternator_vehicle`: vehicle alternator

- **Covers:** claw-pole alternators with built-in rectifiers and regulators for 12 V and 24 V systems, 50 to 300 A;
  brushless heavy-duty alternators; belt- or gear-driven.
- **Parameters:** rated current and voltage; pulley (poly-V or V); regulator set point (14.4 V or 28.4 V typical);
  mounting (pad or hinge); cooling (internal fans, external fan).
- **Stretch and snap:** sized by rated current, which snaps to the series; the pulley stretches within belt limits.
- **Presets (8):** 150 A 12 V (Pickup), 80 A 24 V (genset), 110 A 24 V (crane), 60 A 12 V aircraft, 200 A 12 V.
- **Options:** controller-driven regulator (smart charging over LIN); second regulator for dual batteries.
- **Interfaces:** `M-BELT` or `M-GEAR`; `M-BOLT` mounts; `E-STUD` B+ output; `E-CONN` sense and lamp.
- **Simulation:** output current against speed (zero below cut-in, rated at about 6,000 alternator rpm); excitation from
  the regulator; diode failure gives ripple and drains the battery; a slipping belt cuts output; drag torque on the
  engine.
- **Look:** fan and pulley spinning, vents, B+ stud with a boot.
- **Use:** belt tension checked; output tested with a meter.
- **Vehicles:** PU, SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR, FT, BH, WL, AD, TH, CP.
- **Phase:** 2 A.

### `actuator_electric`: electric actuator

- **Covers:** linear screw-jack actuators (stroke 20 to 600 mm, force 50 N to 10 kN), rotary actuators for dampers,
  valves, throttles and flaps, small solenoids (fuel shut-off, locks), servo-positioned trim and flap actuators.
- **Parameters:** type; stroke or rotation; force or torque; speed; voltage; feedback (potentiometer, Hall); end
  fittings.
- **Stretch and snap:** stroke and body length stretch freely within the type's ratio; force snaps to the series.
- **Presets (10):** flap actuator 12 V, louvre actuator 24 V, damper actuator, fuel stop solenoid, headlamp levelling,
  seat motor.
- **Options:** limit switches; manual override.
- **Interfaces:** `M-PIN` ends or `M-SPLINE` shaft; `E-CONN`.
- **Simulation:** motor through the screw or gear with its efficiency (screw jacks hold load when unpowered, others
  back-drive); stalls and draws current at its ends; freezes in ice.
- **Look:** motor and gearbox body with a rod or shaft.
- **Use:** driven by a switch or a controller.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.
