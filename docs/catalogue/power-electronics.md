# Power electronics

Inverters, converters, chargers, supplies and transformers. Each converts power only between its placed terminals,
with real losses that heat it, real limits that derate it, and real faults. An inverter makes real AC (17.6a); a
charger is the only path from a socket into a battery.

### `inverter_traction`: traction inverter

- **Covers:** three-phase inverters for traction and drive motors: IGBT and SiC power stages, 20 to 400 kW, DC links of
  48 V to 800 V; motor controllers for hybrid modules and e-axles; rail traction converters to about 1 MW per motor
  on DC links to 3.6 kV; and rail auxiliary converters, which turn a train line or a locomotive's DC link into 400 V
  three-phase and 110 V DC for heating, air conditioning, lighting and battery charging (20 to 600 kVA).
- **Parameters:** rated power and phase current; DC link voltage range; switching device (IGBT, SiC); cooling (liquid
  plate, air); control (field-oriented, from a placed controller over the bus, or its own control board running a
  program); housing shape.
- **Stretch and snap:** power stretches freely; phase current snaps to module ratings; the housing follows the modules,
  DC link capacitor and cold plate.
- **Presets (8):** 120 kW 400 V (SUV rear), 100 kW 400 V hybrid module inverter (SUV), 15 kW 48 V, 350 kW 800 V,
  rail 500 kW.
- **Options:** active discharge; integrated DC-DC; resolver interface.
- **Interfaces:** `E-PWR` DC input and AC outputs; `E-CONN` and `D-CAN`; `F-SPIGOT` coolant.
- **Simulation:** switching and conduction losses into the cold plate; junction temperature with derating; current
  limits; field weakening in collaboration with the motor; desaturation faults, capacitor ageing; regeneration back
  into the DC link (no battery to take it, the DC link voltage rises and it trips).
- **Look:** cast aluminium housing with orange connectors, coolant spigots, low-voltage connector; cutaway shows modules
  and busbars.
- **Use:** isolated before work; DC link discharged and checked with a meter.
- **Vehicles:** SUV, SC (option), TR.
- **Phase:** 5 A.

### `dcdc_converter`: DC-DC converter

- **Covers:** isolated high-voltage to 12 V or 24 V converters (1 to 4 kW), non-isolated 12 V / 24 V / 48 V converters
  in both directions, battery-to-battery chargers, solar charge controllers (MPPT).
- **Parameters:** input and output voltage ranges; rated power; direction (buck, boost, bidirectional); isolation;
  cooling; control (fixed set point or from a controller).
- **Stretch and snap:** power stretches freely in the type's range; voltages snap to the system classes.
- **Presets (8):** 350 V to 14 V 2.5 kW (SUV), 12 to 24 V 20 A, 24 to 12 V 30 A, 48 to 12 V 3 kW, 12 V 30 A MPPT.
- **Options:** enable input; current limit setting.
- **Interfaces:** `E-PWR` or `E-STUD` power terminals; `E-CONN`; `F-SPIGOT` coolant on large ones.
- **Simulation:** efficiency curve by load; current limiting; thermal derating; output collapses when the input sags
  below range.
- **Look:** finned housing, labelled terminals.
- **Use:** enabled by its controller.
- **Vehicles:** SUV, CR (24 to 12 V), BT, W.
- **Phase:** 5 A.

### `charger_onboard`: on-board charger

- **Covers:** vehicle AC chargers (3.7 to 22 kW, single- and three-phase) that speak the control pilot of IEC 61851-1,
  with the inlet's lock actuator and proximity detection.
- **Parameters:** rated power; phases; DC output voltage range; cooling; inlet type (`E-EV`).
- **Stretch and snap:** power snaps to the common ratings (3.7, 7.4, 11, 22 kW).
- **Presets (4):** 7.4 kW single-phase (SUV), 11 kW three-phase, 22 kW three-phase.
- **Options:** bidirectional (vehicle-to-load).
- **Interfaces:** `E-EV` inlet; `E-PWR` to the battery; `E-CONN` and `D-CAN`; coolant.
- **Simulation:** draws within the pilot's offer at the voltage it measures (plan, 17.6a: fast DC charging is a
  separate station); power factor correction; CC/CV taper set by the battery's management; thermal derating.
- **Look:** finned or liquid-cooled box with orange cables to the inlet.
- **Use:** charging starts when the plug is in, locked, and the pilot agrees.
- **Vehicles:** SUV, SC (option).
- **Phase:** 5 A.

### `ac_dc_supply`: mains power supply and battery charger

- **Covers:** mains-powered DC supplies and float chargers: DIN-rail power supplies (24 V 2.5 to 40 A), lead-acid and
  lithium float chargers (12 and 24 V, 5 to 60 A), workshop battery chargers, rectifiers for DC loads.
- **Parameters:** mode (constant-voltage supply, multi-stage charger with chemistry profile); output voltage and
  current;
  input range (85 to 264 V AC); mounting (DIN rail, wall, portable).
- **Stretch and snap:** output current snaps to the series; voltages to the system classes.
- **Presets (8):** 24 V 5 A DIN supply, 24 V 20 A charger, 12 V 10 A workshop charger, 24 V 5 A DIN charger, 12 V 40 A
  marine charger.
- **Options:** temperature-compensated charging; alarm relay.
- **Interfaces:** `E-TERM` or `E-MAINS` input; `E-TERM` or `E-STUD` output.
- **Simulation:** charging stages (bulk, absorption, float) on the battery's model; current limit; derating with heat.
- **Look:** DIN module with front labels, or a portable charger with clamps.
- **Use:** plugged in; float chargers keep standby batteries ready.
- **Vehicles:** G20, G250, G1M, BT, W.
- **Phase:** 5 A.

### `motor_drive_lv`: low-voltage motor drive

- **Covers:** speed controllers for low-voltage motors: brushless controllers for drones and fans, PWM controllers for
  brushed DC motors (pumps, winches, hoists), H-bridges for reversible drives; 12 to 96 V, 5 to 600 A.
- **Parameters:** motor type; voltage; current rating; control input (PWM signal, bus, analogue).
- **Stretch and snap:** current snaps to the series.
- **Presets (6):** 40 A drone controller, 120 A brushless, 50 A PWM pump controller, 400 A winch controller.
- **Options:** regenerative braking; reversing contactor.
- **Interfaces:** `E-STUD` power; `E-CONN` signal.
- **Simulation:** switching losses, current limit, thermal shutdown; drives only when commanded by a wire.
- **Look:** small finned module.
- **Use:** commanded by a controller.
- **Vehicles:** players' drones and builds; W.
- **Phase:** 5 B.

### `vfd`: variable-frequency drive

- **Covers:** variable-frequency drives for induction and PM motors (IEC 61800), 0.37 to 500 kW at 230 V and 400 V,
  wall-mounted and cabinet; soft starters as a variant.
- **Parameters:** rated power; supply; control mode (V/f, vector); braking chopper and resistor; filters.
- **Stretch and snap:** power snaps to the series.
- **Presets (8):** 2.2 kW, 7.5 kW, 30 kW, 160 kW drives, 45 kW soft starter.
- **Options:** EMC filter; harmonic filter; bus interface (`D-485`).
- **Interfaces:** `E-TERM` power; `E-CONN` and bus.
- **Simulation:** ramps motors without inrush (a set that starts large motors on drives keeps its voltage); harmonic
  currents load the generator; overheats; trips on faults.
- **Look:** wall unit with keypad and display.
- **Use:** parameters set on its keypad.
- **Vehicles:** G1M (fans option), W.
- **Phase:** 5 B.

### `transformer`: transformer

- **Covers:** single- and three-phase transformers: control transformers (50 VA to 5 kVA), isolation transformers,
  dry-type distribution transformers (25 to 2,500 kVA), oil-immersed distribution transformers (IEC 60076, 25 to
  2,500 kVA, 11 kV / 400 V), step-up transformers for generating sets to medium voltage, rail traction transformers.
- **Parameters:** rating; primary and secondary voltages; vector group (Dyn11 and others); impedance (4 to 8 %); cooling
  (ONAN, AN, AF); tap changer (off-load ±2 × 2.5 %).
- **Stretch and snap:** rating snaps to the IEC preferred series; voltages to IEC 60038; the tank or core grows with the
  rating.
- **Presets (12):** 230/24 V 250 VA control transformer, 400/230 V 10 kVA isolation, 500 kVA 11 kV/400 V pole-mount,
  1,600 kVA 400 V/11 kV step-up (1 MW set export), traction transformer.
- **Options:** temperature monitor; Buchholz relay (oil); surge arresters.
- **Interfaces:** `E-BUS` or bushings; `E-STUD`; `earthing`.
- **Simulation:** phasor model with magnetising inrush on energising (17.6a), copper and iron losses heating oil and
  windings, insulation ageing, overload, tap position.
- **Look:** finned tank with bushings, nameplate in our style, humming at load.
- **Use:** taps changed off-load.
- **Vehicles:** G1M (export option), TR, W (grid).
- **Phase:** 5 B.

### `pv_module`: solar module

- **Covers:** photovoltaic modules (IEC 61215), 20 to 450 W, rigid and flexible.
- **Parameters:** cell count and type; rated power; frame; mounting.
- **Stretch and snap:** cell count whole, the module follows; power from cells.
- **Presets (4):** 100 W 12 V, 400 W, flexible 50 W marine.
- **Options:** bypass diodes (inside, real).
- **Interfaces:** `E-PWR` DC connectors.
- **Simulation:** I-V curve from irradiance and temperature; shading of single cells; dirt.
- **Look:** cells and busbars, aluminium frame.
- **Use:** cleaned.
- **Vehicles:** BT, W.
- **Phase:** 7 C.
