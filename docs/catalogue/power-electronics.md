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
  in both directions, battery-to-battery chargers, and solar charge controllers (PWM, and MPPT with photovoltaic inputs
  to 100, 150 or 250 V open-circuit, 10 to 100 A of battery current, with charge profiles for lead-acid and lithium
  iron phosphate).
- **Parameters:** input and output voltage ranges; rated power; direction (buck, boost, bidirectional); isolation;
  cooling; control (fixed set point or from a controller); charge profile (solar and battery-to-battery chargers);
  details (optional): maximum PV open-circuit voltage, maximum PV short-circuit current, maximum battery current,
  efficiency curve, charge voltages.
- **Stretch and snap:** power stretches freely in the type's range; voltages snap to the system classes.
- **Presets (11):** 350 V to 14 V 2.5 kW (SUV), 12 to 24 V 20 A, 24 to 12 V 30 A, 48 to 12 V 3 kW, battery-to-battery
  charger 12 V 30 A, small MPPT 100 V 20 A, MPPT 150 V 60 A, large MPPT 250 V 100 A, PWM controller 12 V 10 A.
- **Options:** enable input; current limit setting.
- **Interfaces:** `E-PWR` or `E-STUD` power terminals; `E-CONN`; `F-SPIGOT` coolant on large ones.
- **Simulation:** efficiency curve by load; current limiting; thermal derating; output collapses when the input sags
  below range; an MPPT controller tracks the array's real maximum power point from the modules' I-V curves, and a
  string whose cold-morning open-circuit voltage exceeds its input limit damages it (the classic design error, which
  the builder warns about).
- **Look:** finned housing, labelled terminals.
- **Use:** enabled by its controller.
- **Vehicles:** SUV, CR (24 to 12 V), BT, MK, W.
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
  wall-mounted and cabinet, including single-phase-input drives for workshop machines. Soft starters, which control
  voltage but not frequency, are `soft_starter`.
- **Parameters:** rated power; supply; control mode (V/f, vector); braking chopper and resistor; filters; details
  (optional): rated output current, overload rating, motor data (rating plate), ramp times.
- **Stretch and snap:** power snaps to the series.
- **Presets (8):** small 0.75 kW single-phase input, 2.2 kW, 7.5 kW, 30 kW, 55 kW pump drive, 160 kW.
- **Options:** EMC filter; harmonic filter; bus interface (`D-485`).
- **Interfaces:** `E-TERM` power; `E-CONN` and bus.
- **Simulation:** ramps motors without inrush (a set that starts large motors on drives keeps its voltage); harmonic
  currents load the generator; overheats; trips on faults.
- **Look:** wall unit with keypad and display.
- **Use:** parameters set on its keypad.
- **Vehicles:** G1M (fans option), MK, W.
- **Phase:** 5 B.

### `transformer`: transformer

- **Covers:** single- and three-phase transformers: control transformers (50 VA to 5 kVA), isolation transformers,
  dry-type distribution transformers (25 to 2,500 kVA), oil-immersed distribution transformers (IEC 60076, 25 to
  2,500 kVA, 11 kV / 400 V), step-up transformers for generating sets to medium voltage, rail traction transformers.
- **Parameters:** rating; primary and secondary voltages; vector group (Dyn11 and others); impedance (4 to 8 %); cooling
  (ONAN, AN, AF); tap changer (off-load ±2 × 2.5 %).
- **Stretch and snap:** rating snaps to the IEC preferred series; voltages to IEC 60038; the tank or core grows with the
  rating.
- **Presets (12):** 230/24 V 250 VA control transformer, 400/230 V 10 kVA isolation, 200 kVA 11 kV/400 V pole-mount,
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

- **Covers:** photovoltaic modules (IEC 61215 and IEC 61730), 20 to 600 W, rigid and flexible, monocrystalline and
  polycrystalline, half-cell and bifacial; wired into strings in series and parallel with two-pole PV connectors (IEC
  62852) and PV cable.
- **Parameters:** cell count and type; rated power; frame; mounting (roof rails, ground frame, flexible bonded);
  details (optional): the datasheet's STC figures (Pmax, Voc, Isc, Vmp, Imp), temperature coefficients and nominal
  operating cell temperature.
- **Stretch and snap:** cell count is whole and the module follows; power comes from the cells; a string is several
  placed modules.
- **Presets (6):** small 100 W 12 V (about 22 V Voc), 400 W monocrystalline (about 41 V Voc), 450 W half-cell (about 50
  V Voc), bifacial 550 W, flexible 50 W (boat), 20 W trickle charger.
- **Options:** bypass diodes (inside, real); mounting kit.
- **Interfaces:** `E-PWR` PV connectors; `M-BOLT` frame clamps.
- **Simulation:** I-V curve from irradiance (the sky model's sun, cloud and season) and cell temperature; open-circuit
  voltage rising in the cold; shading of single cells, with the bypass diodes; dirt and snow cover.
- **Look:** cells and busbars under glass, aluminium frame, junction box with leads.
- **Use:** cleaned; strings measured with the `multimeter`.
- **Vehicles:** BT, MK, W.
- **Phase:** 5 A.

### `soft_starter`: soft starter

- **Covers:** soft starters for three-phase induction motors (IEC 60947-4-2), 3 to 1,000 kW: thyristor pairs in two or
  three phases with a bypass contactor, voltage-ramp and current-limit starts, soft stops for pumps, kick start.
- **Parameters:** rating; controlled phases; start mode (voltage ramp, or current limit at about 3 to 4 times full-load
  current); ramp times; bypass; connection (in line or inside the delta); details (optional): rated current, starts
  per hour, current limit.
- **Stretch and snap:** ratings snap to the series.
- **Presets (6):** small 7.5 kW, 15 kW, 45 kW, 110 kW, pump starter with soft stop 30 kW, inside-delta 250 kW.
- **Options:** built-in motor protection; bus interface (`D-485`).
- **Interfaces:** `E-TERM` power and control.
- **Simulation:** phase-angle control lowers the motor's voltage, so the starting current falls and the torque falls
  with the square of the voltage (a fan starts softly, a loaded conveyor may not start at all); harmonics during the
  ramp; thyristors heat until the bypass closes at speed; too many starts an hour trip it on temperature.
- **Look:** compact unit with a heatsink and setting dials.
- **Use:** ramp time and current limit set on its dials.
- **Vehicles:** MK, W.
- **Phase:** 5 B.

### `inverter_charger`: battery inverter, inverter-charger and UPS

- **Covers:** battery inverters and the units built around them: stand-alone sine-wave inverters (0.3 to 10 kVA from
  12, 24 or 48 V), inverter-chargers with an AC input transfer relay and a multi-stage charger, hybrid solar inverters
  with built-in MPPT inputs, and uninterruptible power supplies (offline, line-interactive and online
  double-conversion, IEC 62040-3, 0.5 to 500 kVA); batteries are always separate placed banks.
- **Parameters:** rating (continuous and surge); battery voltage; topology (stand-alone, inverter-charger, hybrid,
  online UPS); charger current and charge profile; transfer time; PV inputs (hybrids); parallel and three-phase
  stacking; details (optional): continuous and peak power, efficiency curve, no-load draw, low-voltage cut-off, charger
  current, transfer time, PV input limits.
- **Stretch and snap:** ratings snap to the series; stacks grow in whole units.
- **Presets (9):** small inverter 12 V 500 VA, camper inverter-charger 12 V 1.6 kVA, off-grid inverter-charger 24 V
  3 kVA, off-grid hybrid 48 V 5 kVA with a 250 V MPPT input, three-phase stack 48 V 15 kVA, marine inverter-charger 24 V
  3 kVA, office UPS 1 kVA line-interactive, server UPS 10 kVA online, facility UPS 200 kVA online.
- **Options:** battery temperature sensor; remote panel (`screen`); generator start contact.
- **Interfaces:** `E-STUD` battery terminals; `E-TERM` or `E-MAINS` AC in and out; `E-PWR` PV inputs; `D-CAN` or
  `D-485`.
- **Simulation:** makes AC from the battery through a real inverter model: an efficiency curve and a no-load draw (an
  idle inverter flattens a small bank overnight), surge capacity for motor starts, a low-voltage cut-off read at its own
  terminals (thin battery cables drop the voltage and trip it early); charges by the battery's profile; transfers to
  the AC input within its transfer time (none for an online UPS); derates when hot.
- **Look:** wall unit with cooling fins, battery terminals under a cover, a status display.
- **Use:** switched on; settings chosen on its display; the battery isolated before work.
- **Vehicles:** BT, MK, W.
- **Phase:** 5 A.
