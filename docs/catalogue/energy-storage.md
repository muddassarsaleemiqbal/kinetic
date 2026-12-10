# Energy storage

Batteries, tanks, gas cylinders and accumulators. Each holds a real quantity (charge, litres of fuel, moles of gas,
oil under nitrogen) that only placed conductors, pipes and hoses can take in or out.

### `battery_lead_acid`: lead-acid battery

- **Covers:** 12 V and 6 V starting batteries (flooded, enhanced flooded, AGM), deep-cycle and VRLA batteries, 2 V cells
  for stationary banks; 7 to 250 Ah; dimensions to EN 50342-2 case families and the common SAE group sizes.
- **Parameters:** nominal voltage; capacity (20 h rate); cold cranking current (EN 50342-1 or SAE J537); technology;
  case size; terminal type (`E-POST` conical, stud, side); vent; details (optional): capacity at its rate, cold
  cranking current, charge voltages, cycle life to a depth of discharge.
- **Stretch and snap:** capacity and case snap to the standard case series (batteries are sold in them); a bank is
  several placed batteries wired in series and parallel.
- **Presets (17):** 12 V 80 Ah 760 A (Pickup), 12 V 70 Ah AGM (SUV auxiliary), 12 V 110 Ah deep-cycle (leisure and
  off-grid), 12 V 225 Ah (crane, two in series for 24 V), 12 V 35 Ah aircraft, 12 V 18 Ah VRLA (load bank control), 2 V
  400 Ah cell.
- **Options:** hold-down clamp and tray (generated to fit); battery sensor (`sensor_electrical`); heater pad.
- **Interfaces:** `E-POST` terminals; `M-CLAMP` hold-down.
- **Simulation:** the validated lead-acid model of the first game (plan, 5.5): open-circuit voltage from state of
  charge,
  internal resistance rising in the cold, Peukert capacity, gassing at high charge voltage, sulphation when left flat,
  freezing when discharged, self-discharge, ageing; cells modelled individually so one bad cell shows.
- **Look:** case with our label, vent caps, terminal covers red and black, acid creep on old terminals.
- **Use:** tested with a meter; charged; jump-started (`jump_leads` in `tools.md`).
- **Vehicles:** PU, SUV (12 V), SC, HE, LA, BT, G20, G250, G1M, CR, EX, TR, FT, BH, WL, DZ, AD, TH, CP, MK.
- **Phase:** 2 A.

### `battery_lithium`: lithium-ion battery

- **Covers:** packs built cell by cell: cylindrical (18650, 21700, 4680 formats), prismatic and pouch cells; chemistries
  NMC, NCA, LFP and LTO; 12 V auxiliary packs to 800 V traction packs; 0.1 to 200 kWh; drone packs; drop-in lithium
  iron phosphate batteries in lead-acid case sizes with a built-in management system, and 48 V rack modules for
  off-grid and stationary storage.
- **Parameters:** cell format and chemistry; series and parallel counts (sets voltage and capacity); module grouping;
  battery management system (cell monitoring, balancing, contactors and fuses inside the pack as placed sub-parts);
  cooling (air, cold plate with coolant ports, immersion); enclosure shape (fitted to space, floor pack, box); details
  (optional): capacity, maximum continuous charge and discharge current, management cut-offs (cell voltages, low-
  temperature charge limit).
- **Stretch and snap:** series and parallel counts are whole numbers and the enclosure grows with the cells at their
  real spacing; cell dimensions snap to their format; the enclosure's outline is free around them.
- **Presets (12):** 18 kWh 350 V plug-in hybrid pack (SUV), 12 V LFP auxiliary, 12.8 V 100 Ah LFP drop-in battery,
  48 V 100 Ah LFP rack module (5 kWh), 48 V 2 kWh mild-hybrid pack, 6S drone pack, 80 kWh 400 V floor pack, 400 V
  stationary rack.
- **Options:** service disconnect; pre-charge circuit; heater; fire barrier between modules.
- **Interfaces:** `E-PWR` high-voltage terminals with interlock; `E-CONN` and `D-CAN` for the management system;
  `F-SPIGOT` coolant; `M-BOLT` mounts.
- **Simulation:** cell by cell (17.6a): open-circuit voltage curves per chemistry, resistance and capacity by
  temperature and age, heat generation and conduction to the cold plate, balancing, lithium plating when charged
  cold, calendar and cycle ageing, thermal runaway propagating cell to cell with gas venting and fire.
- **Look:** enclosure with orange connectors and warning labels; cutaway shows cells, busbars and cooling plates.
- **Use:** isolated with its service disconnect before work; charged through placed chargers only.
- **Vehicles:** SUV, SC (option), MK, W (stationary storage).
- **Phase:** 5 A.

### `tank_liquid`: liquid tank

- **Covers:** every tank for a liquid on a vehicle or a machine: fuel (petrol, diesel, aviation), diesel exhaust fluid,
  water, washer fluid, engine and gear oil, coolant expansion tanks (pressurised), fresh and grey water; integral wing
  tanks and bladders for aircraft; bunded base tanks for generator sets; and transport tanks, the self-supporting
  barrels of road tankers and rail tank wagons, with shells and heads to RID and ADR chapter 6.8 for their tank code and
  tank wagon equipment to EN 12561 (manlids, bottom outlets, walkways); 1 L to 120 m³.
- **Parameters:** shape (any, fitted to the space by the player: drawn outline, lofted section, or a box with fillets);
  material (blow-moulded HDPE, steel, stainless, aluminium, GRP, rubber bladder); wall thickness; baffles (placed
  planes with holes); fittings (filler, sender, pick-up and return, vent and rollover valve, drain, sight glass,
  pressure cap, manlid, bottom outlet seat, saddles for a self-supporting barrel) placed on its surface; double wall or
  bund; tank code (transport tanks), which sets the minimum shell thickness and the openings allowed.
- **Stretch and snap:** shape and capacity are free (capacity is computed from the shape); wall thickness snaps to the
  material's gauges; fittings keep their real sizes and threads.
- **Presets (15):** rail tank wagon barrel 95 m³ for diesel, pickup 98 L saddle tank (HDPE), SUV 50 L tank, aircraft
  wing tank, helicopter 100 L tank, boat under-floor 150 L, genset bunded base tank 400 L, 1 MW day tank 1,000 L,
  crane 400 L steel tank, DEF 20 L, coolant expansion tank with 1.1 bar cap, pickup DEF tank 21 L heated.
- **Options:** fuel cooler return; evaporative canister; heated pick-up; lockable filler.
- **Interfaces:** `F-FILL` filler; `F-PORT` or `F-SPIGOT` outlets and returns; `E-CONN` sender; `M-CLAMP` straps or
  `M-BOLT` feet.
- **Simulation:** liquid mass as a dynamic sloshing mass (17.6a) damped by baffles; pick-up starves on steep slopes
  and low levels; vents and pressure caps hold pressure; leaks at punctures and seams; fuel vapour; water condensing
  in diesel tanks; freezing water and DEF; a part-filled unbaffled barrel surges fore and aft in braking (which is why
  tank wagons are filled close to full or carry baffles).
- **Look:** mould parting lines, strap channels, translucent level visible on plastic tanks, sender and lines on top.
- **Use:** filled at its filler by a nozzle that fits; drained; level read on gauges or sight glasses.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `pressure_vessel`: gas cylinder and air receiver

- **Covers:** air receivers for air brakes and air systems (EN 286-2, steel and aluminium, 5 to 1,000 L, including
  rail main and auxiliary reservoirs and air suspension reservoirs), LPG tanks,
  compressed natural gas cylinders (types 1 to 4), nitrogen, oxygen and acetylene bottles, fixed fire suppression
  cylinders, breathing air bottles.
- **Parameters:** role; volume; working pressure; construction (steel, aluminium, composite-wrapped); valves (drain,
  safety, check, cylinder valve); mounting; details (optional): volume, maximum working pressure, test pressure,
  safety valve setting.
- **Stretch and snap:** volume stretches freely within the cylinder's diameter series; diameter snaps to the series;
  working pressure snaps to the role's standard ratings.
- **Presets (15):** air receiver 30 L 12.5 bar, air receiver 60 L, workshop receiver 100 L 11 bar, workshop receiver
  270 L 11 bar, rail auxiliary reservoir 150 L, LPG 60 L, CNG type 4 80 L, nitrogen bottle, CO2 suppression cylinder
  45 kg.
- **Options:** automatic drain valve; pressure gauge; protective cage.
- **Interfaces:** `F-AIR` or `F-PORT` ports; `M-CLAMP` straps.
- **Simulation:** gas law with temperature; water collecting in air receivers until drained; bursts above its test
  pressure; safety valve lifts at set pressure.
- **Look:** painted cylinders with drain valve at the bottom, stamped data plate in our typeface.
- **Use:** drained daily (air receivers); bottles swapped.
- **Vehicles:** CR, TR, G1M (fire suppression), FT, FI, CP, MK, W.
- **Phase:** 2 B.

### `accumulator_hydraulic`: hydraulic accumulator

- **Covers:** bladder, piston and diaphragm accumulators (0.075 to 50 L, to 350 bar), nitrogen precharged, for pilot
  supplies, brakes, suspension, shock absorption and energy storage.
- **Parameters:** type; volume; working pressure; precharge pressure; port.
- **Stretch and snap:** volume snaps to the series (0.16, 0.32, 0.75, 1, 2.5, 4, 10, 20, 32, 50 L common); precharge is
  free within limits.
- **Presets (8):** 0.75 L pilot accumulator (excavator), 4 L brake accumulator, 0.32 L diaphragm suspension sphere.
- **Options:** safety block with relief and dump valve.
- **Interfaces:** `F-PORT`; `M-CLAMP`.
- **Simulation:** gas law (polytropic) with precharge; bladder failure loses the gas and the accumulator stops
  working; stored energy stays dangerous after shutdown until dumped.
- **Look:** spherical or bottle shape, gas valve cap, warning label.
- **Use:** precharge checked with a gauge; dumped before work.
- **Vehicles:** EX, CR, FT, FI, WL, AD.
- **Phase:** 5 A.
