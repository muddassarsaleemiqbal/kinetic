# Lighting

Lamps are modelled as they are built: a lens, a reflector or projector, and bulbs or LEDs, lit only by the current
that reaches them, with a real light output in lumens that the renderer uses (plan, 18.4a). One `lamp` family covers
every vehicle lamp and, through `world.md`, the world's luminaires. The first game's 82 fixed lamp parts (`headlight`,
`tail_light`, `nav_light_red`, `genset_1250_batten`, `lamp_oil`...) become presets of `lamp`, `emitter` and the
tell-tale `indicator_lamp` in `controls.md`.

### `lamp`: lamp

- **Covers:** every lamp with a lens of any outline: headlamps (reflector and projector, low and high beam), daytime
  running, position, stop, direction indicator, rear fog, front fog, reversing, number plate, side marker and
  end-outline
  lamps; work lamps; interior lamps (dome, map, footwell, load space); aviation position, anti-collision and landing
  lamps; marine navigation lights; LED strips; building and street luminaires (`world.md`).
- **Parameters:**
  - lens outline drawn on the body or panel, and lens depth;
  - housing depth and shape (follows the space behind the lens);
  - optics per function: reflector facets, projector module, light guide, TIR optics;
  - emitters (from `emitter`) and their arrangement;
  - function, which sets the photometric target: UN ECE R48 installation, R112 and R149 headlamps, R7 position and
    stop, R6 indicators, R23 reversing, R19 fog, R87 daytime; aviation position lights by their angular colour
    sectors; marine lights by COLREG Annex I sectors;
  - lens material (polycarbonate, PMMA, glass) and colour; levelling (manual or motor).
- **Stretch and snap:** the lens outline, depth and housing stretch freely; emitter counts are whole numbers at their
  real pitch; the photometric pattern is computed from the optics, and the builder shows whether the lamp meets its
  function's minimum intensities and angles.
- **Presets (40):** round 7 in headlamp, rectangular projector headlamp, LED strip DRL, combination tail lamp, side
  repeater, number plate lamp, LED work lamp 2,500 lm, dome lamp, aviation position lights red, green and white, strobe,
  landing lamp, marine masthead light.
- **Options:** washer jet; heated lens (LED headlamps clear snow poorly without one); integrated indicator; customised
  graphics (drawn light guide paths); the bulbs in its sockets, chosen as **service inserts** from `emitter`.
- **Interfaces:** `M-BOLT` or clips to an opening; `E-CONN` per function; levelling actuator.
- **Simulation:**
  - light output from each emitter's current and temperature; filament bulbs dim with voltage, LEDs hold until their
    driver drops out;
  - lens and housing temperature; condensation inside a cracked lens;
  - a broken lens or a dead emitter shows as it would; headlamp aim from mounting and levelling.
- **Look:** reflector facets and projector lens drawn true; lit areas glow from the emitters' simulated output; the lit
  pattern on the road comes from the photometry.
- **Use:** bulbs changed from behind; aim adjusted with its screws.
- **Vehicles:** every vehicle, W.
- **Phase:** 2 A.

### `emitter`: bulb and LED

- **Covers:** replaceable light sources: filament bulbs of the UN ECE R37 categories (H1, H4, H7, H11, P21W, P21/5W,
  W5W,
  R10W, C5W and others), halogen and incandescent work bulbs, LED modules (UN ECE R128 replaceable LED and fixed LED
  boards), HID burners as an option, LED drivers.
- **Parameters:** category; voltage (12 or 24 V); wattage or drive current; colour temperature or colour; base.
- **Stretch and snap:** categories and bases snap to the standard; LED boards stretch freely in LED count.
- **Presets (24):** H4 60/55 W, H7 55 W, H11, P21W, P21/5W, W5W, R10W, C5W, 24 V versions, LED module 1,000 lm.
- **Options:** none.
- **Interfaces:** standard bases into `lamp` sockets; `E-CONN` for LED boards.
- **Simulation:** filament resistance cold and hot (inrush), light output and colour by voltage, filament life by
  voltage and shock; LEDs' junction temperature and lumen depreciation.
- **Look:** filament glow at its temperature; LEDs as point emitters.
- **Use:** blown bulbs replaced by hand. A replaceable light source is a **service insert** of its `lamp`: chosen on the
  lamp's card in the builder (category, long-life or high-output version, colour temperature; a long-life bulb lasts
  about twice as long with less light, a high-output one gives more light and lasts about half as long) and carried
  as a spare. LEDs fixed on a board are inside the lamp and are not inserts.
- **Vehicles:** every vehicle, W.
- **Phase:** 2 A.

### `floodlight`: floodlight and searchlight

- **Covers:** high-output floodlights (LED, metal halide) for machines, cranes and light towers; searchlights for boats
  and helicopters (steerable); camera-linked work lights.
- **Parameters:** light output (2,000 to 100,000 lm); beam angle; pan and tilt drive (motors); housing.
- **Stretch and snap:** housing size follows the output; beam angle from optics.
- **Presets (6):** crane boom flood 10,000 lm, excavator work flood, light tower 4 × 1,000 W equivalent, boat
  searchlight, helicopter searchlight.
- **Options:** remote control; heater.
- **Interfaces:** `M-BOLT` bracket; `E-CONN`; motors.
- **Simulation:** as `lamp`; pan and tilt from its motors' commands only.
- **Look:** finned housing, wide lens, yoke bracket.
- **Use:** aimed by hand or remote.
- **Vehicles:** CR, EX, BT, HE (option), FT, BH, WL, DZ, AD, TH, W.
- **Phase:** 5 B.
