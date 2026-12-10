# Safety equipment

Warning devices, fire protection and the safety gear that real machines carry. Each works only when placed, wired and
maintained.

### `extinguisher`: fire extinguisher and suppression

- **Covers:** portable extinguishers (EN 3: 1 to 12 kg powder, 2 to 5 kg CO₂, 6 to 9 L foam and water mist), fixed
  suppression systems for engine bays and generator enclosures (pre-engineered systems with a cylinder, nozzles and
  pipework, manual or automatic release), aircraft and boat engine bay systems.
- **Parameters:** agent; size; release (hand, `fire_detection` signal, pull handle with `control_cable`); nozzle layout
  (drawn).
- **Stretch and snap:** sizes snap to the EN 3 series; pipework is `tube` and stretches.
- **Presets (8):** 2 kg powder, 6 kg powder, 5 kg CO₂, 6 L foam, engine bay suppression system for the crane or
  excavator, generator enclosure CO₂ system for the 1 MW set.
- **Options:** pressure gauge; bracket with strap.
- **Interfaces:** `M-BOLT` bracket; `F-PORT` to pipework; `S-PIN` release and pressure switch.
- **Simulation:** discharge time and agent effect on the fire model (a powder extinguisher knocks down a fuel fire; CO₂
  displaces oxygen in a closed enclosure, dangerous to a person inside); pressure loss over time; empty after use.
- **Look:** red cylinder with our label, gauge, pin and seal.
- **Use:** pulled, aimed and squeezed by the person; serviced yearly.
- **Vehicles:** PU, SUV, CR, EX, HE, LA, BT, G250, G1M, TR, W.
- **Phase:** 5 A.

### `beacon_lightbar`: beacon and light bar

- **Covers:** amber and blue rotating and flashing beacons (ECE R65), light bars, work zone strobes, aviation
  anti-collision beacons and strobes, mast obstruction lights.
- **Parameters:** colour; pattern; mounting (bolt, magnetic, pole); size; voltage.
- **Stretch and snap:** bar length stretches freely in LED module steps; beacons snap to sizes.
- **Presets (6):** amber beacon on a pole (crane, excavator), 1.2 m light bar, aviation red beacon, white wingtip
  strobe, mast obstruction light.
- **Options:** synchronised patterns (on `D-CAN`).
- **Interfaces:** `E-CONN`; `M-BOLT`.
- **Simulation:** an emitter with its pattern (lights the world at night and reflects); draws current.
- **Look:** domes and lenses with real LED arrays.
- **Use:** switched on when working.
- **Vehicles:** PU (option), CR, EX, HE, LA, TR, FT, BH, WL, AD, TH, W.
- **Phase:** 5 A.

### `audible_warning`: horn and audible warning

- **Covers:** electric disc and trumpet horns (12/24 V, 105 to 118 dB), air horns (on air-braked vehicles), reversing
  alarms (broadband and tonal), buzzers and chimes, sirens, marine horns, stall and gear warnings in aircraft.
- **Parameters:** type; frequency; sound level; voltage or air supply.
- **Stretch and snap:** snaps to sizes.
- **Presets (8):** disc horn pair, air horn, broadband reversing alarm, buzzer, cab chime, stall warning horn,
  marine horn, travel alarm on the excavator.
- **Options:** none.
- **Interfaces:** `E-CONN`; `F-AIR` for air horns.
- **Simulation:** a sound source for the sound synthesis at its rated level and spectrum; current draw; corroded
  horns go quiet.
- **Look:** horn bodies and grilles.
- **Use:** sounded by its control.
- **Vehicles:** every powered vehicle, G250, G1M, BH, WL, DZ, AD, TH.
- **Phase:** 2 A.

### `fire_detection`: fire and gas detection

- **Covers:** linear heat detection cable, point heat and flame detectors, smoke detectors, gas detectors (via
  `sensor_gas`), fire panels (a `controller` with the detection program), manual call points.
- **Parameters:** type; threshold; zone.
- **Stretch and snap:** linear heat cable length free; points snap.
- **Presets (5):** linear heat cable for engine bays, flame detector, smoke detector, fire panel 4-zone, call point.
- **Options:** battery backup.
- **Interfaces:** `S-PIN` or `D-485`; `E-CONN` power.
- **Simulation:** detects from the fire model's heat, smoke and flame; false alarms from dust and exhaust if badly
  placed; releases suppression when programmed.
- **Look:** small heads and red cable runs.
- **Use:** tested.
- **Vehicles:** CR, EX, G250, G1M, TR, W.
- **Phase:** 5 B.

### `safety_equipment`: carried safety equipment

- **Covers:** warning triangles (ECE R27), first aid kits, high-visibility vests, life jackets and rings, flares,
  emergency locator transmitters (406 MHz, a `radio` variant), wheel chocks (with `ground_pad`), exclusion barriers,
  lock-out kits for electrical isolation.
- **Parameters:** type.
- **Stretch and snap:** none; real sizes.
- **Presets (10):** warning triangle, first aid kit, hi-vis vest, life jacket, life ring, flare pack, ELT, lock-out
  kit, barrier set.
- **Options:** none.
- **Interfaces:** carried in `interior_fitting` bins or brackets; ELT `E-CONN` and antenna.
- **Simulation:** items the person carries and uses: a triangle warns AI drivers, a lock-out padlock prevents a
  breaker from closing, a life jacket floats the person.
- **Look:** in the design language.
- **Use:** used by the person in jobs.
- **Vehicles:** every vehicle, W.
- **Phase:** 5 B.
