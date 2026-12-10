# Towing

Hitches, couplings and the connections between a towing vehicle and a trailer. A trailer is coupled only through a
placed hitch, and its lights, brakes and air reach it only through the placed connectors in `electrical.md`
(`E-TRL`) and the couplings below.

### `tow_hitch`: tow hitch

- **Covers:** 50 mm tow balls (ISO 1103) on fixed, detachable and swan-neck bars (ECE R55 class A, up to 3.5 t and
  150 kg nose load), receiver hitches (1.25, 2 and 2.5 in square receivers with ball mounts), drawbar eyes
  (40 mm per ISO 8755, 50 mm per ISO 1102; ECE R55 class D) and their jaw couplings (ECE R55 class C), pintle hooks.
- **Parameters:** type; rated towed mass (D-value per ECE R55); nose load; height; drop of the ball mount; mounting
  to the chassis.
- **Stretch and snap:** bar outline stretches to fit the chassis; the ball, receiver, eye and jaw sizes snap to their
  standards; the D-value follows the drawn section.
- **Presets (6):** pickup receiver hitch with 50 mm ball mount 3.5 t, detachable swan-neck bar, crane rear jaw
  coupling, pintle hook, SUV retractable bar.
- **Options:** sensor for trailer presence (`sensor_presence`); 13-pin socket bracket.
- **Interfaces:** offers the ball (or jaw, or pintle) to a `trailer_coupling` or drawbar eye; accepts `M-BOLT` to
  `chassis_rail` or `cross_member`; offers a bracket for the `E-TRL` socket.
- **Simulation:** a joint in the multibody solver (ball: three rotations; jaw: pitch and yaw); forces from the trailer
  into the frame; overload bends the bar; trailer sway from the coupled dynamics.
- **Look:** black bar, polished ball, safety-chain eyes.
- **Use:** coupled by the person.
- **Vehicles:** PU, SUV, CR.
- **Phase:** 5 A.

### `trailer_coupling`: trailer coupling and overrun device

- **Covers:** ball couplings (ISO 1103 mating) with overrun brake devices for braked trailers of category O2 (ECE R13,
  up to 3.5 t), unbraked couplings, stabiliser couplings (friction pads on the ball), drawbar eyes for jaw couplings.
- **Parameters:** rated mass; overrun device (damper, linkage, breakaway cable); handbrake lever; stabiliser.
- **Stretch and snap:** snaps to the rated-mass series.
- **Presets (5):** 3.5 t overrun coupling with handbrake, 750 kg unbraked coupling, 3 t stabiliser coupling, 40 mm
  drawbar eye.
- **Options:** coupling indicator; lock.
- **Interfaces:** accepts the tow ball; offers the overrun rod to the trailer's brake rods and cables (`linkage_rod`,
  `control_cable`) that work its `brake_drum`s; accepts `M-BOLT` to the drawbar.
- **Simulation:** the overrun damper compresses as the trailer pushes, pulling the brake rod (braking without any
  signal from the car: the real mechanism); reverse-release in the drums; the breakaway cable applies the brakes if the
  coupling parts.
- **Look:** coupling head with handle, bellows over the damper, handbrake lever.
- **Use:** dropped onto the ball, the breakaway cable clipped on.
- **Vehicles:** TL.
- **Phase:** 5 A.

### `pin_coupling`: pin and jaw coupling

- **Covers:** automatic jaw couplings for drawbar trailers (ECE R55 class C, 40 and 50 mm pins), agricultural pick-up
  hitches, clevis and pin hitches, pintle rings.
- **Parameters:** pin size; rating; automatic or manual.
- **Stretch and snap:** snaps to the pin series.
- **Presets (3):** 40 mm automatic jaw, 50 mm automatic jaw, clevis 30 mm.
- **Options:** remote indicator.
- **Interfaces:** accepts a drawbar eye; `M-BOLT`.
- **Simulation:** the pin joint; wear play.
- **Look:** jaw with handle and indicator.
- **Use:** reversed onto.
- **Vehicles:** CR (towing a dolly), W.
- **Phase:** 7 B.

### `fifth_wheel`: fifth wheel and king pin

- **Covers:** fifth wheel couplings (ISO 3842 heights, 2 in and 3.5 in king pins to ISO 337 and ISO 4086), king pins on
  semitrailers.
- **Parameters:** king pin size; rated D-value; height; slide.
- **Stretch and snap:** snaps to standards; plate outline fixed by the size.
- **Presets (3):** 2 in fifth wheel 150 mm height, 3.5 in heavy fifth wheel, 2 in king pin.
- **Options:** sliding base; lock sensor.
- **Interfaces:** the king pin locks in the jaw; `M-BOLT` to the frame; accepts the semitrailer's `E-TRL` and
  `F-AIR` lines through `air_coupling_trailer`.
- **Simulation:** a joint with pitch and yaw; grease plate friction; lock open drops the trailer.
- **Look:** greased plate with the jaw.
- **Use:** reversed under.
- **Vehicles:** W (semitrailers for the crane's ballast).
- **Phase:** 7 B.

### `jockey_leg`: jockey wheel and landing leg

- **Covers:** jockey wheels on caravans and plant trailers (clamped, 150 to 500 kg nose load), prop stands,
  semitrailer landing legs with two-speed gearboxes.
- **Parameters:** type; load; travel.
- **Stretch and snap:** travel stretches within the type.
- **Presets (3):** 48 mm jockey wheel, prop stand pair, landing leg pair.
- **Options:** none.
- **Interfaces:** clamp or `M-BOLT`.
- **Simulation:** supports the drawbar; wheel rolls with castor; sinks in soft ground.
- **Look:** wound handle, castor wheel.
- **Use:** wound down by the person.
- **Vehicles:** TL, W.
- **Phase:** 5 A.

### `air_coupling_trailer`: trailer air coupling

- **Covers:** palm couplings for supply (red) and control (yellow) lines (ISO 1728), always as a separate pair.
- **Parameters:** line (supply, control); type.
- **Stretch and snap:** snaps to ISO 1728.
- **Presets (2):** supply coupling, control coupling.
- **Options:** dummy couplings (stowage).
- **Interfaces:** `F-AIR` to the trailer's coiled lines; mates only red to red and yellow to yellow.
- **Simulation:** supply charges the trailer reservoir and releases its spring brakes; control carries the brake
  pressure; parting the supply applies the trailer's emergency brakes.
- **Look:** red and yellow palm couplings.
- **Use:** coupled by the person.
- **Vehicles:** CR (towing), W.
- **Phase:** 7 B.

### `recovery_point`: recovery point

- **Covers:** rated recovery points, tow eyes (screw-in, with the tow eye in the toolkit), front and rear tow hooks,
  shackle mounts.
- **Parameters:** rating; type.
- **Stretch and snap:** snaps to ratings.
- **Presets (4):** screw-in tow eye, rated recovery point 4.75 t, rear tow hook, shackle mount.
- **Options:** none.
- **Interfaces:** `M-BOLT` to the frame; offers `R-HOOK` and shackle eyes.
- **Simulation:** strength into the frame; a tow eye unrated for a snatch pull breaks off.
- **Look:** red powder-coated hooks.
- **Use:** towing and recovery.
- **Vehicles:** PU, SUV, SC, CR, EX.
- **Phase:** 5 A.
