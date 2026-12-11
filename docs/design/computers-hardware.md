# Computers: the hardware model, buses, screens and scheduling

The hardware half of [`computers.md`](computers.md): a computer is a placed `controller` part
([`docs/catalogue/computers.md`](../catalogue/computers.md)) with a real power supply, real pins in the DC network, its
own clock and scan cycle, data buses as placed cables, and screens fed by a command list (plan §6.4, §14.1, §17.6a,
§23.1). Nothing reaches a program except through a wired terminal, a bus cable or a screen link: an unwired input
reads what an open pin reads, and an unwired output drives nothing.

**Sources:** IEC 61131-2:2017 (programmable controller equipment: digital and analogue I/O), IEC 61131-3:2013
(tasks and the scan cycle), ISO 16750-2:2023 and ISO 7637-2:2011 (vehicle supply conditions and transients), DIN
72552 (terminal designations), ISO 11898-1:2015 and -2:2016 (CAN), Davis, Burns, Bril & Lukkien (2007) (CAN frame
timing), SAE J1939-21 and ISO 11783 (heavy vehicle and implement networks), ISO 17987 (LIN), TIA-485-A and the
Modbus over Serial Line specification V1.02, IEEE 802.3bw (100BASE-T1), Middlebrook & Ćuk (1976) and Vorpérian (1990)
(averaged PWM switch models), IEC 60381-1 (4-20 mA), IEC 60751 and IEC 60584 (RTDs and thermocouples).

---

## 1. The controller part

### 1.1 Performance classes

The catalogue snaps performance to a few classes so budgets stay comparable. A preset picks one; the clock is the
budget's unit ([`computers-vm.md` §4](computers-vm.md#4-the-budget-cycles)).

| Class | Typical presets | Clock (cycles/s) | Tick rates (default) | Heap cap | Retained | Boot time | Draw: run / sleep |
| --- | --- | --- | --- | --- | --- | --- | --- |
| **S** | 12-pin general controller, body controller, I/O expansion | 1 M | 10-100 Hz (50) | 64 KiB | 1 KiB | 20 ms | 0.5 W / 0.2 mA |
| **M** | engine, gearbox, brake, battery management, DIN-rail logic controller | 4 M | 10-500 Hz (100) | 256 KiB | 8 KiB | 100 ms | 2 W / 1 mA |
| **L** | genset controller with screen, crane load moment, excavator main | 16 M | 10-1,000 Hz (100) | 1 MiB | 32 KiB | 500 ms | 6 W / 3 mA |
| **XL** | autopilot, implement terminal (ISOBUS) | 64 M | 10-1,000 Hz (200) | 4 MiB | 128 KiB | 2 s | 15 W / 5 mA |

A cycle costs about 1.5 ns of the host's time on the M4 (an estimate for Luau's interpreter, measured in C0), so a
class M computer running flat out costs ~6 ms of one core per second; typical programs use a few per cent of their
class ([master §7](computers.md#7-monster-scenes-and-budgets)).

### 1.2 Hardware channels and pin mapping

A part has a fixed set of **hardware channels**, set by its connector series and preset, as a real control unit's
pin-out is. The program declares the signals it needs and the kind of channel each requires; the builder maps each
signal to a free channel of that kind (automatically in the default layer, editable in the engineering layer), and
the wiring joins channels to sensors and loads. A program that needs more channels of a kind than the part has does
not fit that part, and the builder says so.

| Channel kind | In the DC network (`kn-net-dc`) | In the program's `hw` image | Parameters (datasheet fields) |
| --- | --- | --- | --- |
| `digital` input | Input resistance to the computer's earth, a pull-up or pull-down to its reference, clamp diodes | Boolean | Thresholds and hysteresis: CMOS-style (30 % / 70 % of the reference), switch-to-earth with wetting current (1-10 mA, which keeps real contacts clean), or IEC 61131-2 Type 1, 2 or 3 for 24 V; input filter time |
| `analogue` input | Input resistance (100 kΩ-1 MΩ) to earth, optional pull-up for resistive senders | Volts, quantised | Range (0-5 V ratiometric, 0-10 V, ±10 V), converter bits (10-16), filter time constant, noise (LSB rms) |
| `current` input | Burden resistor (250 Ω, or 100 Ω) | Amperes, quantised | 4-20 mA per IEC 60381-1; open-loop below 3.6 mA is visible to the program |
| `thermocouple` input | Differential input with cold-junction sensing | Volts and the junction temperature | Type K per IEC 60584 in the conditioned channel |
| `frequency`, `counter`, `period` input | As `digital`, plus the edge side channel (§3.3) | Hz, counts or seconds | Timer resolution (1 µs default), edge, minimum frequency |
| `low_side`, `high_side` output | A switch to earth or from the output supply pin, with on-resistance, current limit and thermal shutdown (§3.2) | Boolean, or duty 0-1 when PWM | Current limit (0.5-15 A), on-resistance, PWM frequency, diagnostics |
| `half_bridge`, `h_bridge` output | Two or four such switches | Signed duty -1-1 | As above, with dead time and braking modes |
| `analogue_out` | Voltage source with output resistance and current limit, or current source with compliance voltage | Volts or amperes | 0-10 V into ≥ 1 kΩ, or 4-20 mA up to 500 Ω burden; DAC bits |
| `relay_out` (DIN-rail modules) | `kn-net-dc`'s `relay` element, its coil driven inside the module | Boolean | Contact rating, operate and release times, contact bounce |
| `sensor_supply` | Regulated 5 V source with a current limit (50-100 mA) | Status only (`hw.diag`) | Ratiometric sensors are read against it, so a shorted sensor supply makes every sensor on it read wrong, as on a real controller |
| `can`, `lin`, `rs485`, `eth` | Transceiver load on the bus pair; a node in `kn-bus` (§7) | Bus port object | Bit rate, filters, queue depths |
| `screen` | A local display link (or `eth` for remote screens) | Canvas (§8) | — |

Every computer also has `supply` (permanent battery, terminal 30 of DIN 72552), `earth` (terminal 31), an optional
`ignition` wake input (terminal 15) and one or more `output_supply` pins that feed its high-side drivers, so output
current flows through those pins and their fuses rather than through the logic supply, as on real control units.

## 2. Power, reset and boot

The computer is a load in the DC network like any other part (`kn-net-dc`, a `computer_supply` element):

- **Draw.** A switch-mode regulator: constant power (the class's run draw plus its drivers' and sensor supply's
  losses) above its minimum operating voltage; constant standby current while sleeping. A program that never lets
  its computer sleep drains a parked vehicle's battery overnight, as a real faulty module does.
- **Hold-up.** An internal capacitor behind a reverse-polarity diode carries the logic through short dips. With
  `C = 470 µF`, a 12 V supply and a 2 W draw, the logic rides through `C (V² − V_min²) / 2P ≈ 13 ms` before reaching
  6 V: three network steps. The energy is integrated exactly each step in `kn-computer-hw`.
- **Brown-out.** Below the brown-out voltage (default 5.5 V on 12 V systems, 11 V on 24 V systems, a datasheet
  field) after the hold-up is spent, the processor is held in reset: outputs de-energise and the VM is discarded.
  When the supply has stayed above the threshold plus 0.5 V hysteresis for the power-on delay (10 ms), it boots. So a
  weak battery during cranking resets a controller that is not rated for the ISO 16750-2 starting profile, and does
  not reset one that is: a real and diagnosable behaviour.
- **Boot.** Outputs off and buses silent for the class's boot time; `setup` runs within the boot budget; then the
  first tick at the computer's own clock phase (§5).
- **Wake and sleep.** A program may sleep (`sys.sleep`, [`computers-programming.md` §1.4](computers-programming.md#14-sleep-and-wake))
  with wake sources: a digital pin change, an analogue window comparator, bus activity (wake-capable transceivers per
  ISO 11898-2), the `ignition` input, or a real-time-clock alarm. Holding the computer powered after the key is off
  (a radiator fan's after-run) is done as real engine controllers do: the program drives the main relay that feeds
  its own supply. No special interface exists for it.
- **Overvoltage and reverse polarity.** Rated limits per ISO 16750-2 (and the ISO 7637-2 pulses the part survives);
  beyond the absolute maximum, or reversed on a part without protection, the part is damaged and stays dead until
  replaced ([`damage-wear.md`](damage-wear.md) seam).
- **Heat and water.** Board temperature is a node in `kn-net-heat`, fed by the logic and driver losses and the
  mounting's ambient. Above the shutdown temperature (125 °C board, a datasheet field) it resets; above the absolute
  maximum it is damaged; water past the housing's IP rating kills it (catalogue).
- **Earth reference.** Every input is measured against the computer's own `earth` pin. A long or corroded earth
  path shifts every reading while a starter motor draws current (plan §17.6a: ground loops and bad earths).

**Reset reasons** visible to the program and the diagnostics: `power_on`, `brown_out`, `watchdog`, `fault`, `boot`,
`software`, `reflash`, `overheat`.

## 3. Inputs and outputs

### 3.1 Sampling an input

At each latch (§6), for each input channel, `kn-computer-hw` takes the solved network potential of the pin relative
to the computer's earth, applies the channel's analogue filter as the exact discretisation of a first-order low-pass
(`y += (1 − e^{−Δt/τ}) (x − y)`, coefficient computed once with `libm`), adds converter noise from the computer's
seeded stream, clamps to the range, and quantises (`code = ⌊V / V_ref · (2^N − 1) + ½⌋` for a ratiometric channel).
Digital channels apply the thresholds with hysteresis to the filtered voltage. All of it is integer-exact or `libm`.

### 3.2 Driving an output

Outputs are network elements whose parameters the latched output image sets in Phase 2:

- **Smart switches.** On-resistance when on; above the current limit the switch becomes a current source at the
  limit, smoothed for Newton's method; the power it then dissipates heats its junction (a lumped thermal node), and
  thermal shutdown opens it with auto-restart hysteresis. The program reads `open_load`, `short_to_earth`,
  `short_to_supply` and `overtemperature` per output, the diagnostics automotive smart switches report.
- **PWM.** A 240 Hz network cannot carry a 200 Hz to 20 kHz waveform. Above 30 Hz (8 network steps a period) an
  output is modelled as an averaged switch (Middlebrook & Ćuk 1976; Vorpérian's PWM switch, 1990): the load sees the
  duty-weighted average voltage and the network carries average currents, so batteries, fuses and cables carry the
  right charge. Loads whose behaviour depends on more than the average read the duty and frequency from the
  driver: a lamp heats with `D V² / R`, not `(D V)² / R`; a cable heats with the RMS current; a solenoid valve's
  force follows its inductively smoothed average current. At 30 Hz and below the output really switches at step
  resolution, so a slow-pulsed lamp visibly flashes.
- **Analogue outputs** are sources with real output resistance, current limit or compliance voltage.
- **Two drivers fighting** (two outputs wired together, one high and one low) is solved as what it is: both run into
  their current limits and heat up.
- **NaN or out-of-range commands** are rejected at the boundary: the output keeps its last value and a counter shows
  the rejected writes in the debugger.

### 3.3 Signals faster than the network

Tone-ring speed sensors (kHz), quadrature encoders on knobs, and frequency outputs of sensors carry information a
240 Hz network cannot resolve. They travel as an **edge side channel** on the `S-PIN` conductor beside its voltage:
the sensor part counts its own teeth or steps (catalogue: by its tone ring, not the true speed) and publishes edge
counts and the time of the last edge each step; the input channel captures them with its timer resolution. A cut,
shorted or unpowered wire stops the side channel exactly as it stops the voltage, so nothing is implied (plan §14.1).

## 4. Sensors and controls are parts

Every sensor and control is a placed part with real contacts or a real electrical output (catalogue
`computers.md`, `controls.md`): a push button's contacts bounce (so programs debounce), a pedal sensor has two
tracks (so programs cross-check them), a pressure sender is ratiometric to the sensor supply, a level sender's
resistance follows the sloshing surface. Smart sensors that speak SENT (SAE J2716) or CAN carry their own firmware
as Rust part models, not Luau. The person works controls with their hands ([`person.md`](person.md)); the agent
player does the same through the same input path. A screen's touches and its bezel buttons arrive as inputs (§8.4).

### 4.1 Machine-guidance parts

Real sites are worked to a design: survey pegs, design levels, grade-following and automatic blade control. In Kinetic
the guidance is **player-built** from the parts below, a controller and the machine's own hydraulics; the terrain
design fixes only the data they read (`terrain.md` §4.4). Every part is real hardware, wired and powered like the
rest (§2, §3): a cut supply or harness stops it, nothing is implied, and no part reads the ground or the game's state
directly. Each measures from its own pose on the body it is bolted to, so a bent mast or a loose bracket gives a real
error.

| Part | Catalogue family | What it measures, and how | Wiring and power | Errors and failures (17.6a) |
| --- | --- | --- | --- | --- |
| **GNSS receiver** with its antenna (autonomous or RTK) | `gnss_receiver`, machine-guidance preset; dual antenna for heading | The antenna's phase centre in the world's map grid, from the body's true pose plus a seeded error model: about 1–3 m autonomous, 0.5–1 m with satellite augmentation, **about 10–20 mm horizontal and 20–30 mm vertical with an RTK fix** (plus about 1 ppm of the baseline), at 1–20 Hz. Float before fix; a fix takes tens of seconds after a loss (figures from Misra & Enge; verify) | Supply 9–32 V; coaxial antenna lead; output NMEA 0183 or CAN | Sky view from the world's geometry: lost under cover, in tunnels and deep trenches; multipath beside buildings and walls; no RTK without corrections |
| **RTK base station** | `gnss_receiver` (base preset) with a `radio` | Sits on a tripod over a known survey point and broadcasts corrections (RTCM 10403, version 3 messages) by its UHF radio; the machine's receiver needs that radio link to hold a fix | Its own battery or a supply; antenna and radio leads | Knocked off its point: every machine using it is wrong by the same offset, as on a real site; radio range shadowed by terrain |
| **Rotating laser transmitter** | `laser_transmitter` (catalogue `computers.md`, added 2026-12-12) | A self-levelling head on a tripod sweeps a reference plane, level or at a set grade on one or two axes; the plane comes from its own true pose. Self-levelling range about ±5°; accuracy about ±10 arc-seconds (about 1.5 mm at 30 m); working radius a few hundred metres (manufacturer-class figures; verify) | Its own rechargeable battery (charged on a placed charger) | A height alert stops the beam when the tripod is knocked; dust, rain and fog shorten the range; blocked by anything solid between it and a receiver |
| **Laser receiver** (machine-mounted; a staff preset for surveying) | `laser_receiver` | A photodiode array (a window of about 100–300 mm) reports where the swept plane crosses it, as on-grade, high and low channels or a deviation in mm, when it has a line of sight to the transmitter | Supply 9–32 V; discrete outputs or CAN | Reads nothing outside its window or without a line of sight; a strobe or a reflection gives a false hit, filtered as real receivers do |
| **Guidance mast** | `guidance_mast` | A structural mast (fixed, telescopic or electric) carrying a GNSS antenna or a laser receiver at a known offset from the blade's cutting edge or the bucket's linkage | An electric mast takes a supply and a motor driver output | A bent or wrongly set mast moves the antenna, so the computed edge is wrong by that offset; struck by branches and doorways |
| **Tilt and angle sensors** | `sensor_inertial` (dual-axis inclinometer, 6-axis IMU) and `sensor_position` (rotary angle sensor, slewing encoder, cylinder stroke sensor) | Body pitch and roll; boom, stick and bucket (or dog-bone) angles; blade slope and rotation; slew angle. An IMU-based angle sensor fuses its gyroscope and accelerometer in its own firmware (Rust part model, §4), so it stays right while the machine moves; a plain inclinometer reads gravity plus acceleration | Supply 9–32 V (or the sensor supply); analogue, SENT or CAN | Noise, bias and lag at its mounting point; a soft mount's vibration corrupts it; calibration lost when it is re-bolted |

**The design surface, as computers and screens read it.** The terrain's `DesignSurface` is player data saved with the
region: a triangulated surface (or a grid) in the world's map grid, in millimetres, with optional alignments and
named survey points. It reaches a machine as a **file loaded into the guidance controller's design storage** (a
read-only store beside its program, filled over the diagnostic connector or a bus in the world, as reflashing is
(§7.4), and instantly in the builder), never as a live link to the world. Imports from LandXML 1.2 surfaces and
alignments are the interchange format (the open schema real survey software exports). A program reads it through the
controller's hardware interface: the design level at a point, the nearest alignment station and offset, each query
charged in cycles (set in C0). The program computes cut and fill itself, from **its own sensed tool position**
against the design level; it never calls the terrain's `cut_fill`, which reads the true surface (fidelity: no program
reads the game's state directly), and which serves only the engineering view: production tracking and the career's
measures (`terrain.md` §4.4). A surveyor measures with a placed instrument (a `laser_receiver` on a staff, a GNSS
rover), never with `cut_fill`. A screen draws the design
and the cut/fill the program sends it (§8). A 100 × 100 m site at 0.5 m spacing is about 40,000 vertices and
80,000 triangles, about 1.4 MB of design storage, which the controller's class must hold.

**A laser system needs a benchmark.** The swept plane has no absolute height: the operator sets it from a survey peg
of known level (a placed part, with its level written on it), as on a real site, while GNSS gives heights in the
map grid directly.

## 5. The clock and the scan cycle

- **Time base.** All computer time is an integer count of units of `1 / (240 × 10⁶) s` (about 4.17 ns): a network
  step is exactly 10⁶ units, a second 2.4 × 10⁸, and every tick rate that divides 2.4 × 10⁸ (10, 12, 15, 16, 20, 24, 25, 30 … 1,000 Hz, but not
  11, 13 or 14 Hz) is a whole number of units; any other rate rounds to the nearest unit. No floating-point time accumulates.
- **Own clock.** Each computer's period is `round(2.4 × 10⁸ / rate × (1 + ε))`, with `ε` its oscillator's error drawn
  once from the part's seed within its tolerance (±50 ppm for a crystal; ±0.5 % for the cheap resonator of a small
  module). Two controllers at "100 Hz" therefore beat against each other slowly, as real ones do, and a cheap module's
  software timer drifts 18 s an hour. A real-time-clock option keeps the game's calendar with a 32.768 kHz crystal
  (±20 ppm) and needs its backup cell, or it resets with the supply.
- **Phase.** The first tick after boot falls at a seeded offset within one period, so a thousand computers spread
  their load over the steps.
- **The scan.** Each tick is the classic programmable-controller cycle (IEC 61131-3 cyclic tasks; the process-image
  practice of PLCs): the input image latched at the most recent latch is read, the program runs, the outputs are
  staged. A tick's `sys.dt` is its exact period.
- **Execution time.** The staged outputs are released at `t_tick + cycles_used / clock`: a heavier scan responds
  later, as on real hardware. Release takes effect at the first network step boundary at or after that instant.
- **Rates above 240 Hz.** Several ticks fall between two latches; they see the same held input image with their own
  times. This is stated in the fidelity table ([`computers-programming.md` §9.4](computers-programming.md#94-what-matches-real-controllers-and-what-does-not)).

## 6. Scheduling thousands of computers

### 6.1 Place in the 240 Hz step

The machines core's five phases ([`machines.md` §2.2](machines.md#22-coupling-to-the-networks-kn-net--and-240-hz-step-schedule))
gain a latch and a computer phase. Computers run beside the physics on the same worker pool, not before it:

```text
Step n:
 Phase 2   apply computer outputs released by t_n (driver states, duty, DAC values); kn-bus advances the window
           [t_n, t_n+1) for every bus segment (arbitration, errors, completions)
 Phase 3   network solve (sensor outputs here reflect the physics at the end of step n−1)
 Phase 3L  LATCH (serial, cheap): every live computer's input image from the solved potentials, edge side
           channels, supply voltage (brown-out logic), frames completed in [t_n, t_n+1); wake checks for sleepers
 Phase 4 ║ Phase C   physics step ║ ticks due in (t_n, t_n+1] run in parallel over computers: outputs staged
 Phase 5 ║           commit        ║ with release times, frames queued with eligible times
 join before Phase 2 of step n+1
```

### 6.2 Why the result never depends on the thread count

1. A tick reads only its own VM and its own latched image, and writes only its own staged outputs, queued frames and
   log. Computers share nothing during Phase C, so any assignment to workers, including work stealing, gives the same
   result.
2. Everything that crosses computers is merged after the join in a fixed order: frames by `(eligible time, computer
   id, sequence)`, logs by computer id.
3. Time is integer (§5); maths is deterministic ([`computers-vm.md` §8](computers-vm.md#8-deterministic-numbers-and-order)).
4. Sleepers are checked in Rust at the latch against their wake conditions; a sleeper costs ~25-30 ns a step.

### 6.3 Latency compared with real hardware

| Path | Kinetic | Typical real system |
| --- | --- | --- |
| A sensor's physical change → the computer sees it | 1 step + up to 1 tick period + the input filter | Converter sampling period + filter |
| A tick → its output acts | Execution time, rounded up to the next step boundary (≥ 1 step) | Execution time + microseconds of driver switching |
| Button → lamp through a 100 Hz controller | 8-18 ms | 10-20 ms |
| Computer → computer over CAN | ≥ 2 steps (8.3 ms) + frame time + queueing | 0.3-2 ms + the receiver's task period |

Sub-step timing (interrupt latency, microsecond edges) is not modelled; motor drives' inner current loops at
kilohertz run inside their machine models ([`machines-electric.md`](machines-electric.md)), not in Luau.

### 6.4 Level of detail

A live computer's pins are network ports and are never eliminated by network reduction ([`lod-networks.md`](lod-networks.md)).
Computers keep their own tick rate at every tier where their plant is simulated: changing a controller's rate
changes its control dynamics (a governor tuned at 100 Hz can oscillate at 10 Hz), which would make a far machine
behave differently from a near one. Cost is saved instead by sleep, which well-written programs use, and by
dormancy at the statistical tier ([`computers-vm.md` §9](computers-vm.md#9-saving-a-vm-exactly)). Attaching the
debugger, logic analyser or oscilloscope pins the vehicle to full detail (`lod.md` §3.1). This replaces the coalesced
ticks in `lod-systems.md` §1's computer row ([master §11](computers.md#11-open-questions)). Each computer reports its
static cost estimate (class × rate) to the work-unit budget.

## 7. Data buses

`kn-bus` simulates frame timing per bus segment; the DC network supplies each segment's physical health. A segment
is the set of transceivers joined by placed bus cable; a cut cable makes two segments.

### 7.1 CAN (ISO 11898-1 and -2)

- **Physical health** from the DC network, recomputed only when the topology or a fault changes: the differential
  resistance seen by the drivers (two 120 Ω terminators in parallel with every transceiver's input resistance), shorts
  of either line to earth or supply, open lines, cable length and node count. A differential load below about 45 Ω
  (too many nodes, or extra terminators) leaves the drivers unable to reach the dominant level;
  a missing terminator makes reflections whose bit-error probability rises with length times bit rate; a length past
  the bit rate's limit (propagation there and back must fit before the sample point: about 40 m at 1 Mbit/s) makes
  arbitration and bit errors. Errors are drawn from the segment's seeded stream.
- **Frames.** 11-bit or 29-bit identifiers, 0-8 data bytes (CAN FD: up to 64, with a faster data phase). Length is
  computed exactly from the frame's bits with stuffing and CRC-15; the worst case for an 8-byte standard frame is
  `8n + 47 + ⌊(34 + 8n − 1)/4⌋ = 135` bits (Davis et al. 2007), 270 µs at 500 kbit/s.
- **Arbitration.** When the bus goes idle, the eligible frame with the lowest identifier wins, as CAN's bitwise
  arbitration does (a standard identifier beats an extended one with the same first 11 bits). A frame on the wire
  completes before any later arbitration.
- **Controller model.** Three transmit mailboxes fed from a software queue (depth 32; lowest-identifier-first or
  first-in-first-out, a part setting, so priority inversion is reproducible), acceptance filters (16 identifier/mask
  pairs), a receive FIFO of 64 frames that drops the newest on overflow and counts it.
- **Errors and confinement** per ISO 11898-1: an error frame and automatic retransmission; transmit and receive
  error counters (+8 on a transmit error, −1 after a successful one; +1 on a receive error); error passive above 127;
  bus-off above 255; recovery after 128 occurrences of 11 recessive bits, automatic or on the program's request. A
  lone node gets acknowledgement errors and becomes error passive but, by the standard's exception, not bus-off.
- **Delivery.** Frames completed in a window are delivered at the next latch with their exact completion time
  (`frame.time`), so a program can measure true latency even though delivery is quantised to the step.

### 7.2 Protocols on top

J1939 (29-bit identifiers with priority, parameter group number and source address; transport protocol for up to
1,785 bytes), ISOBUS (ISO 11783) and the diagnostic message sets are Luau libraries in `@std`, not hardware: a
program can break them, as real software can.

### 7.3 LIN, RS-485 and Ethernet

- **LIN** (ISO 17987): one wire with a commander pull-up, up to 20 kbit/s, a commander's schedule table, frame header
  (break, sync, protected identifier) and a 1-8 byte response with its checksum. Body switch packs and mirror motors
  are responder parts.
- **RS-485** (TIA-485-A): half-duplex pair with termination and fail-safe bias resistors, up to 32 unit loads, to
  1,200 m below 100 kbit/s. Programs see a UART with byte timing; Modbus RTU (silent interval 3.5 characters, fixed at
  1.75 ms above 19,200 baud; CRC-16) is in `@std/modbus`. Generator sets and switchgear presets speak it.
- **Ethernet** (100BASE-T1): full-duplex links through `bus_device` switches with store-and-forward latency, for
  camera feeds and bulk data between computers (datagrams up to 1,500 bytes). Phase C3b.

### 7.4 Gateways, diagnostics and flashing

A gateway (`bus_device`) is fixed-function: a routing table from one bus to another, with its store-and-forward
latency and its own frame rate limit. The diagnostic connector (SAE J1962, SAE J1939-13) is a harness part; the
diagnostic tool reads a computer's codes and live values over the bus and **reflashes** it: in the world, a new
program travels at the bus's speed (a 64 KiB program over 500 kbit/s CAN takes about 2 s), then the computer reboots
with reset reason `reflash`. In the builder, assigning a program is instant.

## 8. Screens

### 8.1 The command list

A `screen` part shows only what its computer draws (catalogue `controls.md`). A program's `draw` callback runs at the
screen's refresh rate (at most the tick rate) and calls canvas methods; each call appends a command to the screen's
list in `kn-screen-cmd`, charged to the budget. The list is plain data:

| Group | Commands |
| --- | --- |
| State | `clip`, `transform` (translate, rotate, scale), `color` (RGBA8 or a palette token from the shared design language), `line_width`, `font` (size and weight of the shared typeface) |
| Shapes | `clear`, `fill_rect`, `stroke_rect`, `round_rect`, `line`, `polyline`, `polygon`, `circle`, `ellipse`, `arc`, `pie` |
| Text | `text` (UTF-8, alignment), `number` (formatted deterministically with given decimals and unit) |
| Pictures | `icon` (shared icon set), `image` (an asset the program's package ships, size-capped) |
| Widgets | `dial`, `bar`, `trend` (from a ring buffer), `alarm_list`: drawn in the shared design language so a quickly made screen still looks premium (plan §22.2) |
| Live views | `camera` (a wired camera part's feed into a rectangle), `map` (a view of the map at a position and scale) |

Limits per screen per frame: 8,192 commands, 64 KiB of text, 16 images. Exceeding a limit drops the rest of the
frame and flags it in the debugger.

### 8.2 Change detection and drawing

After `draw`, the list is hashed; if it equals the last list presented, nothing is sent. Otherwise it is
double-buffered to the render world. `draw` always runs when due, visible or not, because whether a screen is on
camera must never change the simulation; only rasterising is culled to visible screens and sized by the screen's
size on the display. Rasterising is done by `kn-screen-raster` (no Bevy, so the forge and the screens lab preview
screens headless, plan §6.4), a vector canvas ported from the first game's own screen canvas, uploading a texture
only when the list changed. The renderer ([`rendering.md`](rendering.md)) owns the screen in the world: backlight
luminance from the part's spec, glass reflections, and washout in direct sun (contrast falls as the reflected
ambient approaches the screen's luminance).

### 8.3 Budgets

| Cost | Budget |
| --- | --- |
| Encoding commands (in the computer's tick, charged as cycles) | ~30 ns a command on the host |
| Rasterising changed, visible screens (render world, on workers) | ≤ 1.0 ms core-time a frame in normal play |
| Texture upload | ≤ 1 MB a frame normally (screens' share of the `8 MB` ring, [`consistency.md`](consistency.md) §3.4); ≤ 4 MB in scene CS5 alone |

### 8.4 Touch, buttons and cameras

A touch screen reports up to two touch points (position and pressure) at each latch through its link; bezel keys
are push buttons wired as inputs or reported over the same link. Camera feeds are rendered by the renderer from the
camera part's mounting (catalogue `camera`); a program only places the feed, so it costs the GPU, not the budget.
Screens are slow to warm in deep cold and draw their rated power.

## 9. Edge cases

| Case | Behaviour |
| --- | --- |
| `earth` pin unwired | Inputs float with the computer's reference: readings wander and digital inputs chatter, as on a real board |
| Supply reversed | Protected parts draw nothing; unprotected parts are damaged |
| Key off with a program that never sleeps | Standby never reached; the battery drains at the run draw |
| Output wired to another output | Both current-limit and heat; diagnostics show a short |
| PWM at 25 Hz into a lamp | Really switched at step resolution: visible flicker |
| One node alone on a CAN bus | Acknowledgement errors; error passive, not bus-off |
| 120 nodes on one CAN segment | Differential load too low: bus errors |
| Bus cable cut mid-run | Two segments; frames to the far side stop; receivers time out (the program's job to notice) |
| Tick rate 1,000 Hz | About four ticks a step on a held input image |
| Computer heats past shutdown in a hot engine bay | Resets, reboots when cooled |
| Reflash during operation | Outputs off for the transfer and boot: the machine stops, as a real reflash would require |
| Brown-out during a save | The save holds whatever state the computer had at that step (reset or running); restore is exact either way |

## 10. Validation cases

| ID | Case | Hand value | Pass |
| --- | --- | --- | --- |
| `CMP-01` | A 100 Hz program toggles an output every tick for 10 s | 50 Hz square wave; 1,000 edges; mean period 20 ms | Edge count exact; every edge on the step grid; period error ≤ the crystal's `ε` |
| `CMP-02` | 12-bit 0-5 V ratiometric input at 2.500 V | Code 2048 (step 1.221 mV) | Mean code ±0.5 LSB; noise rms as specified |
| `CMP-03` | IEC 61131-2 Type 3 input ramped 0 → 30 → 0 V | ON at ≥ 11 V, OFF at ≤ 5 V | Switches inside the bands with the set hysteresis |
| `CMP-04` | 2 A low-side driver into a bolted short from 13.8 V | Current held at 2 A; junction heats to shutdown | 2 A ± 5 %; shutdown time from the lumped thermal model ± 1 step |
| `CMP-05` | ISO 16750-2 starting profile on a controller with 470 µF hold-up and a 6 V reset rating | Rides through dips < 13 ms; resets on the long dip; boots 10 ms + boot time after recovery | Reset and boot instants ± 1 step; retained memory intact |
| `CMP-06` | CAN at 500 kbit/s: 8-byte standard frames, saturated by three nodes | 270 µs per worst-case frame, ≤ 3,704 frames/s, lowest identifier first | Exact frame bit counts; arbitration order; throughput within the stuffing actually present |
| `CMP-07` | CAN error confinement: transmitter with a faulty line | Bus-off after 32 failed transmissions (8 × 32 = 256 > 255) | Error passive and bus-off at the exact counts; recovery after 128 × 11 recessive bits |
| `CMP-08` | Modbus RTU at 19,200 baud, 8E1: read 10 holding registers | Request 8 bytes, response 25 bytes, 11 bits a character; silent interval 2.005 ms; CRC per the specification's test vector | Frame timing and CRC exact |
| `CMP-09` | Guidance chain end to end: a blade under a program's automatic control, a laser receiver on a mast at 2.000 m above the cutting edge, a transmitter sweeping a 1.00 % plane; then the same with an RTK GNSS antenna | The cutting edge follows the plane within the receiver's resolution plus the hydraulics' deadband; with GNSS, within the receiver's stated vertical error | Finished grade against the design: laser within ±15 mm, RTK within ±30 mm (manufacturer-class figures; verify); with the mast bent 2° the error equals its geometric offset; with the supply cut the blade stops following |

## 11. References

- IEC 61131-2:2017. *Industrial-process measurement and control — Programmable controllers — Part 2: Equipment
  requirements and tests*.
- IEC 61131-3:2013. *Programmable controllers — Part 3: Programming languages*.
- ISO 16750-2:2023. *Road vehicles — Environmental conditions and testing for electrical and electronic equipment —
  Part 2: Electrical loads*. ISO 7637-2:2011. *Electrical disturbances from conduction and coupling*.
- DIN 72552. *Terminal markings for motor vehicles*.
- ISO 11898-1:2015 (*CAN data link layer and physical signalling*) and ISO 11898-2:2016 (*high-speed medium access
  unit*).
- Davis, R. I., Burns, A., Bril, R. J., & Lukkien, J. J. (2007). Controller Area Network (CAN) schedulability
  analysis: refuted, revisited and revised. *Real-Time Systems* 35(3), 239–272.
- SAE J1939-21 (data link layer) and SAE J1939-13 (off-board diagnostic connector); ISO 11783 (ISOBUS); SAE J1962;
  SAE J2716 (SENT).
- ISO 17987 (LIN). TIA-485-A. Modbus Organization, *Modbus over Serial Line Specification and Implementation Guide*
  V1.02 (2006) and *Modbus Application Protocol Specification* V1.1b3 (2012).
- IEEE 802.3bw-2015 (100BASE-T1).
- Middlebrook, R. D., & Ćuk, S. (1976). A general unified approach to modelling switching-converter power stages.
  *IEEE PESC*, 18–34.
- Vorpérian, V. (1990). Simplified analysis of PWM converters using model of PWM switch. *IEEE Trans. Aerospace and
  Electronic Systems* 26(3), 490–505.
- IEC 60381-1 (analogue current signals), IEC 60751 (platinum RTDs), IEC 60584-1 (thermocouples).
- Misra, P., & Enge, P. (2006). *Global Positioning System: Signals, Measurements, and Performance*, 2nd ed.
  Ganga-Jamuna Press (GNSS error budgets, RTK).
- RTCM 10403 (RTCM Standard for Differential GNSS Services, version 3); NMEA 0183.
- LandXML 1.2 schema (landxml.org), surfaces and alignments.

## Pre-validation follow-up (2026-12-12)

The machine-guidance parts that `terrain.md` §4.4 and `docs/research/digging-bar-2026-12.md` asked this design to
list (§4.1): GNSS receivers with RTK and a base station, the rotating laser transmitter and its receiver, the guidance
mast, tilt and angle sensors, and the design surface as computers and screens read it (a loaded file in design
storage, LandXML 1.2 imports, cut and fill computed from the program's own sensed tool position). Case `CMP-09`
added. Three families are not in `docs/catalogue/computers.md` yet (laser transmitter, laser receiver, guidance mast)
and are marked "to add" for the catalogue's owner.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` C8, N5, the check's §5 item 15): the three
guidance families are now in the catalogue (`laser_transmitter`, `laser_receiver`, `guidance_mast`, in
`docs/catalogue/computers.md`); `cut_fill` serves only the engineering view, and a surveyor measures with a placed
instrument, never the true surface.
