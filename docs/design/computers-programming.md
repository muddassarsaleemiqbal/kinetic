# Computers: programming, tools and makers

The player's half of [`computers.md`](computers.md): what a program looks like, the in-game editor, debugger, logic
analyser and oscilloscope, the node editor that writes Luau, the machine library, lessons, and the makers' tools:
headless test benches, exports, and an honest statement of fidelity (plan §6.4, §22.2, §22.5, §23, §24).

**Sources:** the Luau documentation (syntax, type checking, `require` by string, the `--!strict` and `--!optimize`
directives), IEC 61131-3:2013 (standard functions and function blocks, task semantics), IEC 61131-10:2019 (PLCopen
XML exchange), IEEE 1364-2005 §18 (value change dump files), Åström & Hägglund (2006) (PID), Ganssle (2008)
(debouncing), Bristow-Johnson's *Audio EQ Cookbook* (biquads), ANSI/ISA-18.2-2016 (alarm management), the
functional-safety standards named in §9.5. Every name in the program interface is our own.

---

## 1. The program model

### 1.1 One file, one program

A program is one `.luau` file in the player's program library (plan §6.4: never pasted into a vehicle). It may
`require` the shipped library (`@std/...`), other files in the player's library (`@lib/...`) and mod libraries
(`@mod/<id>/...`); the loader resolves that set, the program's **package**, before compiling. Program state is
ordinary Luau (module locals, tables, closures, coroutines), and all of it is saved exactly
([`computers-vm.md` §9](computers-vm.md#9-saving-a-vm-exactly)).

### 1.2 A program

```lua
--!strict
-- Hydraulic pump governor: holds engine speed with a PWM unloader valve, shows it on a small screen.
local pid = require("@std/pid")
local scale = require("@std/scale")
local timer = require("@std/timer")
local ui = require("@std/ui")

local program = {}

program.hardware = {
    speed    = { channel = "frequency", unit = "Hz" },              -- 120-tooth flywheel ring
    pressure = { channel = "analogue", range = "0-5V" },            -- ratiometric 0-400 bar sender
    start    = { channel = "digital", pull = "up", active = "low" },
    valve    = { channel = "low_side", pwm = 200 },                 -- 200 Hz proportional valve
    alarm    = { channel = "low_side" },
    can      = { channel = "can", bitrate = 250000 },
    panel    = { channel = "screen" },
}

program.config = {
    target_rpm = { default = 1500, min = 600, max = 2200, unit = "rpm", label = "Target speed" },
}

program.rate = 100 -- ticks a second, within the part's class

local governor = pid.new({ kp = 0.004, ki = 0.01, out_min = 0, out_max = 1 })
local low_pressure = timer.on_delay(2.0) -- IEC 61131-3 TON: true after 2 s of a true input
local rpm, bar = 0, 0

function program.tick(sys, hw)
    rpm = hw.speed * 60 / 120
    bar = scale.linear(hw.pressure, 0.5, 4.5, 0, 400)
    if hw.start then
        hw.valve = governor:update(sys.config.target_rpm, rpm, sys.dt)
    else
        hw.valve = 0
        governor:reset()
    end
    hw.alarm = low_pressure:update(hw.start and bar < 20, sys.dt)
    hw.can:send(0x18FF1000, scale.pack_u16(rpm, 0.125), { extended = true })
end

program.draw = {}
function program.draw.panel(sys, c)
    c:clear("background")
    ui.dial(c, { x = 20, y = 20, size = 200, value = rpm, max = 2500, unit = "rpm", label = "Engine" })
    ui.bar(c, { x = 240, y = 40, w = 40, h = 160, value = bar, max = 400, unit = "bar" })
end

return program
```

### 1.3 The interface

| Part | Meaning |
| --- | --- |
| `program.hardware` | The signals the program needs, each with a channel kind and its configuration ([`computers-hardware.md` §1.2](computers-hardware.md#12-hardware-channels-and-pin-mapping)). The builder reads it by loading the file in a scratch VM with no I/O, maps each signal to a channel and shows it for wiring. The editor turns it into a type, so `hw.sped` is an error in strict mode |
| `program.config` | Settings a player changes in the part's panel without opening the code (plan §22.5): numbers with range and unit, booleans, choices. Stored per part in the vehicle file; read as `sys.config` |
| `program.rate` | Ticks a second, clamped to the class's range |
| `program.setup(sys)` | Optional; runs once at boot within the boot budget |
| `program.tick(sys, hw)` | The scan: read inputs from `hw`, write outputs to `hw` |
| `program.draw.<screen>(sys, canvas)` | Per screen, at its refresh rate ([`computers-hardware.md` §8](computers-hardware.md#8-screens)) |
| `program.wake(sys, reason, elapsed)` | Optional; after sleep or dormancy |

**`hw`**: inputs in SI units of their channel (volts, amperes, hertz, seconds, counts, booleans); outputs as booleans,
duty (0-1, signed for bridges), volts or amperes; `hw.diag.<output>` gives each driver's diagnostic state; bus ports
are objects (`hw.can:send(id, data, opts) → boolean`, `hw.can:frames()` iterating `{ id, data, time, extended }`,
`hw.can.state`, error counters, `hw.can:recover()`; `hw.rs485:write`, `:read`); screens report `hw.panel.touches`.
Engineering units come from conversions the program does, as on a real controller (`@std/scale`).

**`sys`**: `time`, `dt`, `ticks`, `clock_of_day` (with the real-time clock option), `random()`, `retain` (survives
resets and power loss), `sleep(spec)`, `background(fn)`, `log(...)`, `dtc(code, active)` (diagnostic codes for the
diagnostic tool), `reset_reason`, `boot_count`, `supply` (its own measured supply), `temperature` (board),
`load` (share of last tick's budget used), `budget_left()`, `restart()`, `config`.

One source of truth, the API registry in `kn-computer`, generates the Rust bindings, the editor's type definitions
and the manual page, so they never disagree.

### 1.4 Sleep and wake

`sys.sleep({ after = 600, on_change = { "start" }, above = { pressure = 1.0 }, on_bus = { "can" } })` stops ticking
until a wake condition holds, drawing standby current. A protection relay that sleeps until its current input crosses
pickup costs nothing until the fault; ten thousand sleeping controllers cost under a millisecond a frame
([master §7](computers.md#7-monster-scenes-and-budgets)).

### 1.5 Programs, vehicles and the world

- **Library and versions.** Program files live in the player's library; every version ever flashed is kept in a
  content store by hash, so a save always finds the exact program its computers ran.
- **In the builder,** a part uses the library's current version: fix a governor once and every vehicle being built
  with it gets the fix (the first game's double-paste trap, plan §1.10, cannot recur).
- **In the world,** a computer keeps the program it was flashed with until it is reflashed: with the diagnostic tool
  over its bus ([`computers-hardware.md` §7.4](computers-hardware.md#74-gateways-diagnostics-and-flashing)), or in a
  workshop with "update programs".
- **Sharing.** Exporting a vehicle or sub-assembly bundles the source of every program it uses; importing adds them
  to the content store under their hashes and shows them as `imported/<name>`, never overwriting the player's own.

## 2. The code editor

A panel in the clean premium style (plan §22.2), in the builder, on the workshop bench, and in the world through a
laptop part or the diagnostic tool:

- **Editing:** syntax highlighting from our own Luau tokenizer, line numbers, folding, search and replace, undo for
  everything, bracket matching, the shared monospace face.
- **Completion, hover and types:** `luau-lsp` (MIT), the open-source Luau language server, shipped as a signed helper
  executable and spoken to over standard input and output, never a network socket. It reads generated definitions of
  our API (`kinetic.d.luau`) and of the program's own `hw` type. If it is missing or crashes, the editor still has
  highlighting, compile errors and completion of API names from the registry.
- **Errors with line numbers:** compile errors come from the VM's own compiler (authoritative); type errors and lint
  warnings from the language server (advisory, strict mode when the file says `--!strict`); runtime faults from the
  computer's event log, with the traceback's lines linked into the source.
- **Our checks:** declared inputs never read, outputs never written, signals the part cannot provide, and a program
  whose typical cycle use (measured on the bench) exceeds half its class.
- **Optimisation:** programs compile at Luau's level 2 for everyone. A program may say `--!optimize 1` to keep every
  local visible to the debugger; the directive is part of the program, so its cost is the same debugged or not.

## 3. Shipped programs: easy start, depth later

- **Ready sub-assemblies carry ready programs** (plan §12.2, §22.5): an engine with its controller programmed, a
  generator set with its controller and screen, a crane with its load moment indicator, an excavator with its joystick
  controller. A new player never sees code: they drive, and they change `program.config` settings in plain words.
- **Open the code** on any controller shows its program read-only; **make my own copy** puts an editable copy in the
  library and points the part at it.
- **Write your own** from an empty template, an example, or the node editor.
- Shipped programs are written to the same standard as the stdlib: commented, typed, tested on benches.

## 4. The debugger

| Feature | How |
| --- | --- |
| Breakpoints, step in, over, out | Luau's debug interface (`lua_breakpoint`, the `debugbreak` callback, `lua_singlestep`, `lua_break`), reached through `kn-luau`'s audited FFI module ([`computers-vm.md` §7](computers-vm.md#7-one-vm-per-computer-lifecycle-and-the-hot-path)) |
| Call stack, locals, upvalues, module tables, the `hw` image | Read passively between instructions: the debugger never runs code in the VM, so it allocates nothing there |
| Watch values | The same passive reads, refreshed after every tick or at a break, formatted deterministically |
| Conditional breakpoints and logpoints | Conditions are comparisons of watchable paths with constants (`rpm > 1800 and hw.start`), parsed and evaluated in Rust; a logpoint records values without stopping |
| Break on fault | In world-pause mode the faulting VM is held for inspection before the fault policy resets it |
| Rewind | On a bench, the computer's VM is snapshotted every second and its input images and frames logged; "rewind to tick N" restores a snapshot and replays the log into the VM alone, bit for bit, so past values can be inspected (about 1.2 MB a minute for a 24-pin, 100 Hz computer) |
| Coverage | Luau's line coverage (`mlua`'s `Function::coverage`) on bench runs; P3 does not count the coverage instructions, so cycle costs are unchanged |

**Two ways to stop.** *World pause* (the default) freezes the whole simulation at the break: stepping, watching and
continuing then give exactly the run that had no breakpoints (CMP-15), because the debugger adds no cycles and
mutates nothing. *Live halt* stops only that computer while the world runs on, as a hardware debugger halts a real
processor: its outputs hold and its watchdog is frozen, as debug-halt modes on real microcontrollers do. Live halt
marks the session as no longer reproducible.

## 5. The logic analyser and oscilloscope

Engineering-layer instruments, attached to any computer, pin, output or bus segment (and the workshop's hand-held
oscilloscope, plan §23.3, uses the same engine):

- **Logic analyser:** pins as the computer saw them (raw volts, converter code, digital state), outputs (command and
  actual current), every frame on a segment including error frames with exact times, and the computer's own trace:
  each tick's start, its cycle use as a bar against the budget, overruns, sleeps, resets. Seeing the scan cycle
  happen is the best way to teach it.
- **Triggers:** edge, level, frame identifier and data match, error frame, fault, reset.
- **Decoders:** CAN, J1939 (parameter group names from our own database), LIN, Modbus RTU, UART.
- **Oscilloscope:** probes on any network node, sampled at the 240 Hz step and marked as true samples. PWM outputs
  and bus lines can also be shown as **reconstructed** waveforms, drawn from the duty, frequency, supply and the
  driver's datasheet edge times, or from a frame's actual bits, and always labelled "reconstructed", because the
  network solves averages (plan §24.4: honesty).
- **Export:** CSV and value change dump files (IEEE 1364 §18), readable by common waveform viewers.
- Instruments read the simulation's published state after each step; they never change it.

## 6. The node editor

Simple logic without typing (plan §6.4), one runtime, one budget, one debugger, because it writes Luau.

- **Blocks:** the IEC 61131-3 standard function blocks under their standard names (`TON`, `TOF`, `TP`, `R_TRIG`,
  `F_TRIG`, `CTU`, `CTD`, `CTUD`, `SR`, `RS`), logic, comparison, arithmetic, select, limit, scale, lookup table,
  filter, ramp, hysteresis, PID, a state machine block, bus receive and send, and screen widgets.
- **Execution order:** by data flow; a feedback loop needs an explicit `PREV` block (the value from the last tick), as
  feedback variables in function block diagrams do; ties broken by position (top to bottom, left to right), then by
  block number. The order is shown on the blocks in the engineering layer.
- **Code generation:** readable Luau, one statement per block, named after the block's label
  (`local pump_on = start_latch:update(start, stop)`), stateful blocks instantiated from `@std` at the top, a header
  saying the code is generated. The graph is stored in the same file as a trailing comment block, so a node program is
  still one file, and comments do not change the bytecode or its cycles. A source map links each generated line to its
  block, so the debugger's live values appear on the wires and breakpoints can be set on blocks.
- **One way:** *convert to code* turns a node program into an ordinary program permanently. Parsing arbitrary Luau
  back into blocks is not attempted: it would work for simple cases and fail confusingly for the rest.

## 7. The machine library (`@std`)

Written in Luau, typed, shipped read-only, versioned with the computer API, and licensed for reuse under MIT OR Apache-2.0, as the code is (decided as recommended,
[master §11.2](computers.md#112-owner-decisions)).

| Module | Contents | Source |
| --- | --- | --- |
| `pid` | Parallel and ideal forms, derivative on measurement with filtering, anti-windup by clamping or back-calculation, bumpless manual/auto transfer, set-point weighting | Åström & Hägglund (2006) |
| `filter` | First-order low and high pass, moving average, median, biquads, rate limiter, slew | Bristow-Johnson, *Audio EQ Cookbook* |
| `timer`, `edge`, `latch`, `counter` | `TON`, `TOF`, `TP`, `R_TRIG`, `F_TRIG`, `SR`, `RS`, `CTU`, `CTD`, `CTUD` with the standard's semantics | IEC 61131-3 |
| `debounce`, `hysteresis`, `ramp` | Counter and integrator debouncers; two-threshold switches; ramps with separate rise and fall rates | Ganssle (2008) |
| `lut` | 1-D and 2-D tables with linear and bilinear interpolation, clamped or extrapolated | — |
| `fsm` | States with entry, exit and timed transitions | — |
| `scale` | Linear scaling, NTC (β and Steinhart–Hart), Pt100/Pt1000 (Callendar–Van Dusen), type K (ITS-90 polynomials), 4-20 mA, packing values into bytes | IEC 60751; NIST ITS-90 tables; Steinhart & Hart (1968) |
| `units` | Conversions and optional checked quantities that carry a dimension and raise on a mismatch | SI brochure (BIPM) |
| `can`, `j1939`, `isobus`, `lin`, `modbus` | Signal packing with scale, offset and byte order; J1939 identifiers, transport protocol and diagnostic messages; Modbus RTU client and server with CRC-16 | SAE J1939; ISO 11783; ISO 17987; Modbus specifications |
| `ui` | Dials, bars, trends, alarm lists, buttons with touch hit-testing, numeric entry, in the shared design language | Plan §18.4a, §22.2 |
| `alarm` | Alarm states (unacknowledged, acknowledged, returned, shelved) and priorities | ANSI/ISA-18.2-2016 |
| `power` | Synchronising check (voltage, frequency and phase windows), droop and isochronous helpers, automatic transfer sequencing | IEEE C37.2 device 25; ISO 8528-5 |
| `starter` | Direct-on-line with overload, star–delta transition timing, soft-start ramp | IEC 60947-4-1 |
| `lifting` | Load moment from load, radius and the rated chart, warning and cut-out thresholds | EN 13000; ISO 10245 |
| `test` | Assertions and bench helpers (§9.1) | — |

The machine programs the plan's heart needs (§23) are built from these: genset auto-start and synchronising,
motor starters, load-sensing pump control, crane load moment indicators, excavator joystick shaping with ramps and
flow sharing, tractor hitch draft control.

## 8. Lessons and examples

Guided lessons (plan §24.3), each a real task with real parts: blink a lamp; a debounced start/stop with a seal-in
contact for a motor starter; star–delta timing; a tank pump with level hysteresis; a speed governor with PID; two
controllers talking over CAN; a dashboard screen; reading a genset controller over Modbus; generator auto-start with
a transfer switch; synchronising two sets; a crane's load moment display; an excavator joystick with ramps. Each has
an example program in the library and a bench test (§9.1) that checks the player's version.

## 9. Makers first (plan §24)

### 9.1 Headless test benches

The forge runs computers without graphics, with the game's own code, so a result in the forge is the result in the
game (CMP-17):

- `kn-forge computer test <file.test.luau>` runs a bench script: a sandboxed Luau file with a `bench` interface
  that places computers, sets pin voltages or wires them to a sub-assembly simulated headless, injects bus frames,
  advances time, and asserts (`bench.expect(hw.valve, "between", 0.3, 0.5)`). Deterministic, so a maker's own
  version control and CI can run it.
- `kn-forge computer run --program <file> --inputs <csv> --out <csv> --vcd <file>` drives a program from a
  time series.
- `kn-forge computer screen --program <file> --at <seconds> --png <file>` renders a screen headless, the
  screens preview of plan §6.4.
- Outputs: pass or fail with the failing tick and line, CSV, value change dump, a coverage report, and cycle use per
  tick (to choose the smallest class that fits).

### 9.2 Exports

| Export | Format |
| --- | --- |
| The program | Its Luau file, plain text, ready for version control |
| Pin map and wiring list | CSV: signal, channel, connector cavity, wire, the part it reaches |
| Signal database | Our own documented TOML: each bus message a program sends or receives, with identifier, period, signals, scale, offset and byte order |
| Traces | CSV and value change dump |
| Node programs | PLCopen XML (IEC 61131-10), function block diagram, when every block maps to an IEC 61131-3 standard function or block; otherwise refused, naming the block |

Luau programs are not translated into other languages: no translation would be faithful enough to trust.

### 9.3 Prototyping real control logic

What transfers to real hardware: the logic, the state machines, timing at 10 ms and slower, alarm and interlock
design, bus message design and bus load, and PID structure (gains transfer only as far as the plant model is
accurate, which each model states, [`validation.md`](validation.md)).

### 9.4 What matches real controllers and what does not

| Aspect | Matches | Does not |
| --- | --- | --- |
| Scan cycle | Read inputs, execute, write outputs; task intervals; overrun and watchdog; IEC 61131-3 timer semantics | I/O resolution is the 4.17 ms network step; several ticks per step see held inputs |
| Inputs and outputs | Converter resolution, range, filtering, thresholds, earth offset, driver current limits, thermal shutdown and diagnostics | Sub-step edges; PWM ripple (averaged, reconstructed for display) |
| Power | Brown-out, hold-up, boot time, standby drain, wake sources | Microsecond transients; electromagnetic compatibility |
| Buses | CAN frame-exact timing, arbitration, error confinement, termination and length effects; LIN and Modbus timing | Delivery quantised to the step; bit-level physical waveforms are reconstructed |
| Language | Logic and timing behaviour | Luau's doubles and garbage collector are not a microcontroller's fixed-point or single-precision C, or a PLC's typed Structured Text; code does not port, the logic does |

### 9.5 Honesty

Kinetic is not certified engineering or functional-safety software. Nothing in it is qualified under IEC 61508,
IEC 61131-6, IEC 62061, ISO 13849-1 or ISO 26262; a program that works in Kinetic proves nothing about a real
machine's safety. Real emergency stops, load moment cut-outs and interlocks need safety-rated hardware and certified
engineering. The manual and the export dialog say so plainly (plan §24.4).

## 10. The agent player and the flow view

- The agent player (`docs/agent-player.md`) reads each computer's console, event log, trace and cycle load through
  its protocol, so it can test programs and screens as it tests the rest of the game, and its `--lab computers` pass
  is part of the gate.
- The flow view (plan §14.4a) shows wires flashing with their state and frames travelling along bus cables, coloured
  by identifier class, and a computer's cycle load as a soft ring on its housing; point-and-read on a computer shows
  its class, rate, load, memory, resets and faults.

## 11. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `CMP-13` | `@std` timers, edges and counters at 100 Hz against IEC 61131-3's timing definitions | Every output transition at the expected tick |
| `CMP-14` | `@std/pid` closing a loop around a first-order plant written in Luau, against a Rust reference of the same discrete equations; and the step response against the continuous closed-loop solution | Bit-identical to the reference; overshoot and settling within the discretisation error |
| `CMP-15` | Debugger neutrality: breakpoints, stepping, watches and logpoints in world-pause mode | The run equals the run without them, bit for bit |
| `CMP-16` | Node editor: each block's generated code against its reference behaviour; generated code under strict type checking | Behaviour matches; zero warnings |
| `CMP-17` | Forge and game parity: one bench run headless and in the game | Identical traces |

## 12. References

- Luau documentation: syntax, type checking, `require` by string, directives. luau.org.
- `luau-lsp`, the open-source Luau language server (MIT).
- IEC 61131-3:2013. *Programmable controllers — Part 3: Programming languages*. IEC 61131-10:2019. *Part 10: PLC
  open XML exchange format*.
- IEEE 1364-2005. *Verilog Hardware Description Language*, §18 (value change dump).
- Åström, K. J., & Hägglund, T. (2006). *Advanced PID Control*. ISA. ISBN 978-1-55617-942-6.
- Ganssle, J. (2008). *A Guide to Debouncing*. The Ganssle Group.
- Bristow-Johnson, R. *Cookbook formulae for audio equalizer biquad filter coefficients* (Audio EQ Cookbook).
- Steinhart, J. S., & Hart, S. R. (1968). Calibration curves for thermistors. *Deep Sea Research* 15(4), 497–503.
- IEC 60751:2022 (platinum resistance thermometers); NIST ITS-90 thermocouple tables (Monograph 175).
- ANSI/ISA-18.2-2016. *Management of Alarm Systems for the Process Industries*.
- IEEE C37.2-2022. *Electrical Power System Device Function Numbers*. ISO 8528-5:2022 (generating sets).
- IEC 60947-4-1:2018 (contactors and motor starters). EN 13000:2010+A1:2014 (mobile cranes); ISO 10245 (cranes:
  limiting and indicating devices).
- IEC 61508 (functional safety), IEC 61131-6 (functional safety of PLCs), IEC 62061 and ISO 13849-1 (safety of
  machinery), ISO 26262 (road vehicles functional safety).
- BIPM (2019). *The International System of Units (SI)*, 9th edition.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): the machine library's licence recorded as decided, MIT OR Apache-2.0 (the check's §5 item 17).
