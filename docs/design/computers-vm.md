# Computers: the Luau VM boundary

The virtual machine half of [`computers.md`](computers.md): how one Luau VM per computer is embedded through `mlua`
in one audited boundary crate (`kn-luau`), sandboxed, metered, kept deterministic, saved exactly, and made safe to
share (plan §6.4, §12.2, §17.4, §17.6a, §22.4).

**Sources:** the Luau documentation (luau.org: *Sandboxing*, *Performance*, *Library*, *Syntax*, *Type checking*) and
its source (`luau-lang/luau`, MIT), the `mlua` documentation (docs.rs/mlua, MIT), IEEE 754-2019, Goldberg (1991),
Monniaux (2008), the Clang manual on `-ffp-contract`, musl libm (MIT), and the published persistence approach of
the Pluto and Eris libraries for Lua (both MIT; studied for the method, no code taken). Facts marked **(C0)** are
checked in the spike (phase C0, [`computers.md` §9](computers.md#9-phased-plan)) before anything is built on them.

---

## 1. The choice: Luau through `mlua`

| Question | Decision | Why |
| --- | --- | --- |
| Language | Luau (MIT), the owner's choice (plan §11.5) | Small, fast interpreter; a sandbox designed in from the start (read-only builtins, `safeenv`, per-thread environments); an interrupt callback at safepoints; gradual types; existing editor tools |
| Binding | `mlua` (MIT) with features `luau` and `vendored`, plus `send` so a VM can move between worker threads while not running | The maintained Rust binding with first-class Luau support: `Lua::sandbox`, `Lua::set_interrupt` returning `VmState::{Continue, Yield}`, `Lua::set_memory_limit`, `Compiler`, Luau `Buffer`, `Thread::reset`, `Function::coverage` |
| Luau source | A vendored copy of the `luau0-src` crate (MIT, the source crate `mlua-sys` builds) in `vendor/luau0-src`, wired with `[patch.crates-io]`, carrying our patch set (§2) | Determinism and metering need six small changes inside the VM that no embedding API offers |
| Native code generation (`luau-jit`) | **Off** | Writable-then-executable memory, a larger audit surface, and the interpreter is fast enough for the budgets ([`computers.md` §7](computers.md#7-monster-scenes-and-budgets)); revisit only if a measured scene needs it |
| Loading bytecode | **Never from outside.** Programs travel as source and are compiled on this machine | Luau's VM does not verify bytecode; malformed bytecode can corrupt the VM (Luau sandboxing notes) **(C0: confirm wording)** |

Licences: Luau, `luau0-src`, `mlua`, `mlua-sys` and musl libm are MIT; `cc` (build only) is MIT OR Apache-2.0. All
pass `deny.toml` **(C0: `cargo deny check` with the vendored path crate)**. The game's `ASSETS-LICENSE.md` and the
credits screen carry Luau's and musl's notices.

## 2. The vendored, patched Luau

Every change is a numbered patch file in `vendor/luau0-src/patches/`, applied by a script and re-applied on each
upstream bump, with its own test in `kn-luau`. The patches are written to be proposed upstream where they fit.

| Patch | What it changes | Why | Size (est.) |
| --- | --- | --- | --- |
| **P1 Deterministic maths** | The `^` operator (`luai_numpow`), the `math` library and the fast-call builtins (`lbuiltins.cpp`) for `sin cos tan asin acos atan atan2 exp log log10 pow sinh cosh tanh` and the `vector` functions that use them call a vendored copy of musl's libm (the same algorithms the Rust `libm` crate ports) instead of the platform's | Platform maths libraries differ in the last bit between vendors and versions; a builtin fast call bypasses any table we replace, so the fix has to be inside the VM | ~150 lines + musl sources |
| **P2 Address-free identity** | Tables, closures, userdata, threads and buffers get a 32-bit serial from a per-VM counter at creation; hashing a reference key uses the serial, not the address; `tostring` of a reference prints `table: #42` | Address-based hashing makes `pairs` order over reference keys differ from run to run (ASLR, allocator state); printed addresses leak the host's memory layout | ~200 lines |
| **P3 Instruction counter** | The interpreter's dispatch loop counts executed instructions in a register and writes the count to the `lua_State` at every safepoint, call and return | An exact, machine-independent measure of work for the budget (§4) | ~60 lines |
| **P4 Metered C library** | Builtins whose work grows with their arguments charge it to the same counter and check the budget inside their loops: the pattern matcher (`find`, `match`, `gmatch`, `gsub`), `string.rep`, `format`, `split`, `table.concat`, `sort`, `move`, `clone`, `create`, `buffer` copies and fills, `utf8` walks | Without it, `string.rep("x", 1e9)` or a backtracking pattern runs for seconds inside C with no safepoint | ~250 lines |
| **P5 Persistence** | `lua_persist` / `lua_unpersist`: write and rebuild everything reachable from a VM's roots (§9) | Saves restore every computer exactly (plan §17.6a, §22.4) | ~2,000 lines |
| **P6 Limits** | Build defines, not code: Lua call depth 200, C call depth 100, a per-thread stack cap, parser recursion limit kept | Bounds recursion before the memory cap is reached, so a runaway faults quickly | defines |

**Build flags** (in the vendored crate's `build.rs`): `-O2`, `-ffp-contract=off` (Apple Clang contracts `a*b+c` into
fused multiply-adds by default; Rust never does, and a fused result differs in the last bit), no `-ffast-math`, no
`-march=native` (the same binary on every Mac), `-fstack-protector-strong`, `-D_FORTIFY_SOURCE=2`. The C++ is
compiled once and cached in the target directory; its cost to `just ci` is measured in C0 (risk R4 in the master).

## 3. The sandbox

Each computer's VM is created with only the libraries below, then `Lua::sandbox(true)`, which makes the builtin
libraries and the global table read-only and marks the environment safe for fast calls. The program runs in its
own environment table on top of that.

| Library | Exposed | Removed or replaced |
| --- | --- | --- |
| base | `assert error ipairs next pairs pcall xpcall rawequal rawget rawset rawlen select setmetatable getmetatable tonumber tostring type typeof unpack` | `print` → the computer's console (rate-limited, charged); `getfenv setfenv` removed; `loadstring` and `load` absent; `collectgarbage` → `"count"` only, returning this VM's bytes; `gcinfo` removed; `newproxy` removed |
| `math` | Everything, through P1 | `math.random` and `math.randomseed` → the computer's seeded stream (§8.5) |
| `string`, `table`, `buffer`, `bit32`, `utf8`, `vector` | Everything | Metered by P4; `string.format` numeric conversions routed through a deterministic formatter (§8.3) |
| `coroutine` | Everything | Coroutines count against the memory cap like any object |
| `debug` | `traceback`, `info` | Everything else absent |
| `os`, `io` | **Nothing** | No clock, no date, no files, no processes |
| `require` | `@std/...` (the shipped library), `@lib/...` (programs in the player's library), mod libraries (`@mod/<id>/...`) | Nothing on the host's file system; resolution is done by the loader before the VM starts, so a module is source text the loader already holds |

The host API (`sys`, the `hw` image, canvases, bus ports) is the only bridge to the game, described in
[`computers-programming.md` §1](computers-programming.md#1-the-program-model). Every host function is a Rust closure
registered through `mlua`'s safe API, takes plain values, returns plain values, never panics (crate rule 5), and
charges its cost (§4.2).

## 4. The budget: cycles

### 4.1 What a cycle is

A computer's performance class ([`computers-hardware.md` §1](computers-hardware.md#1-the-controller-part)) gives it a
clock in **cycles per second**. A cycle is one executed Luau instruction (P3), plus the charges in §4.2 for work done
outside the interpreter. The count is a pure function of the program and its inputs: identical on every Mac, at
any thread count, in the game and in the forge.

The budget for one tick is `clock ÷ tick rate`: a class M controller (4 M cycles/s) at 100 Hz has 40,000 cycles a
tick. Luau's interrupt callback runs at safepoints (loop back-edges, calls and returns, GC steps; `lua.h`) and
compares the counter with the budget. Straight-line code between safepoints is bounded by the program size cap, so
the overshoot past the budget is bounded and, being a function of the code, deterministic.

### 4.2 Charges

| Work | Charge (cycles) | Note |
| --- | --- | --- |
| A Luau instruction (including a fast call) | 1 | P3 |
| A transcendental maths function | +20 | P1 builtins and `math.*` |
| Bytes allocated | +1 per 16 bytes | So garbage made per tick, and the collector work it causes, is bounded by the budget |
| String and table builtins | +1 per 8 bytes or elements touched; patterns +1 per matcher step | P4 |
| `hw` bus send | +50, +2 per payload byte | |
| Canvas command | +20, +1 per text character | Drawing counts (plan §6.4) |
| `print` / `sys.log` | +100, +1 per character | Plus a rate limit |
| `sys.retain` write | +40 | |

The table lives in `kn-computer` as data and is versioned with the computer API; changing a charge changes results,
so it changes only with an ADR.

### 4.3 Overrun and the watchdog

Every tick runs inside a Luau coroutine, so the interrupt can suspend it:

1. **Overrun.** The counter passes the tick's budget at a safepoint: the interrupt returns `VmState::Yield`. The scan
   did not finish: outputs keep their last values, the next scheduled tick is skipped (counted as a missed tick) and
   the suspended scan resumes in that slot with a fresh budget, as a real processor that is still busy simply
   continues. A real controller behaves the same: a scan longer than its interval delays the next one.
2. **Watchdog.** If a scan is still unfinished after the watchdog time (default three tick periods; a part setting
   from one to ten, since real watchdog windows are configured per product), the watchdog bites: the VM is
   discarded, every output goes to its de-energised state at once (a reset microcontroller's pins go to high
   impedance, so drivers switch off), and the computer reboots after its boot time
   ([`computers-hardware.md` §2](computers-hardware.md#2-power-reset-and-boot)).
3. **Visible.** The part's status lamp flashes the reset; its screen goes dark and shows the boot screen; the reset
   reason (`watchdog`) and the line and stack where the scan was when the dog bit are kept in the computer's event
   log, shown in the editor and the diagnostics view, and readable over the bus as a diagnostic code. An infinite
   loop is a boot loop the player can see and diagnose, costing the game exactly its budget each tick.

**Background tasks.** A program may register background coroutines (`sys.background(fn)`). They get the cycles the
tick left unused, are suspended at the budget with no watchdog, and resume next tick: the equivalent of a PLC's
freewheeling task or an RTOS idle task, for long calculations (a route plan, a table rebuild).

**Boot budget.** `setup` runs during the boot time with `boot time × clock` cycles; a `setup` that overruns it is a
boot failure (reset reason `boot`), retried with back-off (1, 2, 4 … 60 s) so a broken program cannot cost a boot per
tick.

## 5. Memory

| Measure | Rule |
| --- | --- |
| Heap cap | The class's RAM: 64 KiB (S), 256 KiB (M), 1 MiB (L), 4 MiB (XL), set with `Lua::set_memory_limit`. Exceeding it raises a memory error in the running coroutine: a program fault (§6) |
| What counts | Everything the VM allocates: tables, strings, closures, coroutine stacks, buffers, compiled prototypes. Program size therefore counts against RAM, as flash and RAM do on a real part |
| Program size | Source at most 32 KiB (S), 128 KiB (M), 256 KiB (L), 512 KiB (XL) per package, checked by the loader before compiling |
| Garbage collection | Automatic collection is stopped; after each tick the host runs an incremental step sized to that tick's allocation (`LUA_GCSTEP`). A full collection happens only when the heap passes 90 % of the cap, and only in that VM. The collector's work is not charged as cycles (it is the host's cost), but it is bounded because allocation is |
| Base cost | An empty sandboxed VM with the libraries above: estimated 30-40 KiB, outside the cap (it is the part's firmware) **(C0: measure)** |
| Live VMs in the world | A sleeping VM still holds its heap (about 75 KiB for a typical controller), so 10,000 live VMs would be about 750–800 MB, against a 0.15 GB Luau pool in the frame's memory budget. **Live VMs are capped to computers within LOD1 of the player** (plus the player's own machines); everything farther is a dormant blob (§9) |

## 6. Faults

| Fault | Cause | Behaviour |
| --- | --- | --- |
| Runtime error | `error()`, a type error, indexing `nil`, a memory error | By the part's **fault policy**: `restart` (default for vehicle controllers: reset and reboot, as an ECU's fault handler does) or `stop` (default for the DIN-rail logic controller: outputs off, fault lamp on, stays stopped until its reset button, a power cycle or a reflash, as a PLC goes to STOP). Restarts back off as boot failures do |
| Watchdog | §4.3 | Reset and reboot |
| Boot failure | `setup` errors or overruns | Back-off retries |
| Brown-out, overvoltage, overheating | [`computers-hardware.md` §2](computers-hardware.md#2-power-reset-and-boot) | Reset, or damage |

Every fault records time, reason, message (truncated to 512 bytes) and a traceback with source lines; the last 64
are kept per computer. A fault stops that computer only: its VM is reset or dropped, its outputs de-energise, and no
error ever reaches the simulation thread as a panic. `mlua` turns Lua errors into Rust `Result`s; host closures
return errors rather than panic.

## 7. One VM per computer: lifecycle and the hot path

```text
Unpowered ──power good──▶ Booting (setup, boot budget) ──▶ Running ◀──▶ Sleeping (no ticks, standby current)
    ▲                          │ fail: back-off                │ overrun ▶ Suspended scan ─▶ watchdog ▶ Reset
    └──────── power lost / reset / stop policy ◀───────────────┴─────────────── fault ────────────────────┘
```

- **Create.** The loader compiles each distinct program once per load (`mlua::Compiler`, optimisation level 2,
  debug level 2 for line numbers and locals) and keeps the bytecode in memory; each computer gets its own `Lua`, the
  sandbox, the host API and the program loaded from that bytecode. Nothing is shared between two computers' VMs.
- **The hardware image.** Before a tick, `kn-computer` writes the latched inputs into the program's `hw` table with
  `Table::raw_set` against interned keys, so no strings are allocated; after it, the declared outputs are read back
  with `raw_get`. About 20-40 ns a pin **(C0: measure; a `buffer`-backed image is the fallback if it is slower)**.
- **Parallel.** A VM is touched by one worker at a time. Computers share no mutable state during a tick, so the
  results do not depend on which worker runs which computer or in what order; work stealing is allowed. Everything
  that crosses computers (bus frames, wires) is merged afterwards in computer-id order
  ([`computers-hardware.md` §6](computers-hardware.md#6-scheduling-thousands-of-computers)).
- **Where ticks run, and what they cost the frame.** Ticks run in the simulation's **cold pool** (utility QoS, mostly
  on efficiency cores) of the frame's thread plan (`rendering.md` §3.5). The interpreter on an E core runs at about **0.4×** a P
  core's speed. Cycle budgets and results are unaffected (they are counts, not time), but the wall cost is counted
  with that slowdown. There are no "eight free workers" in the game frame: the simulation as a whole has about 4.0
  P-units (`consistency.md` §3.1), so scene S1's 1,000 computers (8.6 core-ms a frame) cost about **2.2 ms of wall time
  in the game**, not
  1.1 ms (`docs/research/prevalidate-frame-budget.md` §1.4, item 6; `computers.md` §7.3 is restated by its own
  pre-validation pass). Computer tick rates are the fourth CPU item to drop on the base M4, with warnings, by the
  per-vehicle rule in work units (`computers.md` §7.3; `consistency.md` §6).
- **Interface** (`kn-luau`, all safe Rust to its callers):

```rust
pub struct VmConfig { pub heap_cap: Bytes, pub budget_per_tick: Cycles, pub seed: u64, pub api: ApiVersion }
pub struct Vm { /* one mlua::Lua, its interned keys and counters */ }

impl Vm {
    pub fn boot(program: &CompiledProgram, cfg: &VmConfig, host: &HostApi) -> Result<(Self, Report), VmFault>;
    pub fn tick(&mut self, image: &mut HwImage, budget: Cycles) -> Result<TickReport, VmFault>; // ran, suspended, cycles used
    pub fn background(&mut self, budget: Cycles) -> Result<Cycles, VmFault>;
    pub fn persist(&self) -> Result<Vec<u8>, PersistError>;
    pub fn restore(program: &CompiledProgram, cfg: &VmConfig, host: &HostApi, bytes: &[u8]) -> Result<Self, PersistError>;
    pub fn debug(&mut self) -> DebugSession<'_>;   // breakpoints, stepping, passive reads (programming §4)
    pub fn heap_bytes(&self) -> Bytes;
}
```

`kn-luau` knows nothing of pins, buses or screens: those are `kn-computer`'s. The interface is small enough that
swapping the language later (plan §6.4) touches only this crate and the editor's language support.

## 8. Deterministic numbers and order

### 8.1 Arithmetic

Luau numbers are IEEE 754 doubles. `+ − × ÷`, `sqrt`, `floor`, `ceil`, `fmod`, `abs` and comparisons are correctly
rounded or exact by the standard, so they agree everywhere once contraction is off (`-ffp-contract=off`, §2). The
transcendentals go through musl (P1). Luau's `vector` type is single precision with the same rules. A golden test
compares a million random arguments per function between Luau and Rust `libm`: they are expected bit-identical,
since both are musl's algorithms; any difference is documented, and neither side's result changes silently.

### 8.2 Order

| Source of order | Deterministic? | Rule |
| --- | --- | --- |
| `ipairs`, numeric `for` | Yes | — |
| `pairs` over string, number, boolean or vector keys | Yes: hash of the value, no per-process string seed in Luau **(C0: confirm; if seeded, the seed is fixed by a define)** and a node layout set by the insertion history | — |
| `pairs` over table, function, userdata, thread or buffer keys | Not upstream (address hashing) | Fixed by P2's serials, which are per-VM and saved with the VM (§9) |
| `table.sort` | Yes for a given comparator and input (Luau's own sort, no randomised pivot) | An inconsistent comparator raises the same error everywhere |
| Garbage collection timing | Yes: the collector is stepped by the host from the allocation count (§5), never by time | `collectgarbage("count")` is therefore deterministic too |

### 8.3 Formatting and parsing numbers

`tostring` of a number uses Luau's own shortest round-trip printer rather than the C library **(C0: confirm; if not,
a patch adds one)**. `string.format` with `%d %i %f %e %g %x %o %a` is replaced by a Rust formatter (correctly rounded,
platform-independent); string formats pass through. `tonumber` uses Luau's parser; if it defers to the C library's
`strtod`, which is correctly rounded on macOS, the case is recorded and a Rust parser is the fallback.

### 8.4 Time

No wall clock exists in the VM. `sys.time` is the computer's own clock (ticks since boot times the exact period,
from an integer time base; [`computers-hardware.md` §5](computers-hardware.md#5-the-clock-and-the-scan-cycle)), and
`sys.clock_of_day` is the game's calendar through the part's real-time clock option.

### 8.5 Randomness

One stream per computer: SplitMix64 seeding a PCG32 (O'Neill 2014), seeded from `(world seed, part id, boot count)`,
its state saved with the VM. `math.random` draws from it. A program that wants the same sequence after every reboot
seeds it itself.

## 9. Saving a VM exactly

The plan requires saves that restore every computer exactly (§17.6a, §22.4). Luau cannot serialise a running heap,
so P5 adds it, following the published method of Pluto and Eris for Lua (persist the object graph from roots,
replace host objects by names, rebuild references in order).

- **Roots:** the program's environment, its callbacks, the tick coroutine (possibly suspended mid-scan), background
  coroutines, the registry entries `kn-luau` holds, and the P2 serial counter.
- **Permanents:** every builtin and host function, the read-only libraries and the string metatable are written as
  names from a fixed table; restoring maps names back. A function not in the table cannot exist in a sandboxed VM.
- **Prototypes:** written as `(program hash, prototype index)`, never as bytecode, so a save carries no code.
- **Objects:** each written once with its serial; later references are back-references. Tables keep array and hash
  parts in their current layout so `pairs` order continues unchanged; closures keep shared upvalues shared;
  coroutines keep their stack, call frames and saved instruction offsets.
- **Format:** a header (format version, Luau version, patch level, program hash), then the graph; compressed with
  the save. The heap image is not upgraded across versions (the save itself is, `PLAN.md` §13.1): if the program or the VM version
  changed, the computer warm-restarts from its retained memory, as a real controller does after a reflash.
- **Cost:** a typical 50 KiB heap persists in ~50 µs **(C0)**; saving runs off the simulation thread on a copy-free
  snapshot taken between ticks.
- **Proof:** a round-trip fuzz test (random programs, random save points, including mid-scan) requires the restored
  run to match the uninterrupted run bit for bit for 10,000 ticks; and an allocator-perturbation test runs the same
  programs with random dummy allocations interleaved, which must change nothing (risk R7).

**Retained memory** is separate and simpler: `sys.retain` holds plain values that survive resets and power loss, as
battery-backed RAM or EEPROM on a real controller (IEC 61131-3's `RETAIN` variables). A power cycle loses
everything else, as it should.

**Dormancy.** A computer on a vehicle that drops to the statistical tier ([`lod.md`](lod.md)) is persisted to bytes
and its VM freed; on promotion it is restored and continues with a `wake` event carrying the elapsed time, exactly as
it would after a long sleep. A dormant computer costs its byte blob (~10-20 KiB) and no CPU. The **world's grid
controllers** (about 8,000) are dormant blobs at LOD3, not sleeping VMs, and wake to VMs only within LOD1; the frame's
memory budget gives live VMs their own line (`consistency.md` §3.5). Restores join at a fixed tick offset after the
request, as every deferred job does (`rendering.md` §3.3), so a slow machine changes the frame rate, never the results.
- **Saving without a hitch.** Persisting runs off the simulation thread from the double-buffered save snapshot the
  frame uses for every save (`rendering.md` §3.3), so the 0.5–1.2 GB full copy the pre-validation priced never
  happens.

**Fallback.** If P5 cannot be made exact (risk R2), a load warm-restarts every computer from its retained memory and
its state saved through `sys.retain`, and the manual says so. The game stays deterministic from the load onward.

## 10. Security and sharing

Vehicles, sub-assemblies and mods travel as files with programs inside (plan §12.2). The rule: **a shared program
can neither escape its VM nor slow or freeze the game beyond its part's published worst case.**

| Attack | Defence |
| --- | --- |
| Endless loop, endless recursion | Cycle budget and watchdog (§4.3); call depth limit (P6) |
| Memory bomb (tables, strings, coroutines) | Heap cap; allocation charged (§4.2, §5) |
| `string.rep`, `table.create`, `buffer.create` with huge sizes | Size checked against the cap before allocating; charged (P4) |
| Pathological pattern backtracking | Matcher steps metered (P4) |
| Adversarial `table.sort` comparator | Comparator calls metered; invalid order raises an error |
| Huge or deeply nested source | Size caps (§5); the parser's recursion limit; compiled off the simulation thread |
| Malicious bytecode | Never loaded; no bytecode in files or saves (§1, §9) |
| Address or timing side channels | No addresses visible (P2); no clock |
| Reaching other computers or the host | Separate VMs, no shared mutable objects, no `os`/`io`/`load`/`getfenv`; host functions take and return plain values only |
| Console or error spam | Rate-limited, truncated, charged |
| Screen spam | Per-frame command, text and image caps ([`computers-hardware.md` §8](computers-hardware.md#8-screens)) |
| Jamming a bus | Real behaviour: a node sending high-priority frames blocks lower ones (the "babbling idiot" of CAN); it is contained to that bus, shown in diagnostics, and fixed by unplugging or reflashing the node |
| Many computers in one vehicle | Each is bounded by its class; the importer shows the vehicle's worst case (sum of caps) and typical load before spawning, and the player can switch a vehicle's programs off |
| A memory-safety bug in Luau itself | Luau is pinned and updated for fixes; our own fuzzing of the host API and the patched VM runs with AddressSanitizer in a nightly job; an out-of-process VM host is the documented escalation if a sandbox escape is ever found |

**Mod hooks.** Mods may add part presets with their programs, library modules under `@mod/<id>/`, screen images and
icons within size limits, and bus protocol libraries written in Luau. They may not add host functions or native
code: the host API is the same for everyone. The API carries a version (`api = 1`); until the mod interface becomes
stable at release (plan §12.2, §13.1), it changes freely.

## 11. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `CMP-09` | Determinism: S1 scene ([master §7](computers.md#7-monster-scenes-and-budgets)) for 60 s at 1 and 10 threads, twice | State hash identical in all four runs |
| `CMP-10` | Save at a random tick (including mid-scan and inside a background task), restore, continue 10,000 ticks | Identical to the uninterrupted run, bit for bit |
| `CMP-11` | Hostile corpus (each row of §10) on 1,000 computers | Each faults or is capped within its own budget; no frame over 16.7 ms; neighbours unaffected |
| `CMP-12` | Maths: 10⁶ random arguments per function, Luau vs Rust `libm`; `^` vs `pow`; `string.format` vs the Rust formatter | Bit-identical (or each difference documented) |
| `CMP-12a` | Allocator perturbation: the CMP-09 programs with random dummy allocations interleaved | Identical results |

## 12. References

- Luau documentation: *Sandboxing*, *Performance*, *Library*, *Syntax*, *Type checking*. luau.org. Luau source,
  `VM/include/lua.h` (interrupt and debug callbacks), `luau-lang/luau` (MIT).
- `mlua` documentation, docs.rs/mlua; `mlua-sys` and `luau0-src` crates (MIT).
- IEEE 754-2019. *Standard for Floating-Point Arithmetic*.
- Goldberg, D. (1991). What every computer scientist should know about floating-point arithmetic. *ACM Computing
  Surveys* 23(1), 5–48.
- Monniaux, D. (2008). The pitfalls of verifying floating-point computations. *ACM TOPLAS* 30(3), article 12.
- Clang compiler user's manual: `-ffp-contract`. LLVM project.
- musl libc, `src/math` (MIT); the Rust `libm` crate (MIT OR Apache-2.0), a port of it.
- O'Neill, M. E. (2014). *PCG: A family of simple fast space-efficient statistically good algorithms for random
  number generation*. Harvey Mudd College, HMC-CS-2014-0905.
- Steele, G. L., Lea, D., & Flood, C. H. (2014). Fast splittable pseudorandom number generators (SplitMix).
  *OOPSLA 2014*, 453–472.
- Pluto persistence library for Lua 5.1 and Eris persistence library for Lua 5.2/5.3 (both MIT): method only.
- IEC 61131-3:2013. *Programmable controllers — Part 3: Programming languages* (retentive variables, tasks).

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-frame-budget.md` (§8.3, items 17 and 18, as they touch the VM), applied
here: ticks run in the simulation's cold pool on efficiency cores, where the interpreter is about 0.4× as fast, and S1
costs about 2.2–2.7 ms of wall time in the game frame rather than 1.1 ms across eight workers (§7); live VMs are capped
to computers within LOD1, and the world's grid controllers are dormant blobs, since 10,000 live VMs would take
750–800 MB against a 0.15 GB pool (§5, §9); persisting uses the frame's double-buffered save snapshot (§9). The figures
in `computers.md` §7.2–§7.3 themselves sit outside this pass's scope and are restated there.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` C2, C10): the wall cost on the one divisor,
4.0 P-units; the per-vehicle threshold in work units from the static cost model (`computers.md` §7.3).
