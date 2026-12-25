# A fresh review of `kn-terrain-soil` (quality gate row W3)

Static review at 876b9106 by a session that did not write the crate (session 6), reading the code against the
sources it cites. No builds and no runs: a four-hour soak held the machine, so everything here is read from the
code and the literature. Locations are under `crates/kn-terrain-soil/src/`.

**Nothing in this crate is wrong against its sources.** Every law matches the paper it names, in the form that
paper gives, and the numerically careful form is used where it matters. What follows is four notes, in the order
they would matter, and then the list of what was checked.

## 1. Note — a soil with no residual strength would carry no shear at all

`shear/law.rs:47–50`. Wong and Preston-Thomas's law is handed `residual` (`K_r = τ_res / τ_max`), and
`residual <= 0.0` returns zero stress at every displacement. The law's own limit as `K_r → 0` is not zero: the
`1 / (K_r (1 − e⁻¹))` inside the bracket cancels the leading `K_r`, leaving
`τ_max e^(1 − j/K_w) (1 − e^(−j/K_w)) / (1 − e⁻¹)`, a peak of the full `τ_max` at `j = K_w` that falls away to
nothing after it. So a soil described as fully brittle, which is what `K_r = 0` says, would be given no strength
at all rather than a peak with no residual, and a track on it would find no grip whatever.

Nothing ships with `K_r = 0`: every soil in `soil/params.rs` has 0.6 to 1.0, and 1.0 is handed to the ductile law
on purpose (`shear/law.rs:43`, and the docs explain why). So this is a trap for whoever adds a crust or a frozen
layer later, not a live fault. Two ways out, either fine: take the limit above when `K_r` is small, or say in the
doc comment that `K_r` must be positive and have the soil table's own check refuse a zero.

## 2. Note — the bearing capacity leaves out the depth and inclination factors, which makes it conservative

`bearing/capacity.rs:85–97`. The capacity is `c N_c s_c + γ z N_q s_q + ½ γ b N_γ s_γ`: Vesić's factors with De
Beer's shape factors, as `Das` ch. 3 gives them. The same chapter gives depth factors `d_c, d_q, d_γ` and
inclination factors `i_c, i_q, i_γ`, and neither is here.

In the engine's own use this is safe and deliberate: `kn-terrain`'s `capacity_at`
(`crates/kn-terrain/src/contact/bearing.rs:43`) clamps the depth to the footing's own width before calling, so the
footing is always shallow, which is the range where the depth factors are smallest. Even at that clamp they are
not nothing: at `φ = 30°` and `z = b`, Vesić's `d_q = 1 + 2 tan φ (1 − sin φ)² (z/b)` is about 1.29, so the
surcharge term is up to about a third low, and a load that comes in at an angle is treated as if it came straight
down. Both errors are on the safe side (the soil is said to carry less than it does), so the engine sinks a wheel
or a pad sooner than the handbook would. Worth a line in the module's own docs saying that, so that nobody later
reads the formula as the whole of Das ch. 3.

## 3. Note — the ledger reports an overflow on `add` but silently caps it on `total`

`ledger/count.rs:90–99` (`add` gives back `false` when a kind's ticks would overflow) against
`ledger/count.rs:79–81` (`total` folds with `saturating_add`, so a sum past `u64::MAX` comes back as `u64::MAX`
with nothing said). One tick is 625 µg, so a single ledger would need about 1.15 × 10¹³ kg of soil in it to
saturate, which no world will reach. The asymmetry is still worth a line: a caller that trusts `total` has no way
to learn that it was capped, where `add` would have told it.

## 4. Note — `local_shear` is offered and never used

`bearing/capacity.rs:99–104`. Terzaghi's reduction for local shear failure (`c' = ⅔c`, `tan φ' = ⅔ tan φ`) is
public and nothing in the workspace calls it. It is correct and cited; either a scene should use it for the loose
and soft soils Terzaghi meant it for, which is the honest reading of the design, or its doc should say that it is
there for a design yet to come.

## What was checked and found right

- **Bekker's pressure–sinkage law** (`sinkage/bekker.rs:51–56`): `p = (k_c/b + k_φ) zⁿ`, zero at or above the
  surface, against Bekker 1956 and 1969 and Wong 2008 §2.4. The inverse (`sinkage`) is the same law solved for
  `z`, guarded where the soil carries nothing.
- **Reece's width correction** (`sinkage/bekker.rs:33–40`): `k_φ (b/b_ref)^(1−n)` below a 0.25 m reference and
  unchanged at or above it, which is what the design says it is for (a narrow foot or grouser in sand) and matches
  Reece 1965's frictional term growing as `b^(1−n)`.
- **Mohr–Coulomb strength** (`shear/law.rs:8–10`): `τ_max = c + σ tan φ`, with a negative normal stress read as
  zero.
- **Janosi and Hanamoto's ductile law** (`shear/law.rs:21–27`): `τ = τ_max (1 − e^(−j/K))`, written with
  `-expm1(-j/k)`, which is the form that keeps its digits for small `j/K`, where `1 - exp(x)` would lose them.
- **Wong and Preston-Thomas's brittle law** (`shear/law.rs:45–57`): the full form, including where its own maximum
  really sits for each residual ratio, which the doc comment quantifies rather than glossing (`decisions.md` §129).
- **Vesić's bearing factors** (`bearing/capacity.rs:25–32`): `N_q = e^(π tan φ) tan²(45° + φ/2)`,
  `N_c = (N_q − 1) cot φ` with Prandtl's `π + 2` at `φ = 0` where that form is 0/0, and `N_γ = 2 (N_q + 1) tan φ`,
  which is Vesić's and not Terzaghi's or Meyerhof's: the module says so.
- **De Beer's shape factors** (`bearing/capacity.rs:71–82`), with the aspect clamped to `[0, 1]` and the smaller
  side taken as the width, so a strip and a square are the two ends and neither can come out upside down.
- **Bishop's simplified method of slices** (`stability/slip.rs:81–99`): `Σ (c b + W tan φ) / m_α ≥ Σ W sin α` with
  `F = 1` and nothing iterated, which answers "does it hold" rather than "by how much", and is sound because the
  resisting sum rises with `F` while the driving sum does not, so passing at `F = 1` means the true factor is at
  least 1. `m_α` is floored at 0.1, the classic safeguard against a slice near the toe whose denominator goes
  small or negative; the floor only lowers what the arc is said to hold, so it errs the safe way. The plane case
  is Culmann's wedge, as the module says.
- **The exact soil ledger** (`ledger/count.rs`): whole ticks of 625 µg a kind, `checked_add` where a sum could
  overflow, and `take` giving back what it could not. This is what makes the gate's "nothing made from nothing"
  row answerable for soil at all.

## What this review did not cover

The crate's own tests were not run (the machine was held for a soak), and `debris.rs`, `grit.rs`, `state/` (water,
frost) and `stability/bank*` were read only far enough to see what they cite. Whoever takes the next crate should
start there; `state/water.rs` and `stability/bank` are the two with the least citation in their headers.
