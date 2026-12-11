# Battery pack

Main robot battery. Wrap removed by Honza on 2026-12-11 to diagnose why the pack only charges to about 15.7 V.
History of the charging problem: [../phase0-log.md](../phase0-log.md) (2026-12-07 power failure, 2026-12-08 charger measurements).

Notation: **[photo]** = seen on the 2026-12-11 photos, **[log]** = measured earlier (phase0-log), **[datasheet]** = Samsung cell datasheet values from memory (verify), **[assumed]** = inferred, not checked.

## Basic facts

| Item | Value | Source |
|---|---|---|
| Maker | Bech Akku Power baterie s.r.o., CZ-331 42 Kozojedy 141 (the company no longer operates in CZ) | [photo] label, [log] |
| Label | "AKUMULÁTOR 14,4V / 14,5Ah Li-Ion", KW 8/2022 (week 8 of 2022), 50 °C max, CE | [photo] |
| Cells | Samsung SDI **INR18650-29E** (purple wrap) | [photo] |
| Cell count / topology | **20 cells, 4S5P** (4 series groups of 5 parallel cells) | [photo] counted on both weld faces |
| Cell ratings | 2.85 Ah typ (2.75 Ah min), 3.65 V nominal, **4.20 V charge**, 2.5 V cut-off, standard charge 1.375 A, max charge 2.75 A, max continuous discharge 2.75 A | [datasheet] |
| Pack ratings derived | 14.4–14.6 V nominal, **16.8 V full**, ~10 V empty (BMS cut-off probably higher), 14.3 Ah ≈ 206 Wh, charge ≤ ~6.9 A standard / ≤ ~13.7 A max, discharge ≤ ~13.7 A continuous | computed |
| Construction | white plastic cell holders, nickel strips spot-welded (4 welds per cell), thin sense wires under clear tape, black foam pad on one side covering the BMS area | [photo] |
| Main leads | thick red (pack +) and black (pack −, via BMS) silicone wires, "Muldental Elektronik" 4 mm² print | [photo] |
| Connectors | big red 4 mm bullet housings to the robot; a thin red/black pair spliced in, ending in a yellow XT30 = charger connection | [log] |
| BMS | inside the pack under the black foam. Model, current limits and whether it balances: **unknown** (not yet photographed) | [assumed] |
| External balance lead | **none**. Cell taps go only to the internal BMS | [log], [photo] |
| Thin yellow wire | leaves the pack beside the main leads, coiled, end in black heat-shrink. Purpose unknown (NTC, BMS enable or a single tap). It is **not** a balance lead (a 4S balance lead needs 5 wires) | [photo] |

## Wiring schematic

The pack has two weld faces (both ends of the cells). Each face shows 4 × 5 cell ends; the second face is the first rotated by 90°.

- Face A (side photo, 5 columns × 4 rows): one 5-cell strip on row 1, one 10-cell Z strip joining rows 2 and 3, one 5-cell strip on row 4. The thick red lead is soldered to the row 4 strip. [photo]
- Face B (bottom photo, 4 columns × 5 rows): two 10-cell strips, one joining rows 1+2, one joining rows 3+4. A green thin wire on the left strip and a white thin wire on the right strip, plus one extra solder blob on each. [photo]

That pattern is exactly a 4S5P series chain:

```
   Face A (side photo)               cells (rows = groups)             Face B (bottom photo)

   strip row 1  ── B0 ──────►  [ G1:  o o o o o ]  ──────┐
   (to BMS B−)                                           ├── strip rows 1+2 ── B1 (green wire)
                       ┌────►  [ G2:  o o o o o ]  ──────┘
   Z strip rows 2+3 ───┤  B2 (thin wires under tape)
                       └────►  [ G3:  o o o o o ]  ──────┐
                                                         ├── strip rows 3+4 ── B3 (white wire)
   strip row 4  ── B4 ──────►  [ G4:  o o o o o ]  ──────┘
   (thick RED = pack +)
```

Electrically (simplified):

```
                     B4 ─────────────────────────────────────────────┬──────── P+  (thick red) ─┬─ bullet ─► robot
                      │                                              │                          └─ thin red ─ XT30 ◄─ charger
                 ┌────┴────┐                                         │
                 │ G4  5P  │  4.20 V max                             │
                 └────┬────┘                                         │
                     B3  (white wire, face B)  ───────────────►  ┌───┴─────────┐
                 ┌────┴────┐                                     │             │
                 │ G3  5P  │                                     │    BMS      │  cell sense B0..B4
                 └────┬────┘                                     │ (under foam)│  OVP per cell, UVP,
                     B2  (Z strip, face A, wires under tape) ──► │  4S, model  │  overcurrent, short
                 ┌────┴────┐                                     │  unknown    │  (balancing unknown)
                 │ G2  5P  │                                     │             │
                 └────┬────┘                                     │             │
                     B1  (green wire, face B)  ───────────────►  │             │
                 ┌────┴────┐                                     │             │
                 │ G1  5P  │                                     │ B−      P−  │
                 └────┬────┘                                     └──┬───────┬──┘
                     B0 ────────────── thick wire ─────────────────┘       │
                                                                           └────── P−  (thick black) ─┬─ bullet ─► robot
                                                                                                      └─ thin black ─ XT30 ◄─ charger
         ? thin yellow wire ── purpose unknown (NTC / enable / tap)
```

What is verified and what is assumed:

| Statement | Status |
|---|---|
| 20 cells, 4 groups of 5, strip pattern = 4S5P | [photo] |
| Red lead on the row 4 strip, i.e. on an end group | [photo] |
| Red = B4 (pack +), black = P− through the BMS (low-side switching, common port for charge and discharge) | [assumed]: usual for small packs; charge and discharge go through the same leads (XT30 is spliced onto the main leads) |
| Which end group is + and which is − | [assumed] from the red lead; confirm with a meter (row 1 strip to row 4 strip should read the full pack voltage) |
| Green wire = B1, Z-strip wires = B2, white wire = B3 | [assumed] from position; the extra solder blobs may be the main B− or old taps |
| BMS position under the foam, its model and features | [assumed] |

## Why it stops at about 15.7 V

Facts so far [log]:
- The charger (XL4016, in dropout at ~17.1–17.4 V) and a lab supply (16.70 V CV, 1.00 A CC) both see the same thing: current flows briefly, then drops to **0 A** and stays at 0 A, while the pack rests at about **15.7 V** (3.93 V per cell on average).
- At 1 A it is not a charge overcurrent trip. The BMS stays off even after minutes at 16.7 V.
- Earlier signs: a hard power-off at rest at 15.43 V, a 0.4 V overnight drop with everything off.

The BMS cuts charge when **any one** group reaches its overvoltage limit (typically 4.25–4.30 V). If one group is at ~4.25 V while the pack shows 15.7 V, the other three average ~3.82 V: an imbalance of about 0.4 V.

Candidates, most likely first:

1. **Group imbalance.** One group (call it the high group) fills first. Usual causes: a cell or weld in that group is open, so the group has 4P instead of 5P and less capacity; or a cell with high self-discharge in one of the *other* groups pulled them down during the 3-year storage. A small passive-balancing BMS (if it balances at all, ~30–60 mA) cannot fix 0.4 V on a 14 Ah pack.
2. **Bad sense wire or tap weld.** If a thin sense wire is loose or broken, the BMS reads a wrong cell voltage and blocks charge although the cells are fine. Fits an intermittent fault (it charged to ~16.8 V once in November).
3. **BMS fault** (wrong reading, latched fault). Less likely; check after 1 and 2.
4. Ruled out by the 2026-12-08 tests: charger current limit, adapter/cable drop, charge overcurrent.

## Diagnosis now that the pack is open

Safety: the pack holds ~200 Wh. Use a meter with sharp probes, tape over the other strips, never bridge two strips, keep the black lead disconnected from the robot while working.

1. **Group voltages at rest** (DC V, pack disconnected): measure B0→B1, B1→B2, B2→B3, B3→B4 on the strips (not on the sense wires). They must add up to the pack voltage. Expected for a healthy pack: all within ~0.02 V.
2. Same four values **at the BMS sense pads** (or the thin wires at the BMS end). Any difference from step 1 = broken sense wire or weld.
3. Optional: connect the lab supply (16.70 V, 1 A) until it drops to 0 A, then measure the four groups at once. The one at ~4.25 V is the high group.
4. Photograph the BMS (both sides) for the model and its limits.

Fix if it is imbalance:
- Bring the low groups up one by one with the lab supply set to **4.15 V CV, 1 A CC**, clipped directly across that one group (B(n)→B(n+1)), until each reaches the high group's voltage. Or drain the high group with a ~10 Ω / 5 W resistor (~0.4 A) while watching the meter. Then charge the whole pack normally.
- Afterwards watch whether the same group drifts again within days. If yes, that group has a bad cell (high self-discharge or lost capacity) and the cell, or the pack, should be replaced. A capacity test per group can confirm it.
- Long term: a BMS with active balancing, or an external 4S balance lead (JST-XH 5 pin from B0..B4) so the groups can be checked with a cheap cell checker without opening the pack.

## Measurement 2026-12-11 evening (pack open, strips at rest)

- B0–B1 4.04 V, B1–B2 4.04 V, B2–B3 4.04 V, B3–B4 4.04 V. Sum 16.16 V (4.04 V per cell).
- All four groups are equal, so the group imbalance hypothesis above is **not supported**. Earlier pack reading was 15.7 V, so the pack has risen since.
- Each group is below 4.25 V, so the BMS overvoltage cut should not apply. If the BMS still blocks charge, suspect a sense wire or tap that reads wrong, a latched BMS fault, or the charge path inside the BMS.
- Next: measure B0..B4 at the BMS sense connector (not the strips). A difference from the strips points to a broken sense wire or weld. Then charge from the lab supply at 16.7 V / 1 A on the XT30 and watch the current.

## Photos (2026-12-11, wrap removed)

![Label](battery-label-2026-12-11.jpg)
![Cells, Samsung INR18650-29E](battery-cells-2026-12-11.jpg)
![Weld face A: row 1 strip, rows 2+3 Z strip, row 4 strip with the red lead](battery-side-weld-face-2026-12-11.jpg)
![Weld face B: strips rows 1+2 and rows 3+4, green and white sense wires](battery-bottom-weld-face-2026-12-11.jpg)
