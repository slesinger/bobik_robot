# Open Questions

This is the single list of what is still unknown. The questions are grouped by topic and asked one topic at a time, when that topic is being worked on. When something is answered, it is removed here and written into the relevant document.

## Caster mechanics (parked until the robot is switched on)

- Steering speed: the motor pulley was counted as 15T (maybe 16T), but the remembered 3 s per caster revolution fits 30T or a 4× gearbox better. Recount, or measure the turn rate. See [hardware/mechanical.md](hardware/mechanical.md#steering).
- Drive/steering motor exact model and gearbox ratio: no label. Only estimates exist (drive ≈ 60 rpm, steering ≈ 120 rpm). Verify on the bench later.

## Bench (when the robot is first switched on)

- Battery: real capacity after the charge-stop fault is fixed (see the Battery pack section).
- Charge path: adapter → manual switch → Arduino relay → battery, with no charge controller. The BMS is expected to limit current and voltage. Verify on the first full charge: measure the charge current, the voltage at which the charge stops, and how the BMS behaves at full. Also find out what the blue and red LEDs on the power module mean.
- What the "DC Amper converter 300 W" in the charging path is. The schema text could not be found by search; check the drawio.

## Battery pack (active, pack opened 2026-12-11)

See [hardware/battery-pack.md](hardware/battery-pack.md#diagnosis-now-that-the-pack-is-open).
- ~~Voltages of the four series groups~~ answered 2026-12-11: 4.04 V each (see battery-pack.md). Next: the same four at the BMS sense connector.
- The same four voltages at the BMS sense wires (a difference = broken sense wire or weld).
- BMS model and limits (photo of the board under the black foam), and whether it balances.
- Purpose of the thin yellow wire.
- Confirm polarity: red lead on the row 4 strip = pack +, black = BMS P−.

## Repositories

- `bobik_interfaces` has no `HumanQuery.srv`, although `bobik_robot` and `bobik_web` both use it. Was it never committed, or is it defined somewhere else?
