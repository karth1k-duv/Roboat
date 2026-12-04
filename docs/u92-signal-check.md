# U92 receiver signal check

This page covers the offline trace analyzer and a supervised bench check with only the signal side connected.

**Update 2026-12-03:** the Uno sketch now drives the U92 ESCs on D10 (U92-1, left) and D11 (U92-2, right) with Servo pulses at 1500 µs ±400 µs, and Pilot commands them (see [HANDOFF_STATUS.md](../HANDOFF_STATUS.md)). The pin table and wiring status below describe the earlier stock sketch. A receiver trace is still the way to measure the ESCs' real neutral and signal-loss behavior. Until that is done, 1500 µs is the usual bidirectional-ESC convention, not a measured value.

## Wiring status

| Item | Status |
| --- | --- |
| ApisQueen ESC signal leads on Uno D10 and D11 | Reported by the operator on 2026-12-02. Not inspected. |
| Which ESC (port or starboard) is on which pin | Unknown |
| ESC model, configured mode, protocol, neutral, arming, and signal-loss response | Unknown. Do not take values from this page, the simulator, or the stock servo settings. |
| ESC red (BEC) lead isolated from the Uno 5 V rail | Not verified. Required before any ESC lead touches the Uno. |
| Signal and ground pairing of each lead, checked with a meter | Not verified. Required. |
| Receiver supply voltage and signal level | Unknown. Take them from the receiver's own documentation, then measure them. |

## What the stock Uno sketch does on each pin

Sources: [`BoatController.ino`](../BoatController/BoatController.ino), Arduino [Servo](https://github.com/arduino-libraries/Servo/tree/master/src) `Servo.h`, `avr/Servo.cpp`, and `avr/ServoTimers.h`, and the Arduino AVR core [`pins_arduino.h` (standard)](https://github.com/arduino/ArduinoCore-avr/blob/master/variants/standard/pins_arduino.h), [`wiring.c`](https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring.c), [`wiring_analog.c`](https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_analog.c), and [`wiring_digital.c`](https://github.com/arduino/ArduinoCore-avr/blob/master/cores/arduino/wiring_digital.c). Nothing on this page was measured on the board.

| Pin | Stock sketch use | Hardware timer (core mapping) |
| --- | --- | --- |
| D5 | Left MD30C PWM, `analogWrite` duty 0–255, or `digitalWrite LOW` when stopped | Timer0 B, fast PWM |
| D6 | Right MD30C PWM, same as D5 | Timer0 A, fast PWM |
| D7 | Left MD30C DIR, `digitalWrite` | None used |
| D8 | Right MD30C DIR, `digitalWrite` | None used |
| D9 | DS3218MG servo, `Servo.writeMicroseconds` 1700 µs (B, rest) or 1400 µs (A) | Timer1 A pin. The Servo library uses Timer1 interrupts on the Uno. |
| D10 | **Not referenced.** The sketch never sets its mode, so it remains an input. | Timer1 B, also SPI SS |
| D11 | **Not referenced.** The sketch never sets its mode, so it remains an input. | Timer2 A, also SPI MOSI and the ICSP header MOSI |

The pins start as inputs because of the ATmega328P reset default. That default comes from the datasheet and was not checked on this board. Bootloader behavior on D10 and D11 is also unverified. An unconnected input floats, so an analyzer on D10 or D11 may record noise. Treat those edges as noise, not as commands.

### Servo pulses compared with `analogWrite`

- **Servo (`writeMicroseconds`).** The pulse width carries the command. `avr/Servo.cpp` sets the pin HIGH with `digitalWrite` and sets it LOW from the Timer1 compare interrupt. Each pulse repeats once per `REFRESH_INTERVAL` frame of 20000 µs, which is about 50 Hz. The library allows pulse widths from `MIN_PULSE_WIDTH` 544 to `MAX_PULSE_WIDTH` 2400 µs, and `attach()` sets the pin to OUTPUT. Servo can drive any digital pin. These are the library's limits, not settings for the ESC.
- **`analogWrite`.** The duty cycle carries the command, at a fixed hardware frequency. `wiring.c` sets prescaler 64 for Timer0 in fast PWM and for Timer1 and Timer2 in 8-bit phase-correct PWM. On a 16 MHz Uno, those settings give about 976.6 Hz on D5 and D6 and about 490.2 Hz on D9, D10, D3, and D11. These frequencies are calculated, not measured. At 490 Hz, the period is about 2.04 ms, so `analogWrite` repeats roughly ten times faster than a servo frame. Its high time also depends on the 0–255 duty value. Do not send it to an ESC: whether the ESC accepts it is unknown, and this check does not test it.
- **D10 and Timer1.** `Servo.h` states: "analogWrite of PWM on pins associated with the timer are disabled when the first servo is attached." The stock sketch attaches the D9 servo in `setup()`, so `analogWrite` on D10 is not a usable PWM path. A Servo object could share Timer1 on D10, but that would require new firmware, which is out of scope.
- **D11 and Timer2.** The Servo library on the Uno does not use Timer2. If D11 used `analogWrite`, it would produce about 490 Hz duty-cycle PWM, not servo-style pulses.

## What the D10 and D11 wiring can show

**What it can show.** These checks require the ESCs to be disconnected:
- With the stock sketch running, an analyzer on D10 and D11 shows no driven pulses. A flat or noisy line is expected.
- A meter can check continuity from each Uno header pin to its lead connector and confirm a shared ground.

**What it cannot show:**
- Which ESC or side is on each pin, and the ESC's model, protocol, neutral, arming, or failsafe behavior.
- Anything about the ApisQueen receiver's output. Trace the receiver directly, as described below.
- Whether future firmware driving D10 or D11 would work with the ESC.

## Supervised signal-only bench

Use one supervisor and one operator. Keep the ESCs, motors, and propulsion battery disconnected throughout.

1. **Before connecting anything.** Photograph the receiver label and channel markings. Confirm that each ESC is unplugged from both the receiver and the Uno. Power the receiver as its own documentation specifies. Measure the receiver signal-high voltage with a meter or scope, and confirm that it is within the analyzer's input rating before connecting the analyzer.
2. **Connect the analyzer.** Connect analyzer ground to receiver ground. Connect channel 0 and channel 1 to the receiver channels you are tracing, and write down which receiver channel each analyzer channel is on.
3. **Capture.** Turn the transmitter on with its controls at rest and record for a few seconds. Move one control through its range, then return it to rest. Switch the transmitter off and place an analyzer marker at that moment. Keep recording for long enough to see what follows. The supervisor records how long that was.
4. **Export.** Export the digital channels to CSV with a time column. Use a separate run folder for each capture.
5. **Analyze.**

   ```powershell
   $revision = git rev-parse --short HEAD
   python -m roboat.propulsion.receiver_trace analyze runs/u92-rx-01/trace.csv --run-id u92-rx-01 --revision $revision --tx-off-at MARKER_SECONDS --label "Channel 0=receiver CH? (record), side unverified" --output runs/u92-rx-01/trace.jsonl
   ```

   If the export uses another time unit, add `--time-unit ms` or `--time-unit us`. Use `--time-column` and `--channel` when the column names differ from the defaults. Add `--expect-width-us MIN MAX` or `--expect-period-us MIN MAX` only when you have measured or documented values. The report labels these ranges as operator values.

The analyzer has been tested only on CSV files written by hand and by the synthesizer. Confirm that the first real export parses correctly before relying on it.

## Report fields

Each channel produces one JSON Lines record (`kind` `receiver_signal_trace`), using the shared [record format](../roboat/core/records.py).

| Field | Meaning |
| --- | --- |
| `evidence`, `hardware_evidence` | `synthetic` and `false` when the CSV carries the SYNTHETIC marker. Otherwise `supplied_trace` and `true`. Provenance still depends on the bench notes. |
| `polarity` | `active_high` or `active_low`, inferred from the level the line holds most. `unknown` for a constant line. |
| `observation` | `pulses`, `constant_low`, `constant_high`, or `edges_without_complete_pulse`. |
| `pulse_width_us`, `period_us`, `frequency_hz` | Count, min, median, and max of complete pulses. These are measured from the file, not compared with any default. |
| `smallest_row_interval_us` | The smallest time step between rows. Timing is no more precise than this step. |
| `transmitter_off` | Pulse statistics before and after the operator marker, `pulses_continued` or `no_pulses_after_marker`, median width change, final level, and observed duration. Whether a change means hold, failsafe, or something else is a judgment for the person reviewing the trace. |
| `expected_*_check` | `not_evaluated` unless operator ranges were given. |
| `side_identity` | Always `unverified`. |

## Rehearse with a synthetic trace

These timing values are deliberately arbitrary. They exercise the parser and are not receiver or ESC settings. The file carries a SYNTHETIC marker, so its report is not hardware evidence.

```powershell
python -m roboat.propulsion.receiver_trace synthesize u92-synthetic.csv --width-us 1234 --period-us 15000 --duration-s 2 --stop-at-s 1
python -m roboat.propulsion.receiver_trace analyze u92-synthetic.csv --run-id u92-synthetic --revision rehearsal --tx-off-at 1 --output u92-synthetic.jsonl
```

## Pending checks

- Inspect the D10 and D11 leads, then verify BEC isolation and signal and ground pairing with a meter.
- Capture and analyze a real receiver trace, including behavior after transmitter loss, and record the run ID in the [handoff](development-handoff.md).
- Identify the ESC model, mode, protocol, neutral, and signal-loss response from documentation or a separate supervised bench check.
- Map each lead to the port or starboard ESC.
