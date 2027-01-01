# EVSE control pilot bench firmware

This Zephyr application exercises an isolated control pilot simulator. It has no
verified vehicle, mains or contactor control. Keep the simulator isolated from
vehicles and mains. The software requests a static high pilot at startup even
in monitor mode.

## Build and test

Run from the West workspace containing this repository. Tested with Zephyr
4.4.0, Zephyr SDK 1.0.1, Python 3.13 and West 1.5. Use separate build directories
to avoid carrying the transition setting across builds.

```sh
west build -b nrf52840dk/nrf52840 -d build/pilot-monitor ev-charger/app
west build -b nrf52840dk/nrf52840 -d build/pilot-bench ev-charger/app -- -DEXTRA_CONF_FILE=bench.conf
west build -b qemu_cortex_m3 -d build/pilot-test ev-charger/tests/pilot
west build -d build/pilot-test -t run
```

In the relocated workstation environment, the installed West launcher still
points at the old path and system Python is now 3.14. The following Bash
function uses the existing Python 3.13 packages without modifying the venv.
Define it before the commands above if needed.

```bash
run_pilot_west() {
    local py="$HOME/.local/opt/python3.13/bin/python3"
    PYTHONPATH="$PWD/.venv/lib/python3.13/site-packages" \
    ZEPHYR_BASE="$PWD/zephyr" \
    ZEPHYR_SDK_INSTALL_DIR="$HOME/.local/opt/zephyr-sdk-1.0.1" \
    "$py" -m west "$@"
}
```

Replace `west` with `run_pilot_west` and add
`-DPython3_EXECUTABLE="$HOME/.local/opt/python3.13/bin/python3"` after
`--` on each initial configure command.

The emulator runs the decoder and Zephyr SMF with synthetic samples and a
stub PWM driver. Look for PROJECT EXECUTION SUCCESSFUL, then exit QEMU with
Ctrl+A followed by X. No board is required.

The default monitor keeps the idle command at 100% and logs ADC bursts.
Only the nRF52840 bench configuration enables automatic transitions.
The nRF7002 DK is a compile check only. Its 1.8 V inputs are incompatible
with this divider.

## Bench record

The physical board has a repaired ground connection, R3 = 1 kΩ and R4 = 56 kΩ.
Calculations assume R5 = 100 kΩ and bias = 2944 mV. The production BOM and
KiCad sources differ from the physical assembly. Check the fitted values.
The first two voltage columns are multimeter readings with A0 disconnected.
The final column is a calculation assuming the same pilot levels after rework.

| Pilot | Measured CP (V) | Measured sense, R6 200 kΩ (V) | Predicted sense, R6 470 kΩ (V) |
| --- | ---: | ---: | ---: |
| A, no load | 11.870 | 3.404 | 2.596 |
| B, J8 | 8.900 | 2.945 | 2.385 |
| C, J8 and J7 | 5.751 | 2.462 | 2.161 |
| Negative | -11.390 | -0.170 | 0.945 |

The old divider exceeds both ADC rails. Its measured fit does not apply
after rework. The proposed model in cp_decode.c uses Kirchhoff's current law
with all voltages in mV and resistances in kΩ.

```text
CP = sense + (sense - bias) * 470/56 + sense * 470/100
```

Set CONFIG_CP_BIAS_MV to the measured R4 supply. A 10 mV bias error shifts
the estimated pilot by about 84 mV. Verify the transfer against new meter
readings before tuning any thresholds.

## Checks after R6 replacement

1. With power off, check R6 and the ground repair. Keep J4.4 disconnected
   from A0. Remove the temporary VDD pull-up on J4.3 before routing P0.04
   (A1) to J4.3. J4.2 is common ground. Keep J6 and J9 open.
2. Verify the divider over both polarities, all jumper states, startup and
   PWM edges with suitable test equipment. Keep A0 disconnected until the
   entire waveform stays between ground and measured DK VDD with margin.
   A multimeter alone cannot establish peak voltages. See the
   [nRF52840 SAADC limits](https://docs.nordicsemi.com/r/bundle/ps_nrf52840/page/saadc.html).
3. Once verified, power down before wiring J4.4 to P0.03 (A0, AIN1).
   Start with the monitor build. Compare pin_mv with the meter and model_mv
   with J2.1. Repeat for A, B and C. Capture raw ranges and actual bias.
   A static C can be measured but cannot establish READY in the decoder.
4. After validation, use the bench build to exercise A → B → C → B → A.
   The expected commands are 100%, 50%, 50%, 50%, 100% at a 1 ms period.
   Confirm actual duty and polarity separately. No charging current policy
   has been validated.

## Interpretation and limits

The requested burst is 400 samples at 50 µs intervals. DC uses the mean.
PWM uses separate plateau means and checks timing and the negative plateau
for the 50% bench waveform. Frequency is inferred from the requested sample
interval. A hardware timing measurement is still needed.

Provisional pilot windows are 11–13 V (A), 8–10 V (B), 5–7 V (C) and 2–4 V
(D). Only PWM can establish C or D. Invalid bursts, gaps between windows,
ADC errors and stale data can latch FAULT in the bench build. A jumper
change mid-burst may cause a fault. The fault action requests 0% PWM.
Check the logs and physical output, correct the cause, then restart the
bench test. These checks do not establish electrical safety or compliance.

## Failed pilot stop

FAULT requests 0% PWM. If the driver rejects the write, the previous
command may still be active. The state machine returns the driver error
and retries once per step until the driver accepts 0%. The application
also services a pending stop if initialization fails.

After any rejected stop, FAULT_CLEARED cannot resume output. A pending
stop blocks reinitialization. Once a retry succeeds, FAULT stays latched
until an explicit restart. Check the cause and verify the actual waveform
at J2 before restarting the bench test. The board has no independent
driver inhibit. Software cannot guarantee shutdown if writes keep failing
or the state machine stops running.
