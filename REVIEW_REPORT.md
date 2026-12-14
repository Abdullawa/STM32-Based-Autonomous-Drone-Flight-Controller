# Flight controller code review — what was fixed, what is suggested

Branch: `review-fixes` (baseline checkpoint = `main` at `b4b336e`).
Scope: your own code in `flight_C/Core/{Inc,Src}`, `telemetrybase`, `grapher.py`, plus `simulation.py` for comparison. HAL drivers, build output and KiCad files were not reviewed.

Nothing here has been flashed or flown. The firmware was compile-checked with the ARM GCC bundled in STM32CubeIDE (no errors; the only two warnings were already in your code). Everything below that touches flight behaviour needs a **props-off bench check** first.

Decisions you gave me, which I kept: stick input and arming stay disabled (no buttons yet); `sketch_may30a` is a retired fallback and was not touched; ESCs are generic.

---

## Part 1 — Fixes applied (one commit each)

| # | Commit | Problem | What I changed | Behaviour when healthy |
|---|---|---|---|---|
| 1 | `5f69d0f` | `Receiver_Process()` looped until the radio said "FIFO empty". If the radio was unpowered or a wire was loose, MISO reads 0 and the check never passes. The main loop hung and the motors held their last command. `Watchdog_Refresh()` is a no-op, so nothing reset it. | `receiver.c`: the drain loop is capped at 4 reads (the nRF FIFO holds 3). A status of `0xFF` is treated as a bus fault and stops the loop. | Same. |
| 2 | `f0c6522` | Motors were never cut. On link loss, `main.c` zeroed throttle, but the mixer still added the pitch/roll/yaw outputs, so a tilted drone kept spinning motors. Radio throttle was an unvalidated `int16`. | `PID_Controller.c`: if throttle is below `MOTOR_OFF_THROTTLE` (10 of 1000, defined in `motor_control.h`), all four motors are commanded to minimum. The PIDs keep running so their state stays continuous. `main.c` clamps radio throttle to 0..1000. | Motors are now off at zero stick and on link loss. Set `MOTOR_OFF_THROTTLE` to `0.0f` to restore the old behaviour. |
| 3 | `1237312` | An I2C failure blocked the loop for up to 100 ms, then returned all zeros, which the filters read as "free fall, no rotation". Radio SPI calls had 2-second timeouts. | `IMU.c`: timeout 100 ms to 5 ms, and a failed read replays the last good sample. `nrf24l01p.c/.h`: all 13 SPI timeouts 2000 ms to 5 ms through `NRF24L01P_SPI_TIMEOUT_MS`. | Same. A healthy read takes about 1.6 ms. |
| 4 | `416cce3` | The telemetry struct was 30 bytes but the radio payload is 28, so the top 2 bytes of `dt_us` never went out and the base printed garbage for DT. Values beyond ±327.67 overflowed the `int16` casts (undefined behaviour). | `telemetry.c` and `telemetrybase.ino`: `dt_us` is `uint16_t` (saturating at 65535 µs), so the struct is exactly 28 bytes. A `_Static_assert` fails the build if the size ever drifts. Scaled values saturate through `scale100_sat()`. | The wire format changed on both ends, so **flash the drone and the base together**. |
| 5 | `a547d80` | `grapher.py`: an unplugged port killed the animation callback, the read loop was unbounded, and the "Yaw" trace was actually yaw rate. | Port errors are caught, the read loop is bounded, and the comment says it is a rate. | Same. |

### Review findings I checked and downgraded
- **"Radio register settings unverified":** closed. Channel 100, 2 Mbps, CRC16, auto-ack off and address `E7E7E7E7E7` match on the drone, remote and base.
- **`rc_manager.c` kill latch and 200 ms timeout:** this is dead code, since `main.c` never calls it. The live failsafe is the 100 ms check in `main.c`.
- **Unclamped throttle:** the mixer already clamped it, so the `main.c` clamp is only defence in depth.

---

## Part 2 — Suggested changes, not applied (they need your bench)

These affect tuning or hardware, so I would not make them blind. **Do them in this order.** Raising gains before cutting the delay will make the quad oscillate.

1. **Faster ESC frame (biggest cause of the poor tuning).** The PWM frame is 50 Hz (`tim.c`: `Prescaler = 83`, `Period = 19999`), so the ESCs get a new command only every 20 ms while the loop runs at about 630 Hz.
   - Change: `htim2.Init.Period = 2499` gives 400 Hz. Pulse widths stay 1000–2000 µs. Change it in `flight_C.ioc` as well, or CubeMX will regenerate the old value.
   - Most generic ESCs accept 400 Hz, but "generic" is not a guarantee. Test one motor on the bench: if it twitches, stutters or won't arm, go back to 50 Hz, or try 200 Hz (`Period = 4999`).
2. **Loosen the gyro filter.** `IMU.c` applies a per-sample EMA with `GYRO_LPF_B = 0.15` (about 16 Hz) on top of the MPU's 44 Hz hardware filter. Try `0.5`, or remove it. Keep the hardware filter.
3. **I2C to 400 kHz.** `i2c.c`: `ClockSpeed = 400000` (and in the `.ioc`). The MPU6050 supports it, and it cuts the sensor read from about 1.6 ms to about 0.4 ms, so the loop gets considerably faster. Check your pull-up resistors and wire length first.
4. **Then raise the rate gains.** Firmware rate P is 0.08 with no I (`PID_Controller.c`). The simulation uses P of 0.625 and I of 2.1. **Do not copy the simulation values.** Its plant model is unvalidated and its loop differs from the firmware's. Step up from about 0.2 with small increments, and add rate I last.
5. **Re-enable the stick scaling and the 4× setpoint reduction when you are ready.** Your commit `290e717` had `((controller.pitch / 1000.0f) * 30.0f) / 4.0f`. `git show 290e717 -- flight_C` shows it.
6. **Link-loss timeout.** While sending telemetry, the radio can't hear the remote for about 12 ms in every 50 ms. The 100 ms failsafe in `main.c` can therefore trip on a few missed packets, which now also cuts the motors. Raise it to 250 ms or lower the telemetry rate, especially before you re-enable stick input.
7. **Angle loop `dt`.** The outer loop runs every 11th pass but is given the single-pass `dt`. This is harmless while its I and D terms are zero, and wrong as soon as you enable either.
8. **Mixer saturation.** Each motor is clamped separately, so roll/pitch/yaw balance is lost at the limits. Shift the whole set down instead, and add an idle floor if your ESCs need one.

## Part 3 — Risks to know about

- **ESC calibration runs on every boot** (`Motor_PWM_Init()`: 1000 µs, then 2000 µs for 100 ms, then 1000 µs). On ESCs that are already calibrated, that is a full-throttle burst at power-up. I left it as it is. **Keep props off at power-up.** If you ever enable the watchdog (`IWDG`), a reset would repeat this burst, so make the calibration skippable first.
- **Arming is still bypassed**, as you wanted. The motor-off gate above is the only protection until the buttons exist.
- **Radio IRQ:** the pin is set to a rising edge but the nRF IRQ is active-low, and no interrupt is enabled. Polling does the real work, so nothing breaks.
- **Dead code:** `ADRC_Controller.c/.h`, `rc_manager.c/.h`.
- **ESP32 bridge:** it runs at 460800 baud and forwards raw bytes. `grapher.py` expects 115200 text from the base, so the bridge won't work with it.

## Part 4 — Bench checklist (props off)

1. Power up and confirm the motors are silent at zero stick and when the remote is off.
2. Raise throttle and confirm every motor responds equally.
3. Tilt the frame nose-down and check the front motors speed up. Repeat for roll left and right, and for yaw with the correct spin directions. The pitch angle is negated and the roll angle is not, which only works if the mixer signs match. The code alone can't prove that.
4. Switch the remote off mid-throttle and confirm the motors stop within about 100 ms.
5. Check the telemetry on the base: DT should be a believable number, no longer garbage.

---

## Part 5 — Code cleanup (no behaviour change, compile-checked only)

- Removed three debug-print functions that were never called and did nothing (their UART send was already commented out): `IMU_PrintTelemetry`, `Motor_PrintTelemetry`, `RC_PrintTelemetry`, with their prototypes. This also removes the three "unused variable `len`" warnings.
- `nrf24l01p`: the 5-byte radio address `E7E7E7E7E7` was typed out in three places. It is now defined once as `NRF24L01P_ADDRESS` in `nrf24l01p.h`. The ten remaining 100 ms SPI timeouts now use `NRF24L01P_SPI_TIMEOUT_MS`, and an `enum` mix-up (`SET` for `GPIO_PIN_SET`) is fixed.
- `IMU.c`: replaced a 40-line "summary of changes" comment (git history already holds that) with a 5-line description of the current filter chain.
- `main.c`: removed a no-op self-assignment. `PID_Controller.c`: two comments claimed "10-sample cycle / ~10 Hz" while the code runs the outer loop every 11th pass (about 57 Hz). The comments now match the code.
- Result: all hand-written sources compile with **zero warnings** under `-Wall -Wextra`.

Deliberately left in place, since they may be work in progress: `ADRC_Controller.c/.h` and `rc_manager.c/.h` (never called), and the unused radio IRQ plumbing.
