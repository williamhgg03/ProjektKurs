# SegwayCode: motor deadband test

This branch (`motor-deadband-test`) strips the Segway firmware down to the TB6612 motor driver and
WiFi, to measure `MOTOR_DEADBAND` (the smallest PWM duty that makes the wheels turn) from the web
page. The balancing firmware is on the `Segway` branch.

The firmware long-polls `GET /device/motors` on the server and puts the requested duty on the
motors without deadband compensation. Pins, PWM frequency (20 kHz) and the invert flags are the
same as on `Segway`. A failed poll (WiFi down, server gone, 2 s timeout) stops the motors.

## Use

1. Run the server from this branch (`server/`, e.g. `PORT=8080 cargo run`): it has the `/deadband` page.
2. Set `SERVER_URL` in `wifi.env`, then `cargo run --release` here to flash.
3. Wheels in the air, on the battery you drive with. Open `/deadband`, pick a motor and direction:
   - **Ramp up**: press *Turning!* (or Space) when the wheel starts: the breakaway duty.
   - **Ramp down**: press *Stopped!* (or Space) when it stops: the duty that keeps it turning.
4. Put the ramp-up value into `MOTOR_DEADBAND` in `src/config.rs` on the `Segway` branch.

The page stops the motors if it doesn't repeat its command for 1 s (closed tab, lost phone connection).
Results are kept in the browser (localStorage) and can be copied as CSV.
