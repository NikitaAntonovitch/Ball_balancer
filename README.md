# Ball_balancer — self-centering ping-pong ball platform (Arduino Uno)

A ping-pong ball rolls along a tilted track. A servo under the platform tilts it,
and a hand-written PID loop drives the ball to the center mark and holds it there.
Everything lives in one small, readable sketch (`ball_balancer.ino`, ~250 lines) —
no PID libraries, just the Arduino Servo library.

## Features

- Hand-written PID: integral clamp + saturation guard (anti-windup), low-pass
  filtered derivative, slew-limited servo output (platform never jumps)
- Built-in sensor calibration over Serial Monitor: type a few distances,
  least-squares fit of `adc = A/d + B`, paste two lines back into the code
- Lost-ball handling: keeps output briefly, then levels the platform
- Live tuning without re-upload: gains, direction flip, go/stop over serial

## Hardware

| part | pin |
|------|-----|
| Sharp IR distance sensor (analog out) | A0 |
| hobby servo (platform tilt) | D9 |
| status LED | D13 (built-in) |

Powered over USB. Track measured range: 8–48 cm sensor-to-ball.

## Serial usage (9600 baud, line ending: Newline)

- `m` — switch CAL / RUN mode
- CAL mode: type a distance in cm + Enter = record a calibration point,
  `r` = compute A/B (prints two lines to paste into the code), `c` = clear points
- RUN mode: `p2` `i0.01` `d8` = set gains, `f` = flip servo direction,
  `g` = go / stop, `m` = back to calibration

## How it works

- `readDistance()` — 8-sample averaged ADC, `d = A/(adc - B)`, guarded to [D_MIN, D_MAX]
- `pidStep()` — P + clamped I (only near the center and only when output is not
  saturating) + low-pass filtered D; fixed 40 ms period absorbed into the gains
- `slewTo()` — rate-limits the servo to SERVO_STEP degrees per loop
- `loop()` — non-blocking millis() scheduler: control tick, status print, LED heartbeat

## Status line

`adc=… d=…cm err=… u=… run=…` every 250 ms — `err` is distance-to-center in cm
(negative = ball left of center), `u` is the PID output in degrees.

## Verified

- Compiles clean for Arduino Uno: 9,358 B flash (29%), 405 B RAM (19%)
- Bench: ball returns to center from either end and holds, `err` converges to ~0
- Calibration flow exercised on the real track (8/30/48 cm reference points)
