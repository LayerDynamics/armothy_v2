# Arm sensing and control requirements

## Accepted direction and current hardware

The target is a six-axis arm. Additional stepper drivers are deferred purchases;
the one confirmed A4988 channel permits individual motor commissioning only.
Design, simulation and unpowered assembly work continue without purchases.
The user requires a full 360-degree turn where practical, and position tracking
and coordination must be incorporated before the main joints are frozen for
printing. The current J1/J2 print pack models the output encoder disks, optical carriers, home features and internal cable route. Their physical operation and travel limits still require first-article checks.

Available sensing hardware: four HiLetgo LM393/H2010 optical interrupter modules
(user identification and photo IMG_7754), mechanical limit switches (count and
type not established), and GY-291 ADXL345 boards (model confirmed by the user; actual available count not separately counted).
The mixed parts photo IMG_7755 does not establish the identities of all boards.

## Roles and allocation

1. **J1 and J2 output tracking:** develop two optical channels per joint reading
   a positively retained output disk, downstream of the drive. A and B must be
   separated by one-quarter optical pitch modulo whole pitches. Provide phase
   adjustment and rigid removable brackets. Arbitrary sensor spacing is not
   quadrature. The decoder uses actual A/B transitions, not commanded direction.
2. **Reference and range:** use available switches with a repeatable bounded
   homing procedure and accessible actuation features. Incremental encoders
   require re-referencing after lost state. A limit switch is not continuous
   angle feedback. Bounded full-turn motion needs cable-twist limits and a
   defined neutral; it does not imply unlimited repeated rotation.
3. **ADXL sensing:** the working assembly now contains a rigid removable saddle
   and sourced GY-291 board on the upper arm, plus a second saddle and board on
   the stationary chassis. Both use captured M3 nuts and existing M4 attachment
   holes with longer screws. Use these data
   to evaluate acceleration profiles and resonances after physical assembly.
   Gravity-based tilt is a stationary/quasi-static cross-check only. It cannot
   observe base yaw, and dynamic acceleration corrupts tilt. The confirmed ADXL345 is an accelerometer rather than a gyroscope.
4. **Whole-arm coordination:** one time-stamped trajectory and verified timing
   backend must coordinate six independent motor channels. Measured joint state
   must remain distinct from commanded steps. Define acquisition timestamps,
   overflow/invalid-transition handling, stale-data detection, calibrated
   following-error thresholds and whole-chain stop/recovery behavior. A4988
   drivers do not close this feedback loop themselves. Gravity-axis fault
   response must not simply discard holding torque.

The hardware-independent x4 decoder is implemented in `Control/firmware/quadrature.py`.
Host tests do not establish GPIO acquisition bandwidth, homing repeatability,
physical angle accuracy, coordinated pulse generation or deployed ROS support.
An entire missed quadrature cycle can be invisible to transition validation;
capture overflow detection and physical motion tests remain necessary.

## First-article requirements

Check actual output-disk attachment, fixed sensor-carrier attachment, cable
clearances, reference-switch actuation and service access on the first prints.
Sensor disks and carriers must remain independently replaceable so sensor or
slot-count changes do not require a new bearing hub or arm shell. Preserve
the no-separate-inner-collar requirement and account for the central harness.
The ADXL mounts, output encoder disks, optical carriers and reference-switch interfaces are present in the current J1/J2 CAD and print pack. Actual board fit, phase spacing and switching waveform are unverified.

Select disk radius and slot count from the actual optical aperture, opaque
land/slot contrast, available sweep clearance and switching waveform. The current disks use 96 slots, giving 384 x4 counts/revolution or 0.9375 degrees/count in the ideal decoder. This is resolution, not an accuracy rating. Printed stiffness,
drive play, runout, backlash and calibration also affect tool accuracy.

## Hardware and electrical evidence still needed

The community STEP asset is saved under
`CAD/Shared_Hardware/H2010_LM393/`. See its source notes before using
its dimensions. The ADXL model is confirmed as GY-291/ADXL345. Its community STEP is under
`CAD/Shared_Hardware/GY291_ADXL345/`; it has a 16.5 mm hole pitch.
The removable adapters accommodate 15–17 mm to cover known board variants.
Exact user-board fit and the switch packages remain unverified.

`Control/firmware/adxl345.py` and `Control/firmware/capture_adxl345.py` implement explicit sensor-only
commissioning capture: full-resolution ±4 g, 100 Hz stream FIFO, two selectable
addresses, configuration readback, overflow/disconnect faults and timestamped
host retrieval windows. This has passed mocked-bus host tests, not Pi tests.
No joint position is inferred from these accelerometer readings. Samples from
the two boards are not hardware synchronized; FIFO output has no sensor
timestamps. Scale/offset calibration and physical capture-loss characterization
remain necessary before quantitative acceleration tuning.
Verify sensor supply and output voltage on the actual boards before connecting
to Pi GPIO. A 5 V-powered module can have a 5 V pull-up despite using an
open-collector comparator; a compatible chip does not establish compatible
board-level signaling. No sensor wiring or physical motor operation is
authorized by a successful host test.

References: [Analog Devices ADXL345](https://www.analog.com/en/products/adxl345.html),
[ADXL inclination limits, AN-1057](https://www.analog.com/en/resources/app-notes/an-1057.html),
[Allegro A4988](https://www.allegromicro.com/en/products/motor-drivers/brush-dc-motor-drivers/a4988),
and the sensor assets' source notes.
