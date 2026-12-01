# Joint sensing and control implementation

`quadrature.py` is a hardware-independent x4 output-encoder decoder. It accepts
timestamped A/B edges from two phase-offset optical interrupters on one joint,
counts both directions without using commanded motor direction, and requires
an explicit physically established reference before reporting joint position.
Invalid transitions and event ordering latch a fault and invalidate position.
It does not actuate motors, implement homing, or provide a ROS 2 hardware plugin.

Run its host checks from this directory:

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s tests -v
```

Four user-owned HiLetgo LM393/H2010 modules allow development of two output
encoder pairs, subject to optical phase, power/logic compatibility and capture
tests. The two sensors must be separated by a quarter optical pitch modulo a
whole pitch; arbitrary mounting does not create quadrature. Disks and brackets are modeled in the current Fusion assembly and print pack; physical fit and phase remain unverified. The current 96-slot disks yield 384 x4 counts/revolution, or 0.9375 degrees/count; that is resolution, not accuracy. Actual switching and phase must be measured on the printed parts.

An edge decoder cannot discover every lost event: an entire missed cycle can
return to the same phase. The eventual capture backend must report queue
overflow/disconnects and demonstrate bandwidth. `last_edge_ns` records motion;
it is not a sensor-health heartbeat and must not be used alone to declare a
stationary axis stale. Mechanical switch debounce and slow repeatable homing,
following-error supervision, calibrated limits, synchronized trajectories,
feedback age checks and coordinated stop/recovery remain integration work.
Do not treat a Python polling loop as a verified capture or pulse backend.

No motor operation or Pi deployment has been performed by these host tests.
Gravity-axis stopping must be designed explicitly; a sensor fault must not
simply remove all holding torque and let the arm drop.

## GY-291 ADXL345 acquisition

`adxl345.py` reads coherent three-axis samples from the ADXL345 stream FIFO.
`capture_adxl345.py` provides a finite, sensor-only commissioning capture; it
never commands a motor. Python **3.10 or newer** is required for this firmware
folder. On macOS the system Python 3.9 is too old for the existing decoder;
use the installed Homebrew Python for host checks.

The reader verifies chip ID and configuration, uses full-resolution ±4 g at
100 Hz, rejects a full/overflowed FIFO and latches acquisition faults until an
explicit reconfiguration. The CLI fails after 250 ms without new data and
puts successfully configured sensors into standby on exit. Measurements are
uncalibrated, nominal 256 counts/g. Output includes raw XYZ and m/s², plus the
host retrieval start/end timestamps. It does **not** label those timestamps as
physical sample times or claim that two sensors are synchronized.

After actual board supply/pull-up checks and wiring verification, the planned
Pi commissioning command is:

```sh
python3 capture_adxl345.py --bus 1 --addresses 0x53 0x1d --seconds 10
```

This requires `smbus2` on the Pi and an already configured I2C bus. It has not
been deployed or run on that host. Choose the actual bus number; the example
is not proof of that Pi's current configuration. There is no automatic package
installation, bus enablement or GPIO reconfiguration. Acquisition is for
vibration/settling evaluation, not safety-rated motion feedback or an encoder.

The chip uses CS high for I2C and SDO low/high for 0x53/0x1D. Two identical
addresses cannot coexist on one bus. Confirm the actual GY-291 board's supply
routing and pull-up voltage: the chip is a 3.3 V-class device and breakout
regulators/labels vary. Do not connect an assumed 5 V output to the Pi.

References: [ADXL345 data sheet, Rev. G](https://www.analog.com/media/en/technical-documentation/data-sheets/adxl345.pdf),
including I2C addresses, FIFO, register map and asynchronous data-read limits.
Polling and FIFO status checks are not a proof that every sample was retained
under Linux scheduling delays; physical capture tests must establish that.
