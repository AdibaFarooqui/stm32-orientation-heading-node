# STM32 Orientation and Heading Sensor Node

A FreeRTOS-based orientation and heading sensor node developed on the STM32 NUCLEO-G474RE as a final-year BEng Computer Science project at Anglia Ruskin University.

The firmware combines accelerometer, gyroscope and magnetometer measurements using BasicVQF, with magnetometer calibration and stationary startup gyroscope-bias correction. MATLAB tools support recording, live visualisation and calibration.

## Features

- Interrupt-driven acquisition with timestamped measurements
- Asynchronous I²C communication
- Embedded C implementation of BasicVQF
- Sensor calibration and startup gyroscope-bias correction
- Magnetic heading and configurable declination compensation
- UART telemetry and system diagnostics
- MATLAB recorder, orientation viewer and calibration script
- Host tests for numerical and software behaviour

## Repository Contents

| Folder | Contents |
|---|---|
| `STM32_Orientation_Heading_Node/` | STM32CubeIDE firmware project |
| `matlab/` | Recording, visualisation and magnetometer calibration tools |
| `tests/` | Host tests, mocks, reference implementation and test runner |

Keep this folder structure intact.

## Hardware and Software

- **MCU:** STM32 NUCLEO-G474RE
- **Sensors:** X-NUCLEO-IKS01A1 with LSM6DS0 accelerometer/gyroscope and LIS3MDL magnetometer
- **Firmware:** Embedded C, STM32 HAL and FreeRTOS V10.3.1 using CMSIS-RTOS2
- **Development:** STM32CubeIDE 2.0.0
- **MATLAB:** R2023a Update 8; calibration requires `magcal` from Sensor Fusion and Tracking Toolbox
- **Host tests:** POSIX shell with `cc` and `c++` compilers

| Signal | MCU Pins |
|---|---|
| I²C clock / data | PB8 / PB9 |
| Inertial data-ready | PB5 |
| Magnetometer data-ready | PC0 |
| USART2 TX / RX | PA2 / PA3, through ST-LINK virtual COM |

With power disconnected, mount the X-NUCLEO-IKS01A1 onto the NUCLEO-G474RE, aligning and fully seating the stacking headers. With the standard board configuration, these headers provide the listed connections; no separate jumper wires are required.

## Build and Run

1. Download or clone the repository.
2. Import `STM32_Orientation_Heading_Node` into STM32CubeIDE as an existing project.
3. Build the project, connect the board through ST-LINK, and flash/run the firmware.
4. Keep the board stationary during startup gyroscope-bias collection.
5. Use the MATLAB tools below, or open a serial terminal at **460800 baud, 8-N-1, no flow control**.

**Build the supplied source without regenerating code from the `.ioc` file.**

## Firmware Organisation

The following files are in `STM32_Orientation_Heading_Node/Core/Src/`:

| File | Purpose |
|---|---|
| `sensor_app.c` | Acquisition, processing and logging task implementations |
| `app_freertos.c` | Task creation, priorities and stack sizes |
| `i2c_async.c` | Asynchronous I²C service |
| `orientation.c` | Estimator lifecycle and output validity |
| `basic_vqf.c` | BasicVQF implementation |
| `calibration.c` | Sensor correction parameters and functions |

## MATLAB Tools

Open the folder containing the supplied MATLAB scripts, or add it to the MATLAB search path. Then list the available serial ports:

```matlab
serialportlist("available")
```

Replace `COM5` in the examples with the board's port name. On macOS, this usually starts with `/dev/cu.usbmodem`. If several ports are listed, compare the list with the board disconnected and connected.

Close any serial terminal before starting the recorder or viewer.

### Record Data

Record for 60 seconds:

```matlab
[I, S, F, B] = record_compass_test("COM5", 60);
```

The recorder creates `recordings/compass_<timestamp>/` beneath MATLAB's current working folder. It saves the raw serial log, parsed CSV files and `recording.mat`. Normal recording does not require a reset; to capture startup behaviour, start the recorder before resetting the board.

The returned tables contain sensor events (`I`), system diagnostics (`S`), orientation (`F`) and I²C diagnostics (`B`). Runtime `U` records remain in the raw log but are not parsed separately.

### View Orientation

```matlab
live_compass_view("COM5")
```

The viewer displays the orientation calculated by the MCU. Close the figure to stop.

**Run the recorder and viewer separately:** only one application can use the serial port at a time. The viewer does not record data. Neither tool requires saved workspace variables or external model files.

### Calculate Magnetometer Calibration

1. Record the assembled device while rotating it through varied orientations, including tilted and inverted poses, away from changing magnetic interference.
2. Run:
   ```matlab
   calculate_mag_calibration
   ```
3. Select `irq_events.csv` from that recording.
4. Copy `b_new` into `mag_offset_counts` and `A_new` into `mag_correction` in the firmware's `Core/Src/calibration.c`.
5. Rebuild, flash and assess the correction using a separate recording.

Preserve the displayed axis and matrix-row order. **Do not transpose `A_new`:** the firmware applies `(raw - b) * A`.

The script prints coefficients but does not save them or edit the firmware automatically. The supplied coefficients belong to the evaluated assembly; another sensor or installation may need recalibration.

Declination is configured separately in `Core/Inc/heading_reference.h` within the firmware project.

## Attribution

BasicVQF is based on Daniel Laidig's [VQF implementation](https://github.com/dlaidig/vqf), licensed under MIT. Retain the source copyright notices and `tests/reference/LICENSE-MIT.txt`.

FreeRTOS, CMSIS and STM32 components retain their supplied licence terms.

Laidig, D. and Seel, T. (2023). VQF: Highly accurate IMU orientation estimation with bias estimation and magnetic disturbance rejection. *Information Fusion*, 91, 187–204.  
https://doi.org/10.1016/j.inffus.2022.10.014
