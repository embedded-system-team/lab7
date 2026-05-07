# HW Lab7 CMSIS-DSP FIR Sensor Processing Report

## Goal

This project implements a CMSIS-DSP program on the STM32 B-L475E-IOT01A1 IoT Node board. The selected sensor signal is the LSM6DSL accelerometer Z-axis. The DSP algorithm is a 29-tap floating-point FIR low-pass filter.

## Known-Signal Test

Before processing real sensor data, the FIR implementation was tested with a known signal:

```text
x[n] = sin(2*pi*5*n/Fs) + 0.5*sin(2*pi*50*n/Fs)
Fs = 100 Hz
BLOCK_SIZE = 32
NUM_TAPS = 29
```

The test uses `arm_fir_init_f32()` and `arm_fir_f32()`. The input samples and filtered output samples are exposed in `testInput[]` and `testOutput[]`, and can also be sent as CSV over UART when `RUN_FIR_KNOWN_SIGNAL_TEST` is set to `1` in `Core/Src/main.c`.

## Real Sensor Processing

The real-time signal is accelerometer Z-axis data from the onboard LSM6DSL.

The LSM6DSL is configured through I2C2:

```text
I2C address: 0x6A
WHO_AM_I: 0x6A
Accelerometer mode: 100 Hz, +/-2g
Scale: 0.061 mg/LSB
```

The raw Z-axis value is converted to g:

```text
raw_z = raw_adc * 0.061 / 1000
```

## CMSIS-RTOS2 Architecture

The optional three-task architecture is implemented with CMSIS-RTOS2:

```text
SensorTimer -> SensorTask -> sensorQueue -> DSPTask -> dspQueue -> CommTask
```

Task responsibilities:

```text
SensorTask:
  Highest priority.
  Triggered every 10 ms by a CMSIS-RTOS2 periodic timer.
  Reads LSM6DSL accelerometer Z-axis.

DSPTask:
  Receives raw samples from sensorQueue.
  Applies a 29-tap FIR low-pass filter using CMSIS-DSP.

CommTask:
  Receives raw and filtered samples from dspQueue.
  Sends CSV data to the PC through UART1/ST-LINK VCP.
```

UART output format:

```text
timestamp,raw_z,filtered_z
```

Example output:

```text
125,1.027606,0.001096
216,1.027484,0.953991
236,1.026935,1.086582
```

## Visualization

The PC-side visualization tool is provided in:

```text
tools/plot_uart_csv.py
```

Install dependencies:

```text
python3 -m pip install -r tools/requirements.txt
```

Run live plotting from UART:

```text
python3 tools/plot_uart_csv.py --port /dev/ttyACM0
```

On Windows, replace the port with the ST-LINK virtual COM port, for example:

```text
python3 tools/plot_uart_csv.py --port COM5
```

The graph shows two curves:

```text
raw_z: accelerometer Z-axis before filtering
filtered_z: accelerometer Z-axis after FIR filtering
```

The received data can also be saved:

```text
python3 tools/plot_uart_csv.py --port /dev/ttyACM0 --save lab7_capture.csv
```

## Notes

UART is used as the communication channel to the PC. The task structure keeps communication isolated inside `CommTask`, so the output backend can later be replaced with WiFi or BLE without changing the sensor and DSP tasks.

Diagnostic logs are controlled by compile-time switches:

```text
ENABLE_BOOT_LOG
ENABLE_RTOS_DIAGNOSTIC_LOG
RUN_FIR_KNOWN_SIGNAL_TEST
```

For clean CSV output, these are set to `0` by default.
