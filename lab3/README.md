# Lab 3 — Trajectory Estimation Using an IMU

Robotics, MEEC, IST · Group 18 · Francisco Mariquitos and Raquel Barroso.

Inclination, attitude and trajectory estimation using a Grove ICM20600 IMU and an Arduino Uno. The code covers Tasks 1–6 of the final report. The original recordings in `data/raw/` and the cube experiments in `data/new/` use session-specific calibrations. The CSV files contain timestamps in µs, specific force in mg and angular velocity in °/s.

## Calibration and experimental trials

| Checking alignment with a digital spirit level | Moving the cube with the IMU |
| :---: | :---: |
| <img src="media/cube_phone_level.gif" width="260" alt="Phone placed on the calibration cube to check alignment"> | <img src="media/cube_motion.gif" width="260" alt="Moving the cube with the IMU connected to the Arduino"> |

## Project structure

```mermaid
flowchart TD
    A[Arduino / CSV] --> B[Calibration and SI conversion]
    B --> C[Inclinometer and 2 Hz Butterworth]
    B --> D[Direct gyroscope integration]
    B --> E[CI and ESKF6]
    E --> F[Gestures and acceleration in the local frame]
    F --> G[Methods A, B and C]
    B --> H[Calibration validation and Welch PSD]
```

| Path | Purpose |
| --- | --- |
| `arduino/` | Acquisition firmware operating at approximately 100 Hz |
| `src/imu.py` | CSV loading, calibration, units and timestamps |
| `src/attitude.py` | Inclinometer, Butterworth filters, gyroscope integration, CI and ESKF6 |
| `src/trajectory.py` | Local-frame acceleration, integration and velocity correction |
| `src/acquire.py` | Serial acquisition and CSV recording |
| `src/calibrate.py` | Original calibration and verification |
| `src/tasks.py` | Individual CSV analysis and presentation of results |
| `validation/` | Reproduction of the experimental evaluations |

The scientific routines in `imu.py`, `attitude.py` and `trajectory.py` are reused throughout the project and its validation modules. The `acquire.py`, `calibrate.py` and `tasks.py` modules handle user interaction and files.

## Installation and reproduction

On Linux or WSL, from the Lab 3 directory:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -r requirements.txt
export OPENBLAS_NUM_THREADS=1
export MPLBACKEND=Agg
```

The main entry point is `lab.py`. To reproduce the report results:

```bash
python lab.py calibrate --verify
python lab.py evaluate core cube
python lab.py evaluate core spectral
python lab.py evaluate core final
```

Calibration verification compares the computed parameters with the original JSON file. The cube study recomputes the cube-session calibration and validation metrics. The spectral study uses all 41 physical recordings. The final evaluation reproduces the remaining tasks. Commands `lab.py task 2` through `lab.py task 6` run individual tasks. `python lab.py evaluate offline trajectory` reproduces methods A, B and C for the cube experiments. The final and spectral evaluations accept `--output-dir`.

To analyse an individual CSV:

```bash
python lab.py task 3 data/raw/07_roll_plus_30.csv
python lab.py task 4 data/raw/07_roll_plus_30.csv
python lab.py task 5 data/raw/07_roll_plus_30.csv --filter ci
python lab.py task 6 data/raw/11_wave.csv
```

Task 3 supports `--filter none`. Task 5 uses ESKF by default, while `--filter ci --ci-weight 0.8` selects CI. Task 6 displays both methods. For a cube-session CSV, specify `--calibration data/processed/calibration_cube.json`.

To acquire data on Windows, use the Arduino's actual serial port:

```powershell
python lab.py acquire --port COM3 --duration 10 --output data/new/test_record.csv
python lab.py evaluate core check data/new/test_record.csv --static
```

## Report configurations

- **Task 2.** Diagonal calibration, comparison with a full matrix model and independent validation. Experimental gyroscope scale factors are estimated using the cube rotations, with nominal unit gains retained.
- **Task 3.** Welch PSD, spectral grid search and minimax analysis of noise retention and waveform distortion. The quasi-static demonstration uses first-order 2 Hz Butterworth filters in causal and offline modes. The general spectral candidates are 10/20 Hz for the accelerometer and 4/10 Hz for the gyroscope.
- **Task 4.** Direct integration of calibrated angular velocities from the identity orientation.
- **Task 5.** Covariance Intersection (CI) with a gyroscope weight of 0.8 and ESKF6 Adaptive/Rest, using calibrated measurements. Angular validation uses five simulated scenarios and three seeds per scenario.
- **Task 6.** Method A (direct integration), B (zero velocity at protocol-supported rest intervals) and C (offline correction between rest intervals). All three methods share the ESKF attitude estimate and cube calibration.

Evaluation commands generate outputs in `results/`. Calibration model comparison and leave-one-recording-out gyroscope validation metrics are stored in `results/cube_calibration/report_metrics.json`.
