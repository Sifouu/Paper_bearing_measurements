# Paper: Bearing Measurements for Pose Estimation

This repository contains the implementation of bearing-based pose estimation using Riccati observers for research purposes.

## Overview

This project implements and compares three different Riccati-based observers for pose estimation:
- **Multiple Bearing (MB) Observer**: Uses bearings to multiple landmarks
- **Double Bearing (DB) Observer**: Uses bearings to two landmarks
- **Single Bearing (SB) Observer**: Uses bearing to one landmark with magnetometer

## Repository Structure

```
.
├── A001_generate_ground_truth_data.m  # Generates ground truth trajectory and measurements
├── A002_data_downsampling.m           # Downsamples data to different sensor frequencies
├── A003_pose_estimation.m             # Main observer implementation (MB, DB, SB)
├── A004_visualization.m               # Visualization of estimation results
├── A005_3D_animation.asv              # 3D animation of trajectories
├── ALLFUNCS.m                         # Utility functions library
├── run_pipline.m                      # Main pipeline execution script
└── figures/                           # Output figures directory
```

## Files Description

### Main Scripts

- **A001_generate_ground_truth_data.m**: Simulates the true position, velocity, and attitude of the system along with sensor measurements (IMU, camera bearings, magnetometer)
- **A002_data_downsampling.m**: Downsamples the generated data to match realistic sensor frequencies
- **A003_pose_estimation.m**: Implements the three Riccati-based observers for pose estimation
- **A004_visualization.m**: Generates plots comparing estimated vs. ground truth data
- **run_pipline.m**: Orchestrates the complete simulation pipeline

### Utility Functions

- **ALLFUNCS.m**: Contains helper functions including:
  - Skew-symmetric matrix operations
  - Rotation matrix exponential
  - Error computations
  - Downsampling utilities
  - Attitude reconstruction (Martin's method)

## Usage

### Running the Complete Pipeline

```matlab
run('run_pipline.m')
```

This will:
1. Generate ground truth data
2. Downsample to sensor frequencies
3. Run all three observers
4. Visualize results

### Running Individual Scripts

1. **Generate Data**:
   ```matlab
   run('A001_generate_ground_truth_data.m')
   ```

2. **Downsample Data**:
   ```matlab
   run('A002_data_downsampling.m')
   ```

3. **Run Estimation**:
   ```matlab
   run('A003_pose_estimation.m')
   ```

## Measurement Scenarios

- **IMU**: Accelerometer and gyroscope at high frequency (~1000 Hz)
- **Camera**: Bearing vectors to landmarks at medium frequency (~30 Hz)
- **Magnetometer**: Magnetic field measurements at medium frequency (~100 Hz)

## Features

- Riccati-based covariance estimation
- Exact discretization for state prediction
- Handling of time-varying landmarks
- Attitude reconstruction using Martin's method
- Multiple sensor fusion (IMU + Camera + Magnetometer)

## Requirements

- MATLAB R2020a or later
- Control System Toolbox (for `expm`, `quat2rotm`)

## Known Issues

See `algorithmic_analysis.md` for a detailed list of identified issues and recommended fixes.

## License

Research code - please cite the associated paper if used.

## Contact

For questions or issues, please open an issue on GitHub.
