
# Mid-Drive E-Bike Model

MATLAB/Simulink model of an electric-assisted bicycle (e-bike), developed for multiphysics modeling and experimental validation.

The model couples longitudinal vehicle dynamics, a mid-drive drivetrain, a DC equivalent model of permanent magnet synchronous motor (PMSM) drive, and a lithium-ion battery model. It predicts vehicle speed, battery current, and terminal voltage from rider pedal torque, assistance level, and road inclination.

## Repository Contents

- `config/`: E-bike model parameters.
- `data/`: Experimental road-test and motor characterization data, including battery OCV–SoC measurements.
- `models/`: MATLAB/Simulink models for the e-bike, coast-down identification, and assistance-law identification.
- `scripts/`: MATLAB scripts for data loading, parameter identification, and model validation.

## Requirements

- MATLAB
- Simulink

The models were developed and simulated using a fixed-step solver with a step size of 100 µs.

## Getting Started

1. Clone or download this repository.
2. Open MATLAB and navigate to the repository directory.
3. Run `scripts/load_ebike_dataset.m` to load the experimental datasets.
4. Open `models/ebike_dc_equivalent.slx`.
5. Run the simulation and use `scripts/validate_dc_model.m` to compare the model outputs with experimental measurements.

See the individual scripts for parameter identification and validation procedures.

## Experimental Data

The repository includes measurements from:

- On-road e-bike tests under different assistance levels.
- Coast-down tests for vehicle parameter identification.
- Motor electrical characterization tests.
- Battery OCV–SoC characterization.

## Citation

See `CITATION.cff` for citation metadata.

## License

This project is distributed under the license specified in `LICENSE`.
