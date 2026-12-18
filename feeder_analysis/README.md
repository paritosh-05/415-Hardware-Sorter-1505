# Feeder analysis (MATLAB)

`SDPCODE_FORFEEDER.m` is the script behind the feeder dynamics analysis in the final report (Section 10.1).
It is separate from the sorter software in the rest of this repository and is not needed to run the machine.

## What it does

1. **Theory.** Models the tray on its two printed leaf springs as a mass, spring and damper. The stiffness
   comes from the spring width, thickness, length and the measured elastic modulus (843 MPa from the team's
   tensile tests), and gives the theoretical natural frequency.
2. **Experiment.** Loads the tray position tracked from slow-motion video of a free-response test, finds the
   damped natural frequency from the FFT peak, and finds the decay rate and damping ratio from a straight-line
   fit to the logarithm of the displacement peaks.
3. **Comparison.** Solves the free response with `ode45` using the fitted damping and plots it over the
   measurement.
4. **Frequency response.** Bode plot of the transfer function `1 / (m s^2 + c s + k)`.
5. **Forced response.** Response to the eccentric motor (4000 RPM, 0.022 kg at 5.18 mm) and the steady-state
   amplitude.
6. **Conveying check.** Ratio of the tray's normal acceleration to gravity, compared with the textbook
   condition for parts to move forward.

Results reported from this script: theoretical natural frequency 7.701 Hz; experimental 7.620 Hz; damping
ratio 0.0138.

## To run it

- MATLAB with the Control System Toolbox (`tf`, `bodeplot`).
- `MOTION.mat` in the same folder. It must contain `ExpData`, with time in seconds in column 1 and the x and
  y position in millimetres in columns 2 and 3. **This data file is not in the repository.**

`MOTION.mat` was produced by tracking the tray in the slow-motion video with the Pendulum Motion Analyzer
MATLAB app written by Prof. Tingyi Leo Liu (UMass Amherst). That app is his property, so it is not included
or linked here. Any tool that tracks a point in video and saves time, x and y in the layout above will work
in its place.

The parameters at the top of the script (mass, spring dimensions, modulus, motor speed, eccentric mass) are
the values used for the final feeder.
