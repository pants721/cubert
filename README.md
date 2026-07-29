# CUBERT
Code for my CUBERT flatsat.

## Subprojects
### cubert_fsw
Embedded Rust firmware for the STM32F446 microcontroller, built with RTIC. Periodically reads sensor data; runs according to a state machine; tracks and recovers from faults, handling state transitions accordingly; and downlinks telemetry over serial (for now) using COBS framing.

### cubert_ground
Ground station dashboard web server, written in Python. Displays telemetry from CUBERT through graphs, numbers, and status indicators.
