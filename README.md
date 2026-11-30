# Bionic Boarder Simulation Tool

<img src="assets/longboard_paddle_animation.gif" alt="Longboard paddling" width="100%">

This simulation tool's purpose is to support the ongoing development of the [Bionic Boarder](https://bionic-boarder.web.app/) Android application.

The simulation models a rider operating a land paddle board, where propulsion is achieved using a stick paddle across a dynamically varying terrain.  At the start of the simulation, the rider is stationary. The terrain slope changes randomly at periodic intervals, and the rider applies paddle strokes at regular intervals as well. Movement of the board is driven by a combination of gravitational force and rider input.

Key parameters computed over time include the board’s velocity and acceleration along its longitudinal (nose-to-tail) axis, the pitch angle relative to the transverse axis, and the quaternion.

The simulated board is also equipped with an electric motor controlled by a [VESC speed controller](https://github.com/vedderb/bldc). The VESC includes an integrated IMU (Inertial Measurement Unit) that provides real-time orientation and acceleration data. In the simulation, the IMU is oriented such that the x-axis aligns with the board’s longitudinal axis, the y-axis spans the width of the board, and the z-axis points vertically through the board.

The electric motor can be operated using a simplified motor current control scheme that processes a VESC "set current" command. This allows external applications to control the board’s speed in response to rider input. This enables testing and development of control strategies for the Bionic Boarder system.

The simulation supports the following VESC communication commands:

*  **COMM_BIONIC_BOARDER** - Custom Command - See: [bionic-boarder-vesc-bldc](https://github.com/bobacktech/bionic-boarder-vesc-bldc/tree/bionic_boarder_release_6_02)
*  **COMM_FW_VERSION**
*  **COMM_GET_MCCONF**
*  **COMM_GET_APPCONF**
*  **COMM_SET_CURRENT**
*  **COMM_ALIVE**

Communication with the simulated VESC is done over a serial connection. A serial device must be available on the PC for the simulation to execute.

### Supported VESC BLDC firmware versions 
* [6.00](https://github.com/vedderb/bldc/tree/release_6_00)
* [6.02](https://github.com/vedderb/bldc/tree/release_6_02)
* [6.05](https://github.com/vedderb/bldc/tree/release_6_05)

## Software requirements

This project is managed by the Poetry dependency management and packaging system.  All the dependencies for the application are in the pyproject.toml file.
The minimum python version to use is 3.12.3.

## Running the simulation

*  **No logging:** <p> poetry run python main.py <path-to-app_input_arguments.json>

*  **With logging:** <p> poetry run python main.py <path-to-app_input_arguments.json> --enable-logging

*  **With data recording:** <p> poetry run python main.py <path-to-app_input_arguments.json> --enable-data-recording

*  **With data recording and logging:** <p> poetry run python main.py <path-to-app_input_arguments.json> --enable-data-recording --enable-logging

## Format for the required inputs to the simulation

* [App Inputs JSON Schema](https://github.com/bobacktech/bionic-boarder-simulation-tool/blob/master/bionic_boarder_simulation_tool/app_input_arguments.schema.json)