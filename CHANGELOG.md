## [2.0.1] - 12/23/2026
- Added the MIT + NO CLAUDE License (MITNC-1.0) to the repo.

## [2.0.0] - 11/30/2026
- Fixed a timing drift issue in the kinematic loop.
- Updated the electric longboard state recording to include the calculated quaternion values. 
- Implemented a motor current control scheme that responds to a VESC COMM_SET_CURRENT command. 
- Reworked how the rider push model accelerates the longboard.
- Prevented the longboard in the riding simulation from having a negative velocity.
- Calculated the quaternion within the riding kinematic loop.
- Removed support for the VESC COMM_SET_RPM command.

## [1.3.0] - 06/07/2026
- Added support for handling the VESC COMM_GET_APPCONF command and response.
- Specified the entire contents for the VESC COMM_GET_MCCONF response for all supported VESC firmware versions. 
- Removed the VESC COMM_GET_VALUES command and response from the simulation.
- Changed the contents of the custom VESC Bionic Boarder Message to match what is in the latest custom VESC BLDC firmware.
- Computed the CRC value for the VESC message byte buffer, which is then sent as part of the whole response over serial.
- Replaced the the custom float to bytes serialize method with struct.pack to serialize Float32 data items.
- Specified the correct byte length for the VESC COMM_FW_VERSION message.
- Corrected the custom VESC Bionic Boarder command ID value.

## [1.2.1] - 02/20/2026
- This is primarily a bug fix release.
- The heartbeat timeout value in the VESC command message processor is now set from the application input arguments at startup. 

## [1.2.0] - 01/09/2026
- Added the capability to process the VESC command for the Motor Controller Configuration response to all supported VESC firmware versions in the simulation. The response only contains the fields that are germane to the purpose of the simulation.  All other data items in the response are set to zero.
- **Latest Set of Supported VESC BLDC Commands**:
    - `COMM_FW_VERSION`
    - `COMM_GET_MCCONF`
    - `COMM_GET_VALUES`
    - `COMM_SET_RPM`
    - `COMM_SET_CURRENT`
    - `COMM_ALIVE`
    - `COMM_BIONIC_BOARDER` - Custom Command

## [1.1.0] - 10/26/2025
- Added a custom VESC command that returns a response which groups motor speed data with IMU data. The name of the command is **Bionic Boarder**.
- Removed the GET IMU Data command from the VESC interface.
- VESC Firmware versions added:
  - 6.02
  - 6.05

## [1.0.0] - 03/29/2025

### Added
- **Initial release** of the Bionic Boarder Simulation Tool.
- **Core functionality** includes:
  - **Supported VESC BLDC commands**:
    - `COMM_FW_VERSION`
    - `COMM_GET_VALUES`
    - `COMM_GET_IMU_DATA`
    - `COMM_SET_RPM`
    - `COMM_SET_CURRENT`
    - `COMM_ALIVE`
  - **Supported VESC BLDC firmware versions**:
    - Firmware version `6.00`
  - **Motor control features**:
    - RPM-based motor control.
    - Motor current control, currently limited to setting motor current to zero for relinquishing the motor control from the board's wheel.
  - **Terrain simulation**:
    - A simple terrain model with a constant slope angle that periodically changes from downhill, flat, and to uphill and vice versa.
  - **Push simulation**:
    - A human-like push model to simulate rider acceleration using a stick paddle.
  - **Environmental effects**:
    - Basic air resistance and friction model, treating the board and rider as a single rigid body.
  - **Data logging**:
    - Kinematic data logging for detailed analysis.
  - **Analysis scripts**:
    - Plotting kinematic data from binary data log files.
    - Detection of long axis acceleration spikes that arise from the rider pushing the board from the acceleration data.