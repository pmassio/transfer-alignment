# Hardware and software notes

## Hardware

The practical activity uses the following components:

- Arduino UNO R4 WiFi
- Arduino 9-axis motion shield, used as the master IMU
- Modulino Movement module, used as the slave IMU
- Modulino Knob module, used to tune the forgetting factor
- Modulino Pixels module, used to display the forgetting-factor setting
- Qwiic/I2C cables
- A support board or 3D-printed fixture allowing the slave IMU to be rotated relative to the master IMU

The repository includes:

```text
stl/support.stl
```

This STL file is intended as a 3D-printable support for the Modulino Movement module. It can be used to impose an approximately 15 degree angular offset of the slave IMU with respect to the master IMU. The support is useful for repeatable demonstrations and for checking whether the estimated Euler angle has the expected sign and order of magnitude.

## Arduino software

The sketches were written for the Arduino IDE and use the following libraries:

- `Arduino_NineAxesMotion`
- `Modulino`
- `ArduinoEigen`
- `Wire`

The code assumes a loop period of 50 ms, corresponding to approximately 20 Hz.

## Sketches

The repository contains three Arduino sketches:

- `arduino/transf_align_stub/transf_align_stub.ino`  
  Student starting point. It contains the Arduino and sensor-management code but leaves the transfer-alignment algorithm to be implemented.

- `arduino/transf_align_small_angles/transf_align_small_angles.ino`  
  Small-angle recursive least-squares implementation. The state is the small Euler-angle vector.

- `arduino/transf_align_quaternions/transf_align_quaternions.ino`  
  Quaternion-based implementation for larger angular offsets. The state is a quaternion, which is normalised after each update and converted to Euler angles for output.

## Serial output

The Arduino sketches print three Euler angles in degrees, separated by spaces:

```text
phi theta psi
```

The Python visualisation script expects this format.

## Python visualisation

The visualisation script is:

```text
python/visual.py
```

Install the Python dependencies with:

```bash
cd python
pip install -r requirements.txt
```

Then run:

```bash
python visual.py
```

The default serial settings in the Python script are:

```python
SERIAL_PORT = "COM4"
BAUD_RATE = 9600
```

Change `SERIAL_PORT` if the Arduino appears on a different port.

## Coordinate frames

The master frame is denoted `(x,y,z)` and is associated with the Arduino 9-axis motion shield. The slave frame is denoted `(i,j,k)` and is associated with the Modulino Movement module.

## Practical notes

- Close the Arduino Serial Monitor or Serial Plotter before launching the Python visualisation script. Only one program can normally open the serial port at a time.
- If the Python script cannot open the serial port, check that `SERIAL_PORT` and `BAUD_RATE` match the Arduino sketch.
- If the estimates remain close to zero, verify that both IMUs are streaming nonzero acceleration and angular-rate data, and excite the platform with rotations and translations.
- For a controlled static offset test, mount the Modulino Movement module using `stl/support.stl` and compare the displayed estimate with the expected approximately 15 degree offset.
- For the angular-rate part of the algorithms, make sure that the two sensor APIs return comparable angular-rate quantities and not attitude angles.
