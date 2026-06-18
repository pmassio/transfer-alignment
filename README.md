# Transfer Alignment Lab

Arduino-based teaching material for recursive least squares, inertial sensing, and transfer alignment.

This repository accompanies a practical activity in which students estimate the constant angular offset between two inertial measurement units (IMUs): a master IMU mounted on an Arduino 9-axis motion shield and a slave IMU mounted on a Modulino Movement module. The material is designed for teaching least squares, recursive least squares, forgetting factors, inertial measurements, quaternion representations, and frame transformations with a tangible real-time experiment.

This experience can be run on an Arduino Plug nad Make Kit equipped with an extra Arduino 9 Axis Motion Shield.

## Repository contents

- `arduino/transf_align_stub/transf_align_stub.ino`  
  Arduino skeleton provided to students. It contains board initialisation, sensor acquisition, knob and LED handling, and serial output placeholders, but no transfer-alignment algorithm.

- `arduino/transf_align_small_angles/transf_align_small_angles.ino`  
  Small-angle transfer-alignment implementation using angular-rate and acceleration matching with recursive least squares. The estimated offset is printed as three Euler angles in degrees.

- `arduino/transf_align_quaternions/transf_align_quaternions.ino`  
  Quaternion-based large-angle transfer-alignment implementation using a homogeneous recursive least-squares formulation. The quaternion is normalised after each update, then converted to Euler angles for serial output.

- `python/visual.py`  
  Python visualisation tool. It receives Euler angles over the serial port and displays the estimated offset between the master frame `(x,y,z)` and the slave frame `(i,j,k)`.

- `python/requirements.txt`  
  Python dependencies for the visualisation script.

- `stl/support.stl`  
  3D-printable support that can be used to impose an approximately 15 degree offset of the Modulino Movement IMU with respect to the master IMU. This is useful for repeatable demonstrations and for checking the sign and magnitude of the estimated offset.

- `docs/hardware_notes.md`  
  Hardware, software, and setup notes.

- `docs/lab_sheet.pdf`  
  Copy of the practical sheet.

## Hardware

The experiment uses:

- Arduino UNO R4 WiFi
- Arduino 9-axis motion shield
- Modulino Movement module
- Modulino Knob module
- Modulino Pixels module
- Qwiic/I2C cables
- A support board as the one provided in the Arduino Plug and Make Kit
- Optional: `stl/support.stl`, a 3D-printable support for an approximately 15 degree slave-IMU offset

## Arduino libraries

The sketches use:

- `Arduino_NineAxesMotion`
- `Modulino`
- `ArduinoEigen`
- `Wire`

Install the libraries from the Arduino IDE Library Manager whenever possible.

## Arduino sketches

Open each `.ino` file from its own folder in the Arduino IDE:

```text
arduino/transf_align_stub/transf_align_stub.ino
arduino/transf_align_small_angles/transf_align_small_angles.ino
arduino/transf_align_quaternions/transf_align_quaternions.ino
```

The sketches are configured for:

```text
Serial baud rate: 9600
Loop period:      50 ms, approximately 20 Hz
```

The Arduino serial output is three Euler angles in degrees:

```text
phi theta psi
```

## Python setup

```bash
cd python
pip install -r requirements.txt
python visual.py
```

By default, the visualisation script uses:

```python
SERIAL_PORT = "COM4"
BAUD_RATE = 9600
```

Change these values if your Arduino uses a different serial port.

Close the Arduino Serial Monitor or Serial Plotter before launching the Python visualisation script, because only one program can normally open the serial port at a time.

## Suggested teaching use

During a lab session, distribute only:

```text
arduino/transf_align_stub/
python/visual.py
python/requirements.txt
docs/lab_sheet.pdf
```

Keep the solution sketches private until after the session if students are expected to derive and implement the algorithms.

The 15 degree STL support can be used either by the instructor for a controlled demonstration or by students for a repeatable validation case.

## Citation

A `CITATION.cff` file is included. Before making a public release, update the ORCID, repository URL, date, and DOI fields.

For a paper, the recommended workflow is:

1. Put this repository on GitHub or GitLab.
2. Create a versioned release, for example `v1.0.0`.
3. Archive the release on Zenodo or Software Heritage.
4. Cite the archived release DOI in the paper.

## License

Code is released under the MIT License. Teaching documents, figures, and mechanical designs may be distributed under a Creative Commons license if desired; adapt the license text before public release if you want different terms for non-code material.
