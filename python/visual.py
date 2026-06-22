"""
Real-time 3D visualisation of transfer-alignment Euler angles.

Arduino output expected:
    phi theta psi

where phi, theta, psi are in degrees and separated by spaces, tabs, commas,
or semicolons.

Example Arduino line:
    0.5 -1.2 9.8

Python requirements:
    pip install pyserial matplotlib numpy
"""

import re
import time
import serial
import numpy as np
import matplotlib.pyplot as plt


# -------------------------------------------------------------------------
# User settings
# -------------------------------------------------------------------------

SERIAL_PORT = "COM4"
BAUD_RATE = 9600

MASTER_AXIS_LENGTH = 1.0
SLAVE_AXIS_LENGTH = 0.65

# Set this to True if the signs/rotation sense need to be inverted
# after comparison with the physical platform.
USE_INVERSE_ROTATION = True


# -------------------------------------------------------------------------
# Rotation matrix: X-Y-Z Euler angles, as in the lab practical
# -------------------------------------------------------------------------

def rotation_xyz(phi_deg, theta_deg, psi_deg):
    """
    Coordinate transformation from master frame (x,y,z) to slave frame (i,j,k).

    Angles are given in degrees:
        phi   : rotation associated with X
        theta : rotation associated with Y
        psi   : rotation associated with Z
    """

    phi = np.deg2rad(phi_deg)
    theta = np.deg2rad(theta_deg)
    psi = np.deg2rad(psi_deg)

    cphi, sphi = np.cos(phi), np.sin(phi)
    ctheta, stheta = np.cos(theta), np.sin(theta)
    cpsi, spsi = np.cos(psi), np.sin(psi)

    R = np.array([
        [
            cpsi * ctheta,
            cpsi * sphi * stheta - cphi * spsi,
            sphi * spsi + cphi * cpsi * stheta,
        ],
        [
            ctheta * spsi,
            cphi * cpsi + sphi * spsi * stheta,
            cphi * spsi * stheta - cpsi * sphi,
        ],
        [
            -stheta,
            ctheta * sphi,
            cphi * ctheta,
        ],
    ])

    if USE_INVERSE_ROTATION:
        R = R.T

    return R


# -------------------------------------------------------------------------
# Serial parsing
# -------------------------------------------------------------------------

def parse_arduino_line(line):
    """
    Extract three floating-point values from one Arduino line.

    Accepts:
        "1.0 2.0 3.0"
        "1.0, 2.0, 3.0"
        "phi=1.0 theta=2.0 psi=3.0"
    """

    numbers = re.findall(r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?", line)

    if len(numbers) < 3:
        return None

    phi_deg = float(numbers[0])
    theta_deg = float(numbers[1])
    psi_deg = float(numbers[2])

    return phi_deg, theta_deg, psi_deg


# -------------------------------------------------------------------------
# Plot utilities
# -------------------------------------------------------------------------

def draw_frame(ax, origin, R, labels, linestyle="-", length=1.0):
    """
    Draw a 3D coordinate frame.

    Parameters
    ----------
    ax : matplotlib 3D axis
    origin : array-like, shape (3,)
    R : array-like, shape (3,3)
        Columns are the directions of the frame axes expressed in the plot frame.
    labels : tuple/list of str
        Axis labels, e.g. ("x", "y", "z") or ("i", "j", "k").
    linestyle : str
        Matplotlib line style.
    length : float
        Length of the frame axes.
    """

    origin = np.asarray(origin)

    for idx, label in enumerate(labels):
        direction = R[:, idx] * length
        end = origin + direction

        ax.plot(
            [origin[0], end[0]],
            [origin[1], end[1]],
            [origin[2], end[2]],
            linestyle=linestyle,
            linewidth=2,
        )

        ax.text(
            end[0],
            end[1],
            end[2],
            label,
            fontsize=13,
            fontweight="bold",
        )


def configure_axes(ax):
    lim = 1.25 * MASTER_AXIS_LENGTH

    ax.set_xlim([-lim, lim])
    ax.set_ylim([-lim, lim])
    ax.set_zlim([-lim, lim])

    ax.set_xlabel("master x")
    ax.set_ylabel("master y")
    ax.set_zlabel("master z")

    ax.set_box_aspect([1, 1, 1])
    ax.grid(True)


# -------------------------------------------------------------------------
# Main program
# -------------------------------------------------------------------------

def main():
    print(f"Opening serial port {SERIAL_PORT} at {BAUD_RATE} baud...")
    ser = serial.Serial(SERIAL_PORT, BAUD_RATE, timeout=1.0)

    # Give Arduino time to reset after opening the serial connection
    time.sleep(2.0)

    plt.ion()
    fig = plt.figure()
    ax = fig.add_subplot(111, projection="3d")

    master_R = np.eye(3)
    latest_angles = (0.0, 0.0, 0.0)

    try:
        while True:
            raw = ser.readline().decode(errors="ignore").strip()

            if not raw:
                continue

            parsed = parse_arduino_line(raw)

            if parsed is None:
                print(f"Ignored line: {raw}")
                continue

            phi_deg, theta_deg, psi_deg = parsed
            latest_angles = (phi_deg, theta_deg, psi_deg)

            slave_R = rotation_xyz(phi_deg, theta_deg, psi_deg)

            ax.clear()
            configure_axes(ax)

            # Master frame: x,y,z
            draw_frame(
                ax,
                origin=[0, 0, 0],
                R=master_R,
                labels=("x", "y", "z"),
                linestyle="-",
                length=MASTER_AXIS_LENGTH,
            )

            # Slave frame: i,j,k, shorter to avoid superposition
            draw_frame(
                ax,
                origin=[0, 0, 0],
                R=slave_R,
                labels=("i", "j", "k"),
                linestyle="--",
                length=SLAVE_AXIS_LENGTH,
            )

            ax.text2D(
                0.02,
                0.95,
                (
                    f"Estimated Euler angles\n"
                    f"phi   = {phi_deg: .2f} deg\n"
                    f"theta = {theta_deg: .2f} deg\n"
                    f"psi   = {psi_deg: .2f} deg"
                ),
                transform=ax.transAxes,
                fontsize=11,
            )

            plt.pause(0.001)

    except KeyboardInterrupt:
        print("\nStopped by user.")
        print(
            "Last estimate: "
            f"phi={latest_angles[0]:.3f} deg, "
            f"theta={latest_angles[1]:.3f} deg, "
            f"psi={latest_angles[2]:.3f} deg"
        )

    finally:
        ser.close()
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    main()
