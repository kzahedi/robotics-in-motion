"""python3 motion/sound.py: how much of the echo of a smooth wall comes back to an ultrasonic sensor when the wall is tilted.

Model: the sensor is a flat round piston (sender and receiver at the same place), the wall is a large mirror for sound. The echo then comes from the mirror image
of the sensor, and leaves and arrives at the angle by which the wall is tilted. So the beam counts twice. Rough walls, edges and corners are not in this model."""
import numpy as np
SPEED = 343.      # m/s, air at 20 degrees Celsius

def j1(x): q = (np.arange(2000) + .5) * np.pi / 2000; return np.cos(q - np.multiply.outer(np.asarray(x, float), np.sin(q))).mean(-1)
def beam(angle, radius=.008, frequency=40e3):
    """Sound pressure in the direction angle (radians), 1 straight ahead."""
    x = np.maximum(2 * np.pi * frequency / SPEED * radius * np.abs(np.sin(angle)), 1e-9); return np.abs(2 * j1(x) / x)
def echo(tilt, **k): return beam(tilt, **k) ** 2      # compared with a wall that is not tilted, at the same distance

if __name__ == "__main__":
    for name, k in (("40 kHz, 16 mm wide (small hobby sensor)", {}), ("50 kHz, 38 mm wide (Polaroid type)", dict(radius=.019, frequency=50e3))):
        A = np.radians(np.arange(0, 90, .1)); e = 20 * np.log10(np.maximum(echo(A, **k), 1e-9)); print(name); print("  tilt   " + " ".join(f"{t:6d}" for t in range(0, 70, 5))); print("  echo dB" + " ".join(f"{e[t * 10]:6.0f}" for t in range(0, 70, 5)))
        print("  weaker for good by " + ", ".join(f"{d} dB from {np.degrees(A[np.flatnonzero(e > -d)[-1]]):.0f} degrees" for d in (12, 20, 30, 40)), f"  beam 6 dB down at {np.degrees(A[np.argmax(beam(A, **k) < .5)]):.0f} degrees")
