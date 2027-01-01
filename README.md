# Robotics in Motion

The core concepts of robotics as short films, one film for each joint, gear, sensor, actuator or algorithm. Small Python scripts build and move the models in [Blender](https://www.blender.org).

The films are on YouTube: https://www.youtube.com/@KeyanZahedi

## Films

| Film | Degrees of freedom | Script |
|---|---|---|
| Revolute joint | 1 | `joints/revolute.py` |
| Prismatic joint | 1 | `joints/prismatic.py` |
| Helical joint | 1 | `joints/helical.py` |
| Cylindrical joint | 2 | `joints/cylindrical.py` |
| Spherical joint | 3 | `joints/spherical.py` |
| Planar joint | 3 | `joints/planar.py` |

| Film | Ratio | Script |
|---|---|---|
| Spur gears | 2 : 1 | `gears/spur.py` |
| Rack and pinion | turning becomes sliding | `gears/rack.py` |
| Planetary gear | 4 : 1, 3 : 1 backwards, 1.33 : 1 | `gears/planetary_cases.py` (one case only: `gears/planetary.py`) |
| Bevel gears | 2 : 1 | `gears/bevel.py` |
| Worm gear | 36 : 1 | `gears/worm.py` |
| Harmonic drive | 20 : 1 | `gears/harmonic.py` |

Sensors with one film:

| Film | What it shows | Script |
|---|---|---|
| Laser triangulation | distance from an angle | `sensors/triangulation.py` |
| Phase measurement | distance from the shift of a light wave | `sensors/phase.py` |
| Radar | how the Doppler effect shows speed | `sensors/radar.py` |
| Stereo | depth from two cameras | `sensors/stereo.py` |
| Time-of-flight camera | every pixel measures time | `sensors/tof_camera.py` |
| Event camera | every pixel reports only changes | `sensors/event_camera.py` |
| Encoder | counting lines, and a code for every angle | `sensors/encoder.py` |
| Potentiometer and Hall sensor | two ways to measure a joint angle | `sensors/joint_angle.py` |
| Compass | why motors confuse the sense of north | `sensors/compass.py` |
| GPS | position from satellites, and reflections between houses | `sensors/gps.py` |
| Force sensor | how a thin wire feels a load | `sensors/force.py` |
| Tactile skin | feeling touch with many cells | `sensors/tactile.py` |
| Bumper and infrared sensor | feel the wall, or see it before | `sensors/proximity.py` |

Sensors whose film has several parts (each part has its own script, `youtube/group.py` joins them):

| Film | Part | What it shows | Script |
|---|---|---|---|
| Ultrasonic sensors | How it works | distance from the time of an echo | `sensors/ultrasonic.py` |
|  | Tilted wall | why the echo gets lost | `sensors/ultrasonic_tilt.py` |
|  | Wide beam | the sensor does not know the direction | `sensors/ultrasonic_wide.py` |
|  | Special echoes | corners, foam and the blind zone | `sensors/ultrasonic_corner.py` |
|  | Two sensors | one hears the pulse of the other | `sensors/ultrasonic_two.py` |
|  | Earlier pulse | an old echo is taken for the new one | `sensors/ultrasonic_early.py` |
| LIDAR | One beam | distance from the time of a flash of light | `sensors/laser.py` |
|  | Turning beam | a turning laser draws the room | `sensors/lidar_scan.py` |
|  | Surfaces | black, mirrors and glass | `sensors/lidar_surfaces.py` |
|  | Edges | points that hang in the air | `sensors/lidar_edge.py` |
|  | Earlier flash | a far wall looks near | `sensors/lidar_early.py` |
|  | Two LIDARs | one sees the light of the other | `sensors/lidar_two.py` |
|  | Rain | a drop looks like a wall | `sensors/lidar_rain.py` |
|  | Moving robot | why the room looks bent | `sensors/lidar_moving.py` |
| Camera | Picture | how a point in space becomes a pixel | `sensors/camera.py` |
|  | Lens distortion | why straight lines are bent, and calibration | `sensors/lens.py` |
|  | Autofocus | two halves of the lens, two pictures | `sensors/autofocus.py` |
| Infrared dot grid | How it works | depth from the shift of infrared dots | `sensors/dot_grid.py` |
|  | When it fails | black, mirrors and sunlight | `sensors/infrared_fails.py` |
| Inertial sensor | MEMS chip | acceleration, turning and drift | `sensors/mems.py` |
|  | Two masses | why a gyroscope does not mind a bump | `sensors/mems_pair.py` |

Actuators:

| Film | What it shows | Script |
|---|---|---|
| Brushed DC motor | commutator, load and stall | `actuators/dc_motor.py` |
| Brushless DC motor | why it must know its rotor angle | `actuators/brushless.py` |
| Stepper motor | open loop, step loss and homing | `actuators/stepper.py` |
| Servo | closed loop control of motor, gears and sensor | `actuators/servo.py` |
| Hydraulic or pneumatic cylinder | why oil holds and air bounces | `actuators/cylinders.py` |
| Tendon-driven finger | underactuated, adaptive, and slack | `actuators/tendon_finger.py` |
| Linkage-driven finger | lead screw and coupled joints | `actuators/screw_finger.py` |
| Quasi-direct drive | why humanoids use a low gear ratio | `actuators/joint_motor.py` |
| Planetary roller screw | the linear actuator in a humanoid knee | `actuators/roller_screw.py` |

Algorithms, every step first with letters and then with real numbers:

| Film | What it shows | Script |
|---|---|---|
| Forward kinematics | from the joint angles to the hand: sine and cosine, homogeneous transformations, link after link, the order of rotation and movement, Denavit-Hartenberg parameters, reachable workspace, how an angle error grows | `algorithms/forward_kinematics.py` |
| Inverse kinematics | from the place of the hand to the joint angles: closed form, Jacobian and Newton's method, singularity, damped least squares, cyclic coordinate descent, null space | `algorithms/inverse_kinematics.py` |
| Bayes filter | where is the robot, when nothing is certain? Belief, sensor model, Bayes' rule, prediction with the movement, update with the measurement, a wrong measurement, a zero in the model, the cost of the grid | `algorithms/bayes_filter.py` |

`algorithms/inverse_by_hand.py` and `algorithms/bayes_by_hand.py` print the numbers of these films and need only numpy. More algorithms are next, see [PLAN.md](PLAN.md).

## Make a film yourself

You need Blender (made with 5.2), ffmpeg and zsh. Run the commands from this folder.

One picture at 1.3 seconds:

```
blender -b --factory-startup -P motion/render.py -- joints/revolute.py films/stills --still 1.3
```

Whole films, as `films/<name>.mp4`:

```
BLENDER=/path/to/blender zsh motion/film.sh joints/revolute.py joints/planar.py
```

On a Mac with Blender in the Applications folder, `BLENDER=...` is not needed. Pictures that exist are kept, so you can stop and continue. Add `--look light` to the first command for a light background.

## How it works

- `motion/look.py`: what all films share, such as materials, light, camera, arrows and words
- `motion/render.py`, `motion/film.sh`: render pictures and films
- `motion/same.py`: notices when nothing has changed since the last picture; then `render.py` uses that picture again
- `motion/teeth.py`, `motion/gears.py`: calculated tooth shapes. `motion/check_teeth.py` and `motion/check_gears.py` test whether teeth cut into each other
- `motion/cases.py`: for films that show the same gear several times, each time with another part held
- `motion/sound.py`, `motion/waves.py`: the calculated sound beam and its waves. `motion/light.py`: rays, dots and glass. `motion/panel.py`: signals and pictures beside the model. `motion/seen.py`: the scene of the two depth cameras. `motion/hand.py`: the robot finger. `motion/equation.py`: equations and matrices beside the model. `motion/planar.py`: the robot arm in the plane. `motion/corridor.py`: the corridor with three doors, the robot and the bars of its belief
- `joints/`, `gears/`, `sensors/`, `actuators/`, `algorithms/`: one script per film or part of a film. `build(film)` makes the parts and returns `pose(t)`, which puts them where they belong at the time `t`
- `youtube/`: titles, descriptions and tags of the videos, the spoken texts, and the scripts that add the voice ([Kokoro](https://huggingface.co/hexgrad/Kokoro-82M)), join the parts of a film and upload them

Colours: orange moves, yellow is driven, steel stands still, blue explains.

## License

Code: [MIT](LICENSE). Films and texts: [CC BY 4.0](LICENSE-FILMS.md). Author: Keyan Ghazi-Zahedi.
