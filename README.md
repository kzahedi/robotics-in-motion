# Robotics in Motion

The core concepts of robotics as short films, one idea per film. Every film is a small Python script that builds and moves its model in [Blender](https://www.blender.org).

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

| Film | What it shows | Script |
|---|---|---|
| Ultrasonic sensor | distance from the time of an echo | `sensors/ultrasonic.py` |
| Ultrasonic: tilted wall | why the echo gets lost | `sensors/ultrasonic_tilt.py` |
| Ultrasonic: two sensors | one hears the pulse of the other | `sensors/ultrasonic_two.py` |
| Ultrasonic: earlier pulse | an old echo is taken for the new one | `sensors/ultrasonic_early.py` |
| Laser distance | distance from the time of a flash of light | `sensors/laser.py` |
| LIDAR | a turning laser draws the room | `sensors/lidar_scan.py` |
| LIDAR: earlier flash | a far wall looks near | `sensors/lidar_early.py` |
| LIDAR: surfaces | black, mirrors and glass | `sensors/lidar_surfaces.py` |
| Encoder | counting lines, and a code for every angle | `sensors/encoder.py` |
| Inertial sensor | inside a MEMS chip: acceleration, turning and drift | `sensors/mems.py` |
| Camera | how a point in space becomes a pixel | `sensors/camera.py` |
| Dot grid | depth from the shift of infrared dots | `sensors/dot_grid.py` |
| Time-of-flight camera | every pixel measures time | `sensors/tof_camera.py` |
| Autofocus | two halves of the lens, two pictures | `sensors/autofocus.py` |

More sensors, actuators and algorithms are planned, see [PLAN.md](PLAN.md).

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
- `motion/teeth.py`, `motion/gears.py`: calculated tooth shapes. `motion/check_teeth.py` and `motion/check_gears.py` test whether teeth cut into each other
- `motion/cases.py`: for films that show the same gear several times, each time with another part held
- `motion/sound.py`, `motion/waves.py`: the calculated sound beam and its waves. `motion/light.py`: rays, dots and glass. `motion/panel.py`: signals and pictures beside the model. `motion/seen.py`: the scene of the two depth cameras
- `joints/`, `gears/`, `sensors/`: one script per film. `build(film)` makes the parts and returns `pose(t)`, which puts them where they belong at the time `t`
- `youtube/`: titles, descriptions and tags of the videos, the spoken texts, and the scripts that add the voice ([Kokoro](https://huggingface.co/hexgrad/Kokoro-82M)) and upload them

Colours: orange moves, yellow is driven, steel stands still, blue explains.

## License

Code: [MIT](LICENSE). Films and texts: [CC BY 4.0](LICENSE-FILMS.md). Author: Keyan Ghazi-Zahedi.
