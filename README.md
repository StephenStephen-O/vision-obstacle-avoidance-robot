# Vision obstacle avoidance robot

A virtual robot that finds obstacles with one camera, measures how far away they are, and steers around them. This starter kit has the full code, two rooms to drive in, and the steps to run it yourself.

It's Python and OpenCV, running in [Webots](https://cyberbotics.com), a free, open-source robot simulator. You don't need a robot, an AI model or an API key.

![The robot driving around boxes, with its path drawn on the floor](media/demo.gif)

## Run it on your computer

### 1. Get Webots
Download it free from **[cyberbotics.com](https://cyberbotics.com)** (Windows, macOS or Linux) and install it. Its source code is [on GitHub](https://github.com/cyberbotics/webots) too. This project was built with version R2027a.

### 2. Get this project
Click the green **Code** button at the top of this page, choose **Download ZIP**, and unzip it.

### 3. Install the Python packages
You need Python 3.8 or newer. Open a terminal in the project folder and run:

```bash
python3 -m pip install -r requirements.txt
```

This installs NumPy and OpenCV. On Windows, type `python` instead of `python3`.

### 4. Tell Webots which Python to use
Run this to see where your Python is:

```bash
python3 -c "import sys; print(sys.executable)"
```

In Webots, open **Preferences** (in the **Webots** menu on a Mac, in the **Tools** menu on Windows and Linux). On the **General** tab, paste that path into **Python command**.

### 5. Open the room and press play
In Webots, choose **File > Open World** and pick `worlds/vision.wbt`. The first time, Webots downloads the robot and the boxes from its own library, so you need to be online.

The robot waits one second, then starts driving.

## The files

| File | What it does |
|---|---|
| `controllers/vision_nav/vision_nav.py` | The code that drives the robot, from camera to wheels |
| `worlds/vision.wbt` | The room, the boxes and the robot |
| `worlds/vision_layout_1.wbt` | A second room to try, with the same code |
| `protos/VisionRobot.proto` | The robot: a wide camera and four wheel motors |
| `requirements.txt` | The two Python packages |

## How the code works

![Camera image, floor check, obstacle mask, and obstacles with distances](media/how-it-sees.png)

Every 32 milliseconds, `vision_nav.py` does this:

1. **Reads the camera.** One 960 x 540 image with a 97° view.
2. **Checks what looks like floor** (`learn_floor`, `obstacle_mask`). At the start it learns the color of the floor in front of it. Anything that doesn't match is an obstacle.
3. **Measures distance** (`free_space`). In every column of the image it finds the nearest obstacle, then uses the camera's height and tilt to work out how far away it is, in meters.
4. **Decides where to go** (`decide`, `drive`). It splits the view into 12 sections, picks the clearest one, and sets the speed of the four wheels.

## Compare two algorithms

![The path of each algorithm, seen from above](media/two-algorithms.png)

By default, the robot steers toward the clearest path. To make it drive straight, then stop and turn, open `worlds/vision.wbt` in a text editor and change the last setting on the robot to this:

```
controllerArgs [ "--idle" "1.0" "--duration" "100000" "--algo" "reactive" ]
```

Open the world again and press play. In a 39-second run in this room:

| | Clearest path | Stop and turn |
|---|---|---|
| Distance driven | 5.6 m | 9.1 m |
| Time stopped to turn | 1 s | 9 s |
| Collisions | 0 | 0 |

## Things to try

- Drag a box into the robot's way while it's driving.
- Near the top of `vision_nav.py`, change `V_MAX` (top speed) or `D_STOP` (how close it gets before it turns).
- Change the floor color in `worlds/vision.wbt`. The robot learns the new color when it starts.

## If something doesn't work

- **The console says `No module named 'cv2'`:** Webots is using a different Python from the one with your packages. Repeat step 4.
- **The room opens without the robot or the boxes:** check your internet connection and open the world again.
- **The robot spins or stops in an empty area:** the light or floor color may be confusing the camera. Restart the world so it learns the floor again.

## License

The code is free to use under the MIT license. The robot and box models aren't included here: Webots downloads them from its own library.
