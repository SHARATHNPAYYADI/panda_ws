# Panda Workspace (panda_ws)

A ROS 2 workspace for the **Franka Emika Panda robot**, providing simulation, motion planning, camera based pose estimation (colour based) and integration tests with Gazebo and MoveIt 2.

---

## 📦 Packages

- **`panda_bringup`** – Launch files to bring up the robot in simulation and execute demo scenarios, plus the table scene that you can control in plain English (see below).  
- **`panda_integration_test`** - Integration test cased for verifying object detection, motion planning and grasping.
- **`panda_motion_planning`** – Nodes for joint control, motion planning, and pick-and-place scenarios.  
- **`panda_msgs`** – Custom service and message definitions for Panda robot control.  
- **`panda_object_detection`** – Nodes for OpenCV based object pose estimation, including `cube_detector`, which finds the red and blue cubes in the overhead camera image.  
- **`IFRA_LinkAttcher`** - Third Party module which helps the robot link to attach to the object link

---

## 🔧 Requirements

- ROS 2 Humble (recommended)  
- Gazebo (Classic)  
- MoveIt2  
- Python 3.10+  
- Dependencies from `rosdep`  
- For the Claude-controlled table scene: the [Claude Code CLI](https://claude.com/claude-code) (`claude`), logged in with your Claude account  


## ⚙️ Build Instructions

- **`Clone and build:`**
```bash
git clone git@github.com:SHARATHNPAYYADI/panda_ws.git
cd panda_ws/
git submodule init && git submodule update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install

```

- **`Source the workspace:`**
```bash
source install/setup.bash
```

## 🚀 Demo
- **`Launch Simulation`**
    - Simple pick and place scenario

    ```bash
    ros2 launch panda_bringup simple_pick_place_demo.launch.py
    ```
    - Camera based pick and place scenario

    ```bash
    ros2 launch panda_bringup camera_based_pick_place_demo.launch.py
    ```

## 🤖 Table scene: tell the robot what to do

The Panda stands on a table with a red cube, a blue cube and a tray. You describe a task in
plain English, and Claude carries it out using a small set of robot skills.

```bash
ros2 launch panda_bringup table_cubes_moveit.launch.py
```

Then open **http://localhost:8080** in a browser. This one command starts:

- Gazebo with the table, tray, cubes and two cameras (one in front of the robot, one overhead)
- MoveIt 2 and RViz
- `cube_detector`, which finds the cubes in the overhead image
- the web page ("Panda Console"): a live camera view you can switch between **Front** and **Overhead** (keys `1` and `2`, with a small preview of the other view), live joint angles, hand position and gripper opening, the simulation speed, and a chat with a step-by-step timeline of what Claude does. **Stop** ends the Claude session; a move already under way still finishes

Use `web:=false` to start everything except the web page.

**Things to try:** "put both cubes in the tray", "swap the two cubes", "move the red cube
next to the blue one", "where are the cubes?". Claude looks, moves one cube at a time,
checks the result and reports back. It refuses what the robot cannot do, such as stacking.
The page has a **Stop** button. Relaunch to put the cubes back where they started.

You can also use the pieces without the web page (the scene must be running):

```bash
ros2 run panda_bringup robot_agent "swap the two cubes"   # one instruction
ros2 run panda_bringup robot_agent                        # a conversation in the terminal
ros2 run panda_bringup move_demo                          # no Claude: blue cube into the tray
```

**How it fits together**

| File (`panda_bringup/panda_bringup/`) | Role |
|---|---|
| `robot_web.py`, `web/index.html` | The web page and its server (standard library only, local machine only) |
| `robot_agent.py` | Starts `claude -p` and gives it the robot tools |
| `robot_mcp.py` | Offers the skills `look`, `pick`, `place` and `go_home` to Claude as tools |
| `robot_skills.py` | The skills, with the safety checks: work area, tray walls, space between cubes |
| `move_demo.py` | The low level moves (straight-line arm paths, gripper, holding a cube) |

**Cost.** Claude is run with `claude -p` using your Claude account login, so it counts against
your plan's usage limits and is not billed per call. The agent removes `ANTHROPIC_API_KEY`
and similar settings from the environment before it starts Claude, so an API key cannot be
used by accident. Keep *extra usage* turned off in your account if you never want to pay for
going over your limit. Each instruction takes several Claude turns. The model is Sonnet by
default; choose another with `ROBOT_AGENT_MODEL=haiku`.

**Limits**

- Only the two cubes are known, and they must lie flat on the table or in the tray.
- Positions come from the overhead camera, assuming a 4 cm cube on the table: the detector is accurate to about 2 mm.
- The hand only grasps from straight above, and the open fingers need room: a cube close to a tray wall or another cube is refused.
- Stacking is not reliable in Gazebo, so Claude is told not to try it.
- The web page only listens on this computer. Anyone who can open it can move the arm and use your Claude plan.

**Changing the scene.** The positions of the tray, cubes and cameras are in
`panda_bringup/worlds/table_cubes.world`. The tray position and table height are repeated in
`move_demo.py`, and the camera position in `panda_object_detection/cube_detector.py`; change
them together and rebuild with `colcon build --packages-select panda_bringup`.

## 🧪 Testing

- Unit test
    ```bash
    colcon test --packages-select panda_object_detection --event-handlers console_direct+
    ```
    as for the motion planning verification we need robot_description so we need to start the launch file which publihes the robot_description
    ```bash
    ros2 launch panda_bringup simple_pick_place_demo.launch.py
    #in another terminal execute
    colcon test --packages-select panda_motion_planning --event-handlers console_direct+

    ```
- Integration test
    ```bash
    colcon test --packages-select panda_integration_test --event-handlers console_direct+
    ```

We can also run the entire package test using:
 ```bash
colcon test
colcon test-result --verbose
```

## Videos

Demo of the table scene: the robot is given plain English instructions in the web page and moves the cubes.

https://github.com/user-attachments/assets/b847a3a7-db44-4b1a-8747-a0474d73b7da

<!-- ![Object_detection](src/Videos/camera_object_detection.mp4) -->