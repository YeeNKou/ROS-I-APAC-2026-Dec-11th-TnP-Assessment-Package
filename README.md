# ROS 2 Basics Assessment: ArUco-Guided Navigation

**ROS-Industrial Consortium Asia Pacific, ROS 2 Basics Evaluation**

This repository holds everything you need for the assessment: the TurtleBot3
simulation, the supporting packages, and a template for the node you will write.

A TurtleBot3 with a camera drives along a track. **ArUco markers** placed along
the track tell it what to do: turn left, turn right, or stop. You will write
the node that makes these decisions.

<p align="center">
  <img src="docs/images/track.png" alt="The assessment track in Gazebo, with the ArUco detector's annotated camera view" width="100%"/>
  <br/>
  <em>The assessment track in Gazebo. Bottom right: the camera view with a detected marker.</em>
</p>

The assessment tests your ability to use:

- ROS 2 packages
- ROS 2 nodes
- ROS 2 topic publishers
- ROS 2 topic subscribers
- ROS 2 service clients

## Contents

1. [Before the assessment: set up your laptop](#1-before-the-assessment-set-up-your-laptop)
2. [Set up the assessment workspace](#2-set-up-the-assessment-workspace)
3. [The assessment task](#3-the-assessment-task)
4. [Running the simulation](#4-running-the-simulation)
5. [Task 1: Create a ROS 2 package](#task-1-create-a-ros-2-package)
6. [Task 2: Subscribe to ArUco markers](#task-2-subscribe-to-aruco-markers)
7. [Task 3: Publish velocity commands](#task-3-publish-velocity-commands)
8. [Task 4: Call the rotate service](#task-4-call-the-rotate-service)
9. [Run on the physical TurtleBot3](#9-run-on-the-physical-turtlebot3)
10. [Submission](#10-submission)
11. [Reference](#11-reference)
12. [Troubleshooting](#12-troubleshooting)

---

## 1. Before the assessment: set up your laptop

> **Do this before you arrive.** The installs below download several GB.

### Requirements

| Item | Requirement |
|---|---|
| OS | **Ubuntu 22.04 LTS** (x86_64), native or dual-boot preferred |
| ROS 2 | **Humble** (`ros-humble-desktop`) |
| Simulator | **Gazebo Classic 11** |
| Python | The system Python 3.10. **No conda or virtualenv active.** |



### Install ROS 2 Humble

Follow the official guide:
<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>
and install `ros-humble-desktop` and `ros-dev-tools`.

### Install the assessment dependencies

```bash
sudo apt update
sudo apt install -y \
  ros-humble-gazebo-ros-pkgs libgazebo-dev \
  ros-humble-cv-bridge python3-opencv \
  ros-humble-tf-transformations python3-transforms3d \
  ros-humble-xacro ros-humble-robot-state-publisher \
  mesa-utils build-essential cmake git
```

| Package | Why it's needed |
|---|---|
| `ros-humble-gazebo-ros-pkgs`, `libgazebo-dev` | Gazebo Classic 11 and the headers to build the TurtleBot3 Gazebo plugins |
| `ros-humble-cv-bridge`, `python3-opencv` | The ArUco detector converts camera images to OpenCV |
| `ros-humble-tf-transformations`, `python3-transforms3d` | Quaternion maths in the ArUco detector |
| `ros-humble-xacro`, `ros-humble-robot-state-publisher` | Robot description and TF |
| `mesa-utils`, `build-essential`, `cmake`, `git` | Graphics check, compiling, cloning |

> **Don't `pip install` numpy or OpenCV.** The pip versions override the apt
> ones and break the ArUco detector (numpy 2.x breaks `cv_bridge`; OpenCV 4.7+
> removes the ArUco functions it uses). If you've installed them, remove them:
> `pip uninstall numpy opencv-python opencv-contrib-python opencv-python-headless`

### Environment variables

Add these to your `~/.bashrc` once:

```bash
cat >> ~/.bashrc <<'EOF'

# ROS 2 Humble
source /opt/ros/humble/setup.bash
# Gazebo Classic
source /usr/share/gazebo/setup.sh
# TurtleBot3 model used in the assessment (burger with camera)
export TURTLEBOT3_MODEL=burger_cam
# Keep ROS traffic on this laptop (If you're using your own phone hotspot for internet then can disregard this)
export ROS_LOCALHOST_ONLY=1
EOF
source ~/.bashrc
```



---

## 2. Set up the assessment workspace

1. Build the workspace (the first build takes a few minutes):

   ```bash
   cd ~/ros2_ws
   colcon build
   source install/setup.bash
   ```

You'll find the template for your node that you will work on at `~/ros2_ws/src/aruco_navigation.py`.
It isn't part of any package, so `colcon build` ignores it. You'll copy it
into your own package in Task 1.

What's in `src/`:

| Folder | What it is |
|---|---|
| `aruco_navigation.py` | **Template for your node.** Used in Task 1. |
| `assessment_interfaces` | The `RotateAngle` service definition (plus others) |
| `assessment_packages` | The `rotate_angle` service server  |
| `ros2_aruco` | ArUco marker detector that publishes `/aruco_markers` |
| `turtlebot3*`, `DynamixelSDK` | TurtleBot3 robot description and Gazebo simulation, including the assessment track |
| `docs/images` | Images used in this README |

---

## 3. The assessment task

The robot must recognise ArUco markers on the track and act on them:

| ArUco marker | Command |
|---|---|
| `0` | Stop |
| `1` | Turn left (+90°, `+1.57` rad) |
| `2` | Turn right (−90°, `-1.57` rad) |

### Architecture

<p align="center">
  <img src="docs/images/architecture.png" alt="System architecture: the simulation and the rotate_angle server are provided; you implement aruco_navigation" width="100%"/>
</p>

- **Provided (green):** the TurtleBot3 simulation publishes `/aruco_markers`
  and subscribes to `/cmd_vel`. The `rotate_angle` server provides the
  `/rotate_angle` service.
- **You implement (grey):** the `aruco_navigation` node in your own package.
  It subscribes to `/aruco_markers`, publishes to `/cmd_vel`, and calls
  `/rotate_angle`.

### Navigation logic

- When **no marker** is detected, the robot stays idle.
- When a marker is detected, the robot **approaches it**, scaling its linear
  and angular velocity by the marker's distance and angle.
- When the robot **reaches the marker**, it stops and acts on the marker ID:
  - **ID 1** → turn left (`+1.57` rad)
  - **ID 2** → turn right (`-1.57` rad)
  - **ID 0** → stop (navigation task finished)

### Evaluation criteria

You're assessed on how your implementation behaves:

| Function | Description | Pass condition |
|---|---|---|
| **1. Approach and stop at ArUco** | TurtleBot3 moves toward a detected marker and stops right in front of it. | Robot consistently stops directly in front of the marker. |
| **2. Idle (no ArUco detected)** | When no marker is detected, TurtleBot3 stays stopped. | Robot doesn't move until a marker is detected. |
| **3. Left turn** | On marker ID `1`, TurtleBot3 stops and rotates left (~90° CCW). | Robot performs a left rotation at the marker. |
| **4. Right turn** | On marker ID `2`, TurtleBot3 stops and rotates right (~90° CW). | Robot performs a right rotation at the marker. |
| **5. Stop navigation** | On marker ID `0`, TurtleBot3 halts and declares navigation complete. | Robot fully stops and doesn't resume motion. |

---

## 4. Running the simulation

You'll use these two commands throughout the assessment. Run each in its own
terminal (`Ctrl+Alt+T` opens a new one).

**Terminal 1: TurtleBot3 simulation** (Gazebo, the track and the ArUco detector)

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 launch turtlebot3_gazebo turtlebot3_track.launch.py
# In Gazebo, press Ctrl+R to reset the robot to the start
```

**Terminal 2: RotateAngle service server** (needed from Task 4)

```bash
cd ~/ros2_ws
source install/setup.bash
ros2 run assessment_packages rotate_angle
```

> **Note:** Leave these two terminals running while you test your program.

> **Every new terminal must run `source install/setup.bash`** from
> `~/ros2_ws`. Otherwise ROS 2 can't find the workspace's packages.

---

## Task 1: Create a ROS 2 package

Create your own ROS 2 package for your implementation, following ROS 2
conventions. Validate it before moving on.

Reference: [Creating your first ROS 2 package](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Creating-Your-First-ROS2-Package.html)

Requirements:

| | |
|---|---|
| Build type | `ament_python` |
| Package name | `<batch>_<index>_<yourname>_<yourschool>`, **all lowercase**, e.g. `a_01_john_sit` |
| Node (executable) name | `aruco_navigation` |

1. **Create the package** in `~/ros2_ws/src`.

   > **Hint:** the `--node-name` option creates an executable in the package
   > for you and registers it in `setup.py`.

   ```bash
   cd ~/ros2_ws/src
   ros2 pkg create <package_name> --build-type ament_python --node-name aruco_navigation \
     --dependencies rclpy geometry_msgs assessment_interfaces ros2_aruco_interfaces
   ```

2. **Get the template code.** Copy the provided template over the file that
   `--node-name` created:

   ```bash
   cp ~/ros2_ws/src/aruco_navigation.py ~/ros2_ws/src/<package_name>/<package_name>/aruco_navigation.py
   ```

   The template contains boilerplate code to build your implementation on.

3. **Set your node name.** Open
   `~/ros2_ws/src/<package_name>/<package_name>/aruco_navigation.py`, fill in
   the student information at the top, and at **line 90** replace the string:

   ```python
   my_name = 'WRITE_NAME_HERE'  # Replace the string with your name
   ```

   > **Note:** no spaces. Use only letters, numbers and underscores (e.g. `john_tan`).

4. **Build your package.**

   > **Hint:** make sure you're in `~/ros2_ws` and that ROS 2 is sourced.

   ```bash
   cd ~/ros2_ws
   colcon build --packages-select <package_name>
   ```

5. **Source your workspace.**

   ```bash
   source install/setup.bash
   ```

> **After every change to your code, rebuild (step 4) and source (step 5)
> again** before running it.

### Task 1 validation

```bash
# Is the package there?
ros2 pkg list | grep <package_name>

# Does it contain the executable?
ros2 pkg executables <package_name>

# Run your node (check it's up with `ros2 node list` in another terminal)
ros2 run <package_name> aruco_navigation
```


---

## Task 2: Subscribe to ArUco markers

The simulation publishes an `ArucoMarkers` message on `/aruco_markers` with
the detected marker IDs and their estimated poses (lateral offset `x` and
forward distance `z`).

In this task you'll add a subscriber to `/aruco_markers` and process the
incoming messages.

Reference: [Writing a simple publisher and subscriber (Python)](https://docs.ros.org/en/humble/Tutorials/Beginner-Client-Libraries/Writing-A-Simple-Py-Publisher-And-Subscriber.html)

1. **Create a subscriber** in the `TurtlebotNavigation` node:

   | | |
   |---|---|
   | Topic name | `/aruco_markers` |
   | Message type | `ArucoMarkers` |
   | Callback function | `tag_callback` |
   | Queue size | `10` |
   | Callback group | `self.parallel_cb` |

2. **Implement `tag_callback`.** The function already exists in the template,
   so you don't need to define it again.
   - Look at the incoming `ArucoMarkers` message and find the field holding the
     list of detected marker IDs and the field holding the poses.

     > **Hint:** use `ros2 interface show ros2_aruco_interfaces/msg/ArucoMarkers` to see its fields.

   - **If markers are detected:**
     - Set `self.current_marker` to the first marker found (index 0 of the list).
     - Calculate `self.tag_distance` and `self.tag_angle` with the provided
       functions `get_tag_distance()` and `get_tag_angle()`.

       > **Hint:**  See
       > [Marker coordinates](#marker-coordinates-task-2).

     - Log `self.current_marker`, `self.tag_distance` and `self.tag_angle` so you can check them.
   - **If no markers are detected,** reset the state:

     ```python
     self.current_marker = None
     self.tag_distance = None
     self.tag_angle = None
     ```

     

### Task 2 validation

1. Terminal 1: start the simulation (see [Running the simulation](#4-running-the-simulation)).
2. In another terminal, run your node:

   ```bash
   cd ~/ros2_ws
   source install/setup.bash
   ros2 run <package_name> aruco_navigation
   ```

   Expected output (your name in place of `Participant_Name`):

   ```
   [INFO] [1756086069.705260081] [Participant_Name]: current_marker: 1
   [INFO] [1756086069.707287818] [Participant_Name]: tag_angle: 0.0009019037801891747
   [INFO] [1756086069.707937642] [Participant_Name]: tag_distance: 0.39091104412721733
   ```

3. In another terminal, drive the robot with the keyboard:

   ```bash
   ros2 run turtlebot3_teleop teleop_keyboard
   # w/x: faster/slower forward, a/d: turn left/right, s or space: stop
   ```

   `tag_angle` and `tag_distance` should change as the robot moves relative
   to the marker. **Close teleop (`Ctrl+C`) when you're done**, because it
   also publishes to `/cmd_vel`.

4. In another terminal, check your node's subscription:

   ```bash
   ros2 node list
   ros2 node info /<your_node_name>
   ```


---

## Task 3: Publish velocity commands

Now add a publisher that sends `Twist` messages to `/cmd_vel`. These set the
TurtleBot3's linear and angular velocity based on the detected marker.



1. **Create a publisher** in the `TurtlebotNavigation` node:

   | | |
   |---|---|
   | Topic name | `/cmd_vel` |
   | Message type | `Twist` |
   | Queue size | `10` |

2. **Create a timer:**

   | | |
   |---|---|
   | Period | `0.1` seconds |
   | Callback function | `drive_callback` |
   | Callback group | `self.parallel_cb` |

3. **Implement `move_turtlebot()`.** The function already exists in the
   template, so you don't need to define it again.
   - Create a `Twist` object.
   - Assign the linear and angular velocity to the correct fields of the message.

     > **Hint:** see [Twist directions](#twist-directions-task-3).

   - Publish the message.

4. **Implement `drive_callback()`.**
   - If `tag_distance` is **greater than 0.1**:
     - Calculate the scaled linear and angular velocity. Use the provided
       member variables (`tag_distance`, `tag_angle`, `distance_threshold`,
       `max_linear_velocity`, `max_angular_velocity`, `scaled_linear_velocity`,
       `scaled_angular_velocity`):

       $$v_{\text{scaled linear}} = v_{\text{max linear}} \times \left(1 - \frac{d_{\text{threshold}}}{d_{\text{tag}}}\right)$$

       $$v_{\text{scaled angular}} = v_{\text{max angular}} \times (-\theta_{\text{tag}})$$

       | Symbol | Meaning | Member variable |
       |---|---|---|
       | $v_{\text{scaled linear}}$ | scaled linear velocity | `self.scaled_linear_velocity` |
       | $v_{\text{scaled angular}}$ | scaled angular velocity | `self.scaled_angular_velocity` |
       | $v_{\text{max linear}}$ | maximum linear velocity | `self.max_linear_velocity` |
       | $v_{\text{max angular}}$ | maximum angular velocity | `self.max_angular_velocity` |
       | $d_{\text{threshold}}$ | distance threshold | `self.distance_threshold` |
       | $d_{\text{tag}}$ | current tag distance | `self.tag_distance` |
       | $\theta_{\text{tag}}$ | current tag angle | `self.tag_angle` |

     - Call `move_turtlebot()` with the scaled linear and angular velocities.
   - **Else,** publish a stop command.

     > **Hint:** set both linear and angular velocity to zero before publishing.

### Task 3 validation

1. Terminal 1: start the simulation (see [Running the simulation](#4-running-the-simulation)).
2. In another terminal, run your node:

   ```bash
   cd ~/ros2_ws
   source install/setup.bash
   ros2 run <package_name> aruco_navigation
   ```

   You should still see the `current_marker`, `tag_angle` and `tag_distance`
   logs from Task 2.

3. The robot should drive toward the marker and **stop when the tag distance
   drops below 0.1**, as shown below.

<p align="center">
  <img src="docs/images/stop_at_marker.png" alt="TurtleBot3 stopped in front of an ArUco marker" width="80%"/>
</p>



---

## Task 4: Call the rotate service

Finally, add a service client that sends requests to `/rotate_angle` (type
`RotateAngle`) and handles the response. This lets your node rotate the robot
by a set angle and speed, depending on the marker it reaches.


1. **Create a service client** in the `TurtlebotNavigation` node:

   | | |
   |---|---|
   | Service name | `/rotate_angle` |
   | Service type | `RotateAngle` |
   | Callback group | `self.parallel_cb` |

2. **Implement `send_rotate_request()`.**
   - Create a new `RotateAngle` request object.
   - Copy the `angle` and `speed` function arguments into the request.
   - Call `/rotate_angle` **asynchronously**.
   - Attach `self.rotate_response_callback` to the returned future:

     ```python
     future.add_done_callback(self.rotate_response_callback)
     ```

   > **Hint:** check the field names and units with
   > `ros2 interface show assessment_interfaces/srv/RotateAngle`.
   > `angle` is in radians (positive turns left, negative turns right).
   > `max_rotation_speed` is in rad/s and must be **positive**.

3. **Extend `drive_callback()`** to act on the marker. Add this **after the
   stop command**. Based on `self.current_marker`:
   - `1`: log `"sending left request"` and call `send_rotate_request()` to turn left (`1.57` rad).
   - `2`: log `"sending right request"` and call `send_rotate_request()` to turn right (`-1.57` rad).
   - `0`: log `"Navigation Task Finished!"` and publish an empty `Twist()` so the robot stays stopped.

   > **Hint:** see [Twist directions](#twist-directions-task-3) for which sign is left and which is right.

### Task 4 validation

Run each of these in its own terminal:

```bash
# Terminal 1: simulation
cd ~/ros2_ws
source install/setup.bash
ros2 launch turtlebot3_gazebo turtlebot3_track.launch.py
```

```bash
# Terminal 2: rotate angle server
cd ~/ros2_ws
source install/setup.bash
ros2 run assessment_packages rotate_angle
```

```bash
# Terminal 3: your node
cd ~/ros2_ws
source install/setup.bash
ros2 run <package_name> aruco_navigation
```

The TurtleBot should turn left or right at each marker according to its ID,
and stop at marker `0`.

✋ **If validation succeeds for tasks 1 ~ 4, raise your hand so an invigilator can verify your work.**

---

## 9. Run on the physical TurtleBot3 (Optional)

After the simulation works, you'll run your node on a real TurtleBot3 at a
physical station. **The robot already runs its camera, the ArUco detector and
the `rotate_angle` server.** You run only your own node, on your laptop.

1. **Increase the stop distance.** In your `aruco_navigation.py`, change the
   stop distance in `drive_callback()` from `0.1` to `0.3`:

   ```python
   if self.tag_distance > 0.3: # If far from aruco tag
   ```

   Then rebuild and source:

   ```bash
   cd ~/ros2_ws
   colcon build --packages-select <package_name>
   source install/setup.bash
   ```

2. **Connect to the station network.** Join your laptop to the station's
   router, then check you can reach the robot at the IP given at the station:

   ```bash
   ping <ROBOT_IP>     # Ctrl+C to stop
   ```

3. **Allow ROS 2 to talk over the network.** Your `~/.bashrc` sets
   `ROS_LOCALHOST_ONLY=1`, which blocks this. In **every terminal you use at
   the station**, run:

   ```bash
   export ROS_LOCALHOST_ONLY=0
   export ROS_DOMAIN_ID=<DOMAIN_ID>   # given at the station
   ```

4. **Check you can see the robot:**

   ```bash
   ros2 topic list      # should include /aruco_markers and /cmd_vel
   ```

5. **Run your node and the rotate angle service server.** 

 

---

## 10. Submission

1. Submit your ROS 2 package folder (`~/ros2_ws/src/<package_name>`):
   right-click it in the file manager → **Compress…** → **.zip**.
   Keep the package name as the file name (e.g. `a_01_john_sit.zip`).
2. Hand the `.zip` to an invigilator, we will collect this with a USB drive.
3. Confirm with the invigilator that your submission was received.

---

## 11. Reference

### Marker coordinates - Aruco Marker in Camera Optical Frame (Task 2)

<p align="center">
  <img src="docs/images/marker_coordinates.png" alt="Marker position relative to the robot: z is forward distance, x is lateral offset" width="50%"/>
</p>

Each pose in `/aruco_markers` is in the camera frame: `z` is the forward
distance to the marker, `x` is the lateral offset (positive = marker is to the
**right**). The tag distance is $\sqrt{z^2 + x^2}$.

### Twist directions (Task 3)

<p align="center">
  <img src="docs/images/twist_directions.png" alt="Twist directions: linear.x moves forward, positive angular.z turns left, negative angular.z turns right" width="70%"/>
</p>

```python
vel_cmd = Twist()
vel_cmd.linear.x = 0.1     # forward
vel_cmd.angular.z = 0.1    # turn left  (+ve, counter-clockwise)
vel_cmd.angular.z = -0.1   # turn right (-ve, clockwise)
vel_cmd.angular.z = 0.0    # no rotation
```

### Template member variables

| Variable | Type | Default | Description |
|---|---|---|---|
| `self.tag_distance` | `float \| None` | `None` | Distance to the detected marker. `None` if no marker is detected. |
| `self.tag_angle` | `float \| None` | `None` | Angle (radians) of the marker from the robot's forward axis. Positive = marker to the **right**, negative = to the left. This is why the angular velocity formula uses $-\theta_{\text{tag}}$. |
| `self.current_marker` | `int \| None` | `None` | ID of the detected marker. Decides the action (turn, stop). |
| `self.rotating` | `bool` | `False` | `True` while a `/rotate_angle` request is running; stops `drive_callback` from sending conflicting commands. |
| `self.distance_threshold` | `float` | `0` | Distance threshold used in the linear velocity formula. |
| `self.max_linear_velocity` | `float` | `0.22` | Maximum forward velocity (m/s). |
| `self.max_angular_velocity` | `float` | `1.0` | Maximum angular velocity (rad/s). |
| `self.scaled_linear_velocity` | `float` | `0.22` | Forward velocity scaled by the distance to the marker. |
| `self.scaled_angular_velocity` | `float` | `1.0` | Angular velocity scaled by the angle to the marker. |
| `self.parallel_cb` | `ReentrantCallbackGroup` | N/A | Callback group that lets the subscriber, timer and client callbacks run in parallel. Used with a `MultiThreadedExecutor`. |

### ROS interfaces of your node

| Interface | Name | Type | Purpose |
|---|---|---|---|
| Publisher | `/cmd_vel` | `geometry_msgs/msg/Twist` | Sends linear and angular velocity commands to the robot. |
| Subscriber | `/aruco_markers` | `ros2_aruco_interfaces/msg/ArucoMarkers` | Receives detected marker IDs and poses. |
| Client | `/rotate_angle` | `assessment_interfaces/srv/RotateAngle` | Asks the robot to rotate by an angle (turn left/right). |
| Timer | `drive_callback` | every `0.1` s (10 Hz) | Main control loop: checks the marker, computes velocities, publishes `/cmd_vel`. |

### Template functions

| Function | You implement? | Purpose |
|---|---|---|
| `tag_callback(self, msg)` | Yes (Task 2) | `/aruco_markers` callback. Stores the marker ID, distance and angle. |
| `move_turtlebot(self, linear_velocity, angular_velocity)` | Yes (Task 3) | Publishes a `Twist` with the given velocities to `/cmd_vel`. |
| `drive_callback(self)` | Yes (Tasks 3 and 4) | Timer callback. Drives toward the marker, stops, and triggers rotations. |
| `send_rotate_request(self, angle, speed)` | Yes (Task 4) | Sends an asynchronous `/rotate_angle` request. |
| `rotate_response_callback(self, future)` | No, don't modify | Logs the rotation result and resets `self.rotating`. |
| `get_tag_distance(self, x, y)` | No, don't modify | Returns $\sqrt{x^2 + y^2}$. Call it with `(z, x)` from the marker pose. |
| `get_tag_angle(self, x, y)` | No, don't modify | Returns $\arctan(y / x)$. Call it with `(z, x)` from the marker pose. |

### Useful commands

```bash
ros2 interface show ros2_aruco_interfaces/msg/ArucoMarkers
ros2 interface show assessment_interfaces/srv/RotateAngle
ros2 topic echo /aruco_markers
ros2 topic echo /cmd_vel
ros2 node list
ros2 node info /<your_node_name>
```

---

## 12. Troubleshooting

| Symptom | Fix |
|---|---|
| `RCLError: failed to shutdown: rcl_shutdown already called` when you stop your node with `Ctrl+C` | Harmless. The template shuts ROS 2 down twice on exit. Ignore it. |
| `Package '<name>' not found` | Run `source install/setup.bash` in `~/ros2_ws`, and rebuild if you just created the package. |
| My code changes have no effect | Rebuild (`colcon build --packages-select <package_name>`) and source again. |
| `KeyError: 'TURTLEBOT3_MODEL'` when launching | `export TURTLEBOT3_MODEL=burger_cam` (and add it to `~/.bashrc`). |
| Gazebo says it's already running, or hangs | `killall gzserver gzclient`, then launch again. |
| `colcon build` fails with `Could not find ... gazebo` | `sudo apt install ros-humble-gazebo-ros-pkgs libgazebo-dev` |
| ArUco detector crashes with a `cv2.aruco` or numpy error | Remove pip-installed numpy/OpenCV (see [Install the assessment dependencies](#install-the-assessment-dependencies)). |
| Camera image is black or Gazebo is very slow | GPU driver problem. Close other apps and plug in the charger. NVIDIA: `sudo ubuntu-drivers install`, then reboot. |
| Robot keeps moving or doesn't move as expected | Make sure teleop isn't still running. Press `Ctrl+R` in Gazebo to reset the robot. |
| Robot reacts to commands you didn't send | Check `echo $ROS_LOCALHOST_ONLY` prints `1` in simulation. |
| Python errors mentioning `conda` | `conda deactivate`, then `conda config --set auto_activate_base false` |
