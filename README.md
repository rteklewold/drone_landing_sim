# Visual-marker based drone landing in simulation (Ardupilot SITL, Gazebo Harmonic, ROS 2 Jazzy)
### Introduction
In this project, I made a simulation of a drone landing using ArUco marker. The drone arms, takes off and flies to a start point from which a landing pad with the ArUco marker stays in view and then lands by centering itself thanks to the marker . My main work in this project is implementing and evaluating the landing algorithm.

Here is a link to a demo video of a complete run (takeoff, approach, centering, landing):

[![Demo video](docs/demo_thumbnail.png)](https://www.youtube.com/watch?v=FKKXmUO-yDI)

### Architecture

Below is the whole architecture of the simulation project:

```mermaid
flowchart LR
    G["Gazebo<br/>World + Drone + Camera"] -->|"image"| B["ros_gz_bridge"]
    B -->|"/image"| D["Marker Detector"]
    D -->|"offset"| C["Landing Controller"]
    C -->|"velocity cmds, LAND (MAVLink)"| A["ArduPilot SITL"]
    A <-->|"JSON plugin"| G
    C -->|"/landing/state"| L["Landing Logger"]
    G -.->|"ground-truth poses"| L
```
<br>

The following table summarises briefly the role of each component:

| Component | Role |
|---|---|
| Gazebo | physics, drone, camera |
| ros_gz_bridge | Converts Gazebo camera image to ROS image |
| Marker detector | Calculates marker offset and size |
| Landing Controller | Updates state machine and sends velocity commands |
| Landing Logger | Records final landing error |
| ArduPilot SITL | Simulated flight controller (ArduCopter firmware); flies the simulated drone from MAVLink commands |
<br>

The ROS 2 part of this architecture, as shown by `rqt_graph`:

![ROS graph](docs/rosgraph.png)


### Method
First I generated an ArUco marker using OpenCV and used it as a texture on the 2m x 2m landing pad:

![Marker](models/landing_pad/materials/textures/marker_0.png)

The marker image is 600x600 px. A 100 px of white boundary on each side improves contrast and detection so the whole pad texture is 800x800px. At 400px/m, the marker itself measures 1.5 m x 1.5 m.  

The algorithm is then to detect the marker using OpenCV which gives as well the four corners of the marker. The center of the marker is then assumed to be the average of these 4 corner coordinates. When the drone is correctly centered above the landing pad, the calculated centre of the marker in pixels $(u', v')$ should correspond to 
$(\frac{W}{2}, \frac{H}{2})$ for an image of size $(W,H)$. So when the drone is not centered on the landing pad, the error/offset in pixels will be :

$$ 
(offset_x, offset_y) = (u', v') - (\frac{W}{2}, \frac{H}{2})
$$

Using pinhole model, the offset in pixels can be converted into offset in metres. Considering square pixels , the focal length can be calculated as follow:

$$
f = \frac{W/2}{\tan({hfov/2})}
$$

$$
\text{offset}_m = \frac{\text{offset}_{px} \cdot Z}{f}
$$ 

where $Z$ is the height of the drone in métre with respect to the landing pad and can be calculated as:

$$
Z = \frac{f\,M}{m}
$$ 

where $M$ is the size of one side of marker in metre and $m$ is the size of that side in pixels in the image .

At 10 Hz, the landing algorithm estimates the horizontal offset $\text{offset}_m$ and the height of the drone $Z$ and corrects the offset for the drone's tilt (roll and pitch, see tilt compensation below). It then sends velocity commands to regulate the horizontal offset and lets the drone descend only when a funnel condition is met.

The controller has a state machine depending on different conditions. The state machine contains the following states : LOST, DESCENDING, CENTERING, FINAL

* **LOST**: The last offset received from the marker detector is outdated which can occur either because of communication problem or the detector being unable to detect the marker. The controller will send a zero velocity command at first, then if lost for more than 2 seconds, it climbs the drone until 8m in order to recover the marker. 
* **DESCENDING**: The drone is centered enough for a given height. A descent funnel is used to calculate a tolerance .If the horizontal error is below this tolerance (higher tolerance for a higher height), the drone descends at a given $vz$ (here 1 m/sec)
* **CENTERING**: The drone is not centered enough for a given height. The controller sends a 0 $vz$ while sending horizontal velocity commands 
* **FINAL**: When the drone's height becomes below `final_height`=2m where the drone camera no longer have the marker fully in view, the controller finishes the landing by sending once the command mode LAND to the drone. This mode of arducopter just lands the drone by keeping the last horizontal positon. 
The algorithm sends a velocity command in the body frame of the drone  which is aligned to the current heading of the drone (+X: forward, +Y; right, +Z: down):

$$
\begin{aligned}
vx &= -\,\text{offset}_{m,y} \cdot k_p \\
vy &= \text{offset}_{m,x} \cdot k_p \\
vz &= 1 \text{ (DESCENDING) or } 0 \text{ (CENTERING)}
\end{aligned}
$$
#### Tilt compensation
When the drone tilts (roll, pitch or both), the camera axis is no longer vertical, so the marker shifts in the image even when the drone is exactly above the pad. A tilt $\theta$ at a height $h$ shifts the marker by about:

$$
\Delta = h \cdot \tan\theta
$$

The shift grows with the height. It also creates a feedback loop: the controller commands a velocity, the drone tilts to execute it, the tilt makes the marker appear off-centre, and the controller reads this as additional error. At high gain this made the drone oscillate. To remove the effect, the offset is corrected before the control law, using the roll, pitch and height of the drone from the autopilot:

$$
\begin{aligned}
\text{offset}_{m,x} &\leftarrow \text{offset}_{m,x} - h \cdot \tan(\text{roll}) \\
\text{offset}_{m,y} &\leftarrow \text{offset}_{m,y} - h \cdot \tan(\text{pitch}) \\
\end{aligned}
$$

With this correction, $k_p$ could be raised to 0.3 at 30 m without oscillation. 
Before it, $k_p$ had to be kept at 0.1 at that height to avoid oscillation which made the drone react slowly to the error.


### Launching 

Prerequisites: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, ArduPilot (4.7 or later) with ardupilot_gazebo, and the Python packages (numpy<2, pandas, opencv, pymavlink).

* For a single run, launch.sh starts, in tmux windows, Gazebo, ArduPilot SITL, the ROS–Gazebo bridge and the marker detector. From the repository root, run:

```
./scripts/launch.sh
```
Wait until sitl is ready and then on another terminal:

```
source ~/venv-landing/bin/activate
python3 scripts/run_one.py --run_id=000 --approach_alt=30 --offset=10 --angle_deg=90
```
To stop simulation : 

```
./scripts/stop.sh
```

* For a batch, set the altitudes and number of runs in run_batch.py and then run:

```
source ~/venv-landing/bin/activate
python3 scripts/run_batch.py
```

### Results

### Limits