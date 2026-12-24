# Drone landing on a moving car simulation (Ardupilot SITL, Gazebo Harmonic, ROS 2 Jazzy)

Launch gz simulation: 
```
gz sim -v4 -r ~/Desktop/ws/drone_landing_sim/worlds/landing_world.sdf
```

Launch SITL:

```
sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --map --console
```