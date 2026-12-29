import os
import numpy as np
import pandas as pd
import subprocess
import signal
import time

from pathlib import Path

PROJECT = os.path.expanduser("~/Desktop/ws/drone_landing_sim")
csv_path =  os.path.join(PROJECT, "results", "conditions.csv")

altitudes = np.asarray([10,20,30,40])
n_per_altitude = 4


ROS="source /opt/ros/jazzy/setup.bash"
ROS_ENV = f"{ROS} && "
WORLD = os.path.join(PROJECT, "worlds", "landing_world.sdf")
IMAGE_TOPIC="/world/landing_world/model/iris_landing/link/camera_link/sensor/camera/image"
VENV="source ~/venv-landing/bin/activate"
LANDING_ENV = (f"{ROS} && {VENV} && cd {PROJECT} && ")

def build_conditions(seed):
    run_conditions = []
    rng = np.random.default_rng(seed)
    for alt in altitudes:
        for i in range (n_per_altitude):
            offset_max = 0.4*alt-0.75
            offset = rng.uniform(0.1*alt, offset_max)
            angle_deg = rng.uniform(0,360)
            run_conditions.append({"approach_alt":alt, "offset": offset, "angle_deg": angle_deg})

    rng.shuffle(run_conditions)
    for i, cond in enumerate(run_conditions):
        cond["run_id"] = f"run_{i:03d}"
    pd.DataFrame(run_conditions).to_csv(csv_path, index=False)
    return run_conditions

def start(name, env, command):
    log_file = Path(PROJECT)/"logs"/f"{name}.log"
    log_file.parent.mkdir(parents=True, exist_ok=True)
    log = open(log_file, "w")
    return subprocess.Popen(["bash", "-c", env + command],stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
def start_long_lived():
    procs = []
    # gazebo
    procs.append(start("gazebo", ROS_ENV, f"gz sim -v4 -r {WORLD}"))
    time.sleep(12)
    # sitl
    sitl_cmd = f"cd ~/Desktop/ws/ardupilot/ArduCopter && sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --console --map --out=udp:127.0.0.1:14551 --out=udp:127.0.0.1:14552 --out=udp:127.0.0.1:14553"
    procs.append(start("sitl", "", sitl_cmd))
    # ros gz bridge
    procs.append(start("bridge", ROS_ENV, f"ros2 run ros_gz_bridge parameter_bridge \"{IMAGE_TOPIC}@sensor_msgs/msg/Image[gz.msgs.Image\"" ))
    # marker detector
    procs.append(start("detector", LANDING_ENV, f"python3 src/detect_marker.py"))
    time.sleep(30)

    return procs


def stop_long_lived(procs):
    for proc in procs:
        if proc.poll() is None:              # still running
            os.killpg(proc.pid, signal.SIGTERM)
        subprocess.run(["pkill", "-s", str(proc.pid)])
    time.sleep(3)
    for pattern in ["gz sim", "sim_vehicle.py", "arducopter", "mavproxy", "ros_gz_bridge", "detect_marker"]:
        subprocess.run(["pkill", "-f", pattern])
    time.sleep(5)

def run_one(cond):
    log_file = Path(PROJECT)/"logs"/str(cond["run_id"])/"run_one.log"
    log_file.parent.mkdir(parents=True, exist_ok=True)
    log = open(log_file, "w")
    command = f"python3 -u scripts/run_one.py --run_id {cond["run_id"]} --approach_alt {cond["approach_alt"]} --offset {cond["offset"]} --angle_deg {cond["angle_deg"]}"
    proc = subprocess.Popen(["bash", "-c", LANDING_ENV + command],stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    try:
        proc.wait(timeout=240)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM)    # kill the whole group, as in run_one.py
        proc.wait()
        log.close()
        return 1
    log.close()
    return proc.returncode

if __name__ == '__main__':
    conditions = build_conditions(42)

    procs = start_long_lived()

    try:
        for i, cond in enumerate(conditions):
            code = run_one(cond)
            if code !=0:
                stop_long_lived(procs)
                time.sleep(30)
                procs = start_long_lived()
            print(f"{cond['run_id']} done, exit code {code}")
    finally:
        stop_long_lived(procs)