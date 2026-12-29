import os
import subprocess
import time
import signal
import argparse
import sys

from pathlib import Path
from results_log import append_run

PROJECT = os.path.expanduser("~/Desktop/ws/drone_landing_sim")
ENV = ("source /opt/ros/jazzy/setup.bash && "
       "source ~/venv-landing/bin/activate && "
       f"cd {PROJECT} && ")

csv_path =  os.path.join(PROJECT, "results", "runs.csv")

def start(run_id, name, command):
    log_file = Path(PROJECT)/"logs"/str(run_id)/f"{name}.log"
    log_file.parent.mkdir(parents=True, exist_ok=True)
    log = open(log_file, "w")
    return subprocess.Popen(["bash", "-c", ENV + command],stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

def write_failure(run_id, approach_alt, offset_m):
    row_dict={"run_id": run_id,"approach_alt":approach_alt, "offset": offset_m, "error":"", "status": "timeout" }
    append_run(csv_path, row_dict)

def stop(proc):
    if proc.poll() is None:              # still running
        os.killpg(proc.pid, signal.SIGTERM)

def main(run_id, approach_alt, offset_m, angle_deg):
    signal.signal(signal.SIGTERM, lambda *a: sys.exit(1))
    procs = []
    exit_code = 1

    try:
        for pattern in ["landing_controller", "landing_logger", "start_run.py"]:
            subprocess.run(["pkill", "-f", pattern])
        time.sleep(1)
        logger = start(run_id, "logger", f"python3 -u src/landing_logger.py --run_id {run_id} --approach_alt {approach_alt} --offset {offset_m}")
        procs.append(logger)

        controller = start(run_id, "controller", f"python3 -u src/landing_controller.py")
        procs.append(controller)

        time.sleep(3)

        drone_starter = start(run_id, "drone_starter", f"python3 -u src/start_run.py --takeoff_height {approach_alt} --offset {offset_m} --orientation {angle_deg}")
        procs.append(drone_starter)


        try:
            logger.wait(timeout=240)
            exit_code=0
        except subprocess.TimeoutExpired:
            write_failure(run_id, approach_alt, offset_m)
    finally:
        for p in procs:
            stop(p)

    return exit_code



if __name__ == '__main__':
    parser = argparse.ArgumentParser(description="Drone starter")
    parser.add_argument("--run_id", required=True, type=str)
    parser.add_argument("--offset", required=True, type=float)
    parser.add_argument("--approach_alt", required=True, type=float)
    parser.add_argument("--angle_deg", required=True, type=float)
    args = parser.parse_args()



    main(args.run_id, args.approach_alt, args.offset,args.angle_deg)
