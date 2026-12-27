import subprocess
import json
import numpy as np
import pandas as pd
import datetime

def position_of(pose):
    x = pose["position"].get("x", 0.0)
    y = pose["position"].get("y", 0.0)
    z = pose["position"].get("z", 0.0)

    return np.asarray([x,y,z])

def get_poses(model_name1, model_name2):
    result = subprocess.run(
        ["gz", "topic", "-e", "-n", "1", "-t", "/world/landing_world/pose/info", "--json-output"],
        capture_output=True,
        text=True,
        timeout=5
    )

    if result.returncode != 0:
        raise RuntimeError(result.stderr)

    data= json.loads(result.stdout)
    for pose in data["pose"]:
        if pose["name"] == model_name1:
            model_pose1 = position_of(pose)
        elif pose["name"] == model_name2:
            model_pose2 = position_of(pose)

    return {model_name1: model_pose1, model_name2: model_pose2}

def get_error(poses):
    diff_poses = poses["iris_landing"] - poses["landing_pad"]
    return np.linalg.norm(diff_poses[:2])


if __name__ == "__main__":
    model_name1 = "iris_landing"
    model_name2 = "landing_pad"
    poses = get_poses(model_name1, model_name2)
    error = get_error(poses)


    try:
        df = pd.read_csv("results/runs.csv")
    except pd.errors.EmptyDataError:
        df = pd.DataFrame()
    new_row = pd.DataFrame({"run_id": datetime.datetime.now().strftime("%Y%m%d_%H%M%S"),"landing_error":error}, index=[0])
    df = pd.concat([df, new_row], ignore_index=True)
    df.to_csv("results/runs.csv", index=False)
