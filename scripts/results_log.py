import pandas as pd


def append_run(csv_path, row_dict):
    try:
        df = pd.read_csv(csv_path)
    except pd.errors.EmptyDataError:
        df = pd.DataFrame()
    new_row = pd.DataFrame(row_dict, index=[0])
    df = pd.concat([df, new_row], ignore_index=True)
    df.to_csv(csv_path, index=False)
