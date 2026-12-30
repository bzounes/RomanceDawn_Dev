import pandas as pd
import numpy as np
import seaborn as sns
import matplotlib.pyplot as plt
import os

src_dir = r"data/Carrying_Pilot"

def SpikeDetection(df, threshold=1):
    #itterate through trace and detect how many spikes exceed and return bellow threshold
    count = 0
    spike_ranges = [] #2d array to store start and end of each spike
    in_spike = False
    for i, jerk in enumerate(df["jerk"]):
        if jerk > threshold and not in_spike:
            in_spike = True
            start = i
        elif jerk <= threshold and in_spike:
            in_spike = False
            end = i
            spike_ranges.append((start, end))
            count += 1
    #format into dataframe
    spike_df = pd.DataFrame(spike_ranges, columns=["start", "end"])
    return spike_df

def main():
    files = os.listdir(src_dir)
    df_list = []
    for f in files:
        df = pd.read_csv(os.path.join(src_dir, f))
        df["file"] = f
        df["dt"] = df["ts"].diff()
        df["amag"] = np.sqrt(df["ax"]**2 + df["ay"]**2 + df["az"]**2)
        df["jerk"] = abs(df["amag"].diff())
        df["duration"] = df["dt"].groupby(df["file"]).cumsum()
        df_list.append(df)
    df = pd.concat(df_list).reset_index(drop=True)
    dfs = df.groupby("file")[["jerk", "duration"]].apply(lambda x: SpikeDetection(x, 0.55)).reset_index().rename(columns={"level_1": "count"})
    #isloate the traces from df based on detected spikes with spike count number
    spike_list =[]
    for i in dfs.iterrows():
        file = i[1]["file"]
        start = i[1]["start"]
        end = i[1]["end"]
        df_temp = df.query("file == @file").reset_index(drop=True).iloc[start:end+1]
        df_temp["spike_count"] = i[1]["count"]
        #filter by duration of spike
        spike_duration = df_temp["duration"].max() - df_temp["duration"].min()
        print(spike_duration)
        if spike_duration > 10000:  # example threshold for minimum spike duration
            df_temp["duration_norm"] = df_temp["duration"] - df_temp["duration"].min()
            spike_list.append(df_temp)
            print("added")
    spike_df = pd.concat(spike_list).reset_index(drop=True)
    print(spike_df)
    #generate summary statistics for spike magnitude and duration
    summary_stats = spike_df.groupby("file").agg(
        spike_count=("spike_count", "nunique"),
        mean_jerk=("jerk", "mean"),
        max_jerk=("jerk", "max"),
        max_duration=("duration_norm", "max")
    ).reset_index()
    print(summary_stats)
    """
    #plot the spikes
    for file in spike_df["file"].unique():
        df_temp = spike_df.query("file == @file")
        plt.figure()
        sns.lineplot(x="duration_norm", y="jerk", data=df_temp, hue = "spike_count")
        plt.title(f"{file} - Spikes")
        plt.show()
    """




    

    


if __name__ == "__main__":
    main()