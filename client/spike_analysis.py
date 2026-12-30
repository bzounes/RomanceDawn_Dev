import pandas as pd
import numpy as np
import seaborn as sns
import matplotlib.pyplot as plt
import os

src_dir = r"data/Active/Single_Tap"

#tuning parameters
jrk_thresh_1 = 0.45
jrk_thresh_2 = 0.25
bthresh = 0
avg_win = 5
min_dur_1 = 24000
min_dur_2 = 24000
max_dur_1 = 65000
max_dur_2 = 65000
train_del = 300000

def SpikeDetection(df):
    #itterate through trace and detect how many spikes exceed and return bellow threshold
    count = 0
    spike_ranges = [] #2d array to store start and end of each spike
    in_spike = False
    in_train = False
    thrs = jrk_thresh_1
    tol = bthresh
    min_dur = min_dur_1
    max_dur = max_dur_1
    dur_list = []
    jrk_list = []
    jrk_min =[]
    trn_list = []
    for jerk, time in zip(df["jerk_avg"], df["time"]):
        if count > 0:
            thrs = jrk_thresh_2
            min_dur = min_dur_2
            max_dur = max_dur_2
        if jerk > thrs and not in_spike:
            in_spike = True
            start = time
            if (count > 0):
                trn_list.append(start - end)
            bcount = 0
        elif jerk <= thrs and in_spike:
            bcount += 1
            if bcount > bthresh:
                end = time
                if (end - start >= min_dur and end-start < max_dur):  
                    count += 1
                    dur_list.append(end - start)
                    in_train = True
                    jrk_min.append(np.min(jrk_list))
                in_spike = False
                jrk_list = []
        elif jerk > thrs and in_spike:
            bcount = 0
        if (not in_spike and in_train):
            if time - end > train_del:
                max_len = max([len(jrk_min), len(trn_list), len(dur_list)])
                while len(jrk_min) < max_len:
                    jrk_min.append(-1)
                while len(dur_list) < max_len:
                    dur_list.append(-1)
                while len(trn_list) < max_len:
                    trn_list.append(-1)
                df = pd.DataFrame({
                    "min_jrk" : jrk_min,
                    "spike_dur" : dur_list,
                    "train_dur" : trn_list
                })
                
                in_train = False
        if (in_spike):
            jrk_list.append(jerk)

    return df

def main():
    files = os.listdir(src_dir)
    #filter for .csvs
    files = [f for f in files if ".csv" in f]
    df_list = []
    master_list = []
    dur_list = []
    file_count = len(files)
    #set for expected spikes
    expected_spikes = 2

    for f in files:
        print(f)
        df = pd.read_csv(os.path.join(src_dir, f))
        df["file"] = f
        df["dt"] = df["ts"].diff()
        df["amag"] = np.sqrt(df["ax"]**2 + df["ay"]**2 + df["az"]**2)
        df["jerk"] = abs(df["amag"].diff())
        df["jerk_avg"] = df["jerk"].rolling(window=avg_win).mean()
        baseline = df["jerk"].mean()
        df["jerk_norm"] = df["jerk"] - baseline
        df["time"] = df["dt"].groupby(df["file"]).cumsum()
        master_list.append(df)
        #isolate spikes only
        spikes = SpikeDetection(df)
        spikes["file"] = f
        df_list.append(spikes)

        """
        count = 0
        start = 0
        for s in spike_ranges:
            #isolate raw trace from df
            dft = df.iloc[(s[0] - 10):s[1] + 21]
            #calculate duration
            dftt = df.iloc[s[0]:s[1]]
            sdur = dftt["time"].max() - dftt["time"].min()
            dft["count"] = count
            #normalize time
            if count == 0:
                start = dft["time"].min()
            dft["time_normal"] = dft["time"] - start
            #append to array
            if (sdur >= sdur_min):
                df_list.append(dft)
                dur_list.append([count, sdur, f])
            count+=1
    #make into one df
    dfs = pd.concat(df_list).reset_index(drop = True)
    print(dfs)
    #print spikes detected per file
    spikes = dfs.groupby("file").apply(lambda x: len(x["count"].unique()))
    #plot spikes
    dfd = pd.DataFrame(dur_list, columns = ["count", "duration", "file"])
    print(dfd)
    valid = len(dfd.query("count < @expected_spikes")) - (len(dfd.query("count >= @expected_spikes")))
    print(f"Valid detection in {valid} of {file_count} ({valid/file_count}) %)")
    sns.lineplot(data = dfs, x = "time_normal", y="jerk_avg", hue = "file")
    plt.show()
    """
    dfout = pd.concat(df_list)
    dfout = dfout.query("min_jrk != -1").query("spike_dur != -1")
    dfout = dfout.reset_index().rename(columns = {"index":"count"})
    dfout = dfout.query("count < 5")
    dfsum = dfout.groupby(["count"])[["min_jrk","spike_dur","train_dur"]].quantile([0.05,0.25,0.5,0.75,0.95])
    print(dfsum)

if __name__ == "__main__":
    main()