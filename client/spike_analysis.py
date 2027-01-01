import pandas as pd
import numpy as np
import seaborn as sns
import matplotlib.pyplot as plt
import os

src_dir = r"data/Active/Set_Down"

"""
jrk_thresh_1 = 0.3
jrk_thresh_2 = 0.25
bthresh = 0
avg_win = 5
min_dur_1 = 20000
min_dur_2 = 24000
max_dur_1 = 100000
max_dur_2 = 65000
train_del = 300000

jrk_thresh_1_range = [0.05, 1.5, 0.05]  #start, end, step size
jrk_thresh_2_range = [0.05, 1.5, 0.05]
bthresh_range = [0, 5, 1]
avg_win_range = [0, 10, 1]
min_dur_1_range = [5000, 60000, 5000]
min_dur_2_range = [5000, 60000, 5000]
max_dur_1_range = [5000, 60000, 5000] #adds to min duration
max_dur_2_range = [5000, 60000, 5000]
train_del_range = [75000, 500000, 25000]
"""
# Copies RD's spike detection algorithm to verify paramaters
def SpikeDetection(df, jrk_thresh_1, jrk_thresh_2, bthresh, min_dur_1, min_dur_2, max_dur_1, max_dur_2, min_del, train_del):
    #itterate through trace and detect how many spikes exceed and return bellow threshold
    count = 0
    spike_ranges = [] #2d array to store start and end of each spike
    in_spike = False
    in_train = False
    thrs = jrk_thresh_1
    tol = bthresh
    min_dur = min_dur_1
    max_dur = max_dur_1
    spike_list = []
    spike_ranges = []
    for jerk, time in zip(df["jerk_avg"], df["time"]):
        if count > 0:
            thrs = jrk_thresh_2
            min_dur = min_dur_2
            max_dur = max_dur_2
        if jerk > thrs and not in_spike:
            #print("spike rising")
            if (count > 0):
                if (time - end >= min_del):
                    in_spike = True
                    start = time
                    spike_ranges.append(time)
                    bcount = 0 
            else:
                in_spike = True
                start = time
                spike_ranges.append(time)
                bcount = 0
        elif jerk <= thrs and in_spike:
            bcount += 1
            if bcount > bthresh:
                end = time
                #print("spike fell")
                spike_ranges.append(time)
                if (end - start >= min_dur and end-start < max_dur): 
                    spike_ranges.append(count)
                    spike_list.append(spike_ranges) 
                    count += 1
                    in_train = True
                    #print("counting spike")
                else:
                    print(f"Discaring spike - duration: {end-start}")
                #discard spike tracing
                spike_ranges = []
                in_spike = False
        elif jerk > thrs and in_spike:
            bcount = 0
        if (not in_spike and in_train):
            if time - end > train_del:
                in_train = False
    df = pd.DataFrame(spike_list, columns=["Start","End","ID"])
    return df

def main():
    avg_win = 5
    files = os.listdir(src_dir)
    #filter for .csvs
    files = [f for f in files if ".csv" in f]
    df_list = []
    dfs_list = []
    file_list = []
    expected = len(files)
    expected_spikes = 1
    #load in all data to one dataframe
    for f in files:
        dff = pd.read_csv(os.path.join(src_dir, f))
        dff["file"] = f
        file_list.append(dff)
    dfile = pd.concat(file_list).reset_index(drop = True)
    # load in and isolate the spikes
    for f in files:
        df = dfile.query("file == @f")
        df["amag"] = np.sqrt(df["ax"]**2 + df["ay"]**2 + df["az"]**2)
        df["gmag"] = np.sqrt(df["gx"]**2 + df["gy"]**2 + df["gz"]**2)
        df["jerk"] = abs(df["amag"].diff())
        df["jerk_avg"] = df["jerk"].rolling(window=avg_win).mean()
        dfa = df.query("gmag <= 321.743").query("amag >= 1.311") #where spikes are likely to exist
        dfa["dt"] = dfa["ts"].diff()
        #check for discontinuties where dt > stepsize (6000 for saftey)
        dfa["discon"] = dfa["dt"] > 6000
        dfa["spike"] = dfa["discon"].cumsum()
        dfa.loc[dfa["discon"],"dt"] = 0
        dfa["time"] = dfa.groupby("spike")["dt"].cumsum()
        dfa = dfa.fillna(0)
        # dfa["time"] = dfa["dt"].cumsum() 
        #print(dfa)
        #check for discontinuities 
        df["dt"] = df["ts"].diff()
        #dfa = dfa.query("time < 100000")
        df["time"] = df["dt"].cumsum()
        dfs_list.append(dfa)
        df_list.append(df)

    dfout = pd.concat(dfs_list).reset_index(drop = True)
    dfs = dfout.groupby(["file","spike"]).agg(
        jmean = ("jerk_avg","mean"),
        j95 = ("jerk_avg", lambda x: x.quantile(0.95)),
        j05 = ("jerk_avg", lambda x: x.quantile(0.1)),
        jmax = ("jerk_avg", "max"),
        dur = ("time","sum")
    )
    #print(len(dfout["file"].unique()))
    print(dfs)
    dfss = dfs.groupby("spike").agg(
        jmean = ("jmean","mean"),
        jmax = ("j95", "mean"),
        jmin = ("j05", "mean"),
        dur = ("dur","mean"),
        dur95 = ("dur", lambda x: x.quantile(0.95)),
        dur05 = ("dur", lambda x: x.quantile(0.1))

    )
    print(dfss)
    #at this point spikes have been analyzed time to see if we can detect the spikes
    df = pd.concat(df_list).reset_index(drop = True)
    dfd = df.groupby("file").apply(lambda x: SpikeDetection(x, 0.266191,0.466191, 4, 24951.1, 24951.1,120000, 101786, 174938.6, 377773.85)).reset_index().rename(columns = {"level_1":"count"})
    dfd["duration"] = dfd["End"] - dfd["Start"]
    """
    dfdelay = dfd.groupby("file")[["Start","End"]].apply(lambda x: x["Start"].iloc[1] - x["End"].iloc[0]).reset_index().rename(columns = {0:"delay"})
    dftrain = dfd.groupby("file")[["Start","End"]].apply(lambda x: x["End"].iloc[1] - x["Start"].iloc[0]).reset_index().rename(columns = {0:"train_duration"})
    dfdur = dfdelay.merge(dftrain)
    dfdsum = dfdur.groupby(lambda _: "all").agg(
        del95 = ("delay", lambda x: x.quantile(0.95)),
        del05 = ("delay", lambda x: x.quantile(0.1)),
        dur95 = ("train_duration", lambda x: x.quantile(0.95)),
        dur05 = ("train_duration", lambda x: x.quantile(0.1)),
    )

    print(dfdsum)
    """
    print(dfd)
    print(f"Single Taps: {len(dfd.query('count == 0'))} Double Taps: {len(dfd.query('count == 1'))}")
    #missing = [f for f in df["file"].unique() if f not in dfd["file"].unique()]
    #print(missing)
    #sns.lineplot(data = df.query("file == 'Double_Tap_5.csv'"), x = "time", y = "amag", hue = "file")
    #sns.lineplot(data = df[df["file"].isin(missing)], x = "time", y = "jerk_avg", hue = "file")
    #sns.lineplot(data = df[df["file"].isin(["Set_Down_17.csv"])], x = "time", y = "jerk_avg", hue = "file")
    #plt.show()
    """
    df2 = dfout.query("ID < @expected_spikes")
    valid = len(df2)
    rate = valid/expected
    print(f"Valid detection on {valid} attempts of {expected} ({100*rate}%) - {jrk_thresh_1}, {jrk_thresh_2}, {bthresh}, {avg_win}, {min_dur_1}, {min_dur_2}, {min_dur_1 + max_dur_1}, {min_dur_2 + max_dur_2}, {train_del}")
    outlist = [valid, expected, rate, expected_spikes, jrk_thresh_1, jrk_thresh_2, bthresh, avg_win, min_dur_1, min_dur_2, min_dur_1 + max_dur_1, min_dur_2 + max_dur_2, train_del]
    df_master.append(outlist)
    df_list = []
    #analysis complete, create a master data frame
    dfm = pd.concat(df_master).reset_index(drop = True)
    dfm.to_csv(r"client/single_spike_analysis.csv", index = False)
    """

if __name__ == "__main__":
    main()