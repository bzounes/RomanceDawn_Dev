import pandas as pd
import numpy as np
import seaborn
import os

source = "data/Active/LED_Map"
output = "client"

def main():
    #load in the data
    folders = os.listdir(source)
    sel = [f for f in folders if "LED_Map" in f]
    #iterate through datasets
    df_list = []
    counter = 0
    for s in sel:
        path = os.path.join(source,s)
        files = os.listdir(path)
        for f in files:
            fname = f.strip(".csv")
            led_id = fname.split("_")[2]
            df = pd.read_csv(os.path.join(path, f), index_col = False, usecols=lambda col: col.strip() != '' and not col.startswith('Unnamed:'))
            df["Dataset"] = counter
            df["LED"] = led_id
            df_list.append(df)
            #print(df)
        counter += 1
    dfm = pd.concat(df_list).reset_index(drop = True)
    dfm = dfm.astype({"LED":int})
    #dfm.to_csv("gravity_map_concat.csv", index = False)
    df_mean = dfm.groupby("LED")[["ax","ay","az"]].mean().reset_index()
    df_std = dfm.groupby("LED")[["ax","ay","az"]].std().reset_index()
    df_mean = df_mean.rename(columns = {"ax":"ax_mean", "ay":"ay_mean","az":"az_mean"})
    df_std = df_std.rename(columns = {"ax":"ax_std", "ay":"ay_std","az":"az_std"})
    df2 = df_mean.merge(df_std, how = "outer")
    ax_max = df2.groupby("LED")[["ax_mean","ax_std"]].apply(lambda x: x.ax_mean + 2*x.ax_std).reset_index().drop(columns = ["level_1"]).rename(columns = {0:"ax_max"})
    ax_min = df2.groupby("LED")[["ax_mean","ax_std"]].apply(lambda x: x.ax_mean - 2*x.ax_std).reset_index().drop(columns = ["level_1"]).rename(columns = {0:"ax_min"})
    ay_max = df2.groupby("LED")[["ay_mean","ay_std"]].apply(lambda x: x.ay_mean + 2*x.ay_std).reset_index().drop(columns = ["level_1"]).rename(columns = {0:"ay_max"})
    ay_min = df2.groupby("LED")[["ay_mean","ay_std"]].apply(lambda x: x.ay_mean - 2*x.ay_std).reset_index().drop(columns = ["level_1"]).rename(columns = {0:"ay_min"})
    az_max = df2.groupby("LED")[["az_mean","az_std"]].apply(lambda x: x.az_mean + 2*x.az_std).reset_index().drop(columns = ["level_1"]).rename(columns = {0:"az_max"})
    az_min = df2.groupby("LED")[["az_mean","az_std"]].apply(lambda x: x.az_mean - 2*x.az_std).reset_index().drop(columns = ["level_1"]).rename(columns = {0:"az_min"})
    df3 = df2.merge(ax_max.merge(ax_min.merge(ay_max.merge(ay_min.merge(az_max.merge(az_min))))))
    df3.to_csv(os.path.join(output,"LED_map.csv"), index = False)


if __name__ == "__main__":
    main()