import json
from pathlib import Path
from typing import List
import matplotlib.pyplot as plt
import pandas as pd
import numpy as np
import folium
R_earth = 6371000.0

def load_jsonl(path: Path) -> pd.DataFrame:
    rows: List[str] = []
    
    with open(path.as_posix(), "r") as f:
        for line in f:
            line=line.strip()
            if not line:
                continue
            rows.append(json.loads(line))
            
        return pd.DataFrame(rows)

def harversine(lat1: float, lon1: float, lat2: float, lon2:float) -> float:
    lat1 = np.deg2rad(lat1)
    lon1 = np.deg2rad(lon1)
    lat2 = np.deg2rad(lat2)
    lon2 = np.deg2rad(lon2)
    dlat = lat2 - lat1
    dlon = lon2 - lon1
    a = np.sin(dlat / 2) ** 2 + np.cos(lat1) * np.cos(lat2) * np.sin(dlon / 2) ** 2
    return 2 * R_earth * np.arcsin(np.sqrt(a))  

def main() -> None:
    gps_sim_path = Path.cwd().joinpath("resources/output/gps_simulation.jsonl")
    snapp_path = Path.cwd().joinpath("resources/output/snapping_tool.jsonl")

    gps_sim_data = load_jsonl(gps_sim_path)
    snapp_data = load_jsonl(snapp_path)

    print(f"Before dropping ambiguity: {len(snapp_data)}")
    snapp_data = snapp_data[snapp_data["amb"] == True]
    print(f"After dropping ambiguity: {len(snapp_data)}")

    com_data: pd.DataFrame = pd.merge(left=gps_sim_data, right=snapp_data, on="ts_unix_ns", how="inner") # type: ignore
    
    com_data["ape_gps_m"] = harversine(
        com_data["lat"],        # type: ignore
        com_data["lon"],        # type: ignore
        com_data["lat_true"],   # type: ignore
        com_data["lon_true"],   # type: ignore
    )
    
    com_data["ape_snap_m"] = harversine(
        com_data["snap_lat"], # type: ignore
        com_data["snap_lon"], # type: ignore
        com_data["lat_true"], # type: ignore
        com_data["lon_true"], # type: ignore
    )

    com_data["trace_R"] = com_data["rxx"] + com_data["ryy"]
    det = (com_data["rxx"]*com_data["ryy"] - com_data["rxy"]*com_data["rxy"]).clip(lower=0) # type: ignore
    com_data["sqrt_det_R"] = np.sqrt(det)
    com_data["sigma_pred"] = np.sqrt(com_data["trace_R"] / 2.0)

    print(com_data)

    valid = com_data[["sqrt_det_R","ape_snap_m", "ape_gps_m"]].dropna() # type: ignore
    bins = np.quantile(valid["sqrt_det_R"], [0, .2, .4, .6, .8, 1.0])
    bins = np.unique(bins)
    cats = pd.cut(valid["sqrt_det_R"], bins=bins, include_lowest=True) # type: ignore
    groups_snap = [valid.loc[cats == c, "ape_snap_m"].to_numpy() for c in cats.cat.categories] # type: ignore
    groups_gps  = [valid.loc[cats == c, "ape_gps_m"].to_numpy()  for c in cats.cat.categories] # type: ignore


    plt.figure() # type: ignore
    pos1 = np.arange(1, len(groups_snap) + 1) # type: ignore
    pos2 = pos1 + 0.30  # offset for side-by-side

    bp1 = plt.boxplot(groups_snap, positions=pos1, widths=0.25, showfliers=False, patch_artist=True) # type: ignore
    bp2 = plt.boxplot(groups_gps,  positions=pos2, widths=0.25, showfliers=False, patch_artist=True) # type: ignore

    for b in bp1["boxes"]:      # type: ignore
        b.set_facecolor("C0")   # type: ignore
    for b in bp2["boxes"]:      # type: ignore
        b.set_facecolor("C2")   # type: ignore

    plt.xticks(pos1 + 0.15, [f"Q{i+1}" for i in range(len(groups_snap))]) # type: ignore
    plt.xlabel("Uncertainty bin (sqrt(det(Rxy)) quantiles; low → high)") # type: ignore
    plt.ylabel("APE (m)") # type: ignore
    plt.title("APE vs predicted uncertainty: Snap vs GPS baseline") # type: ignore
    h1 = plt.Line2D([0],[0], color="C0", lw=8) # type: ignore
    h2 = plt.Line2D([0],[0], color="C2", lw=8) # type: ignore
    plt.legend([h1, h2], ["Snap APE", "GPS APE"], frameon=False) # type: ignore
    plt.tight_layout()
    plt.show() # type: ignore

    # plt.figure()
    # plt.plot(com_data["lon_true"], com_data["lat_true"], label="Truth")
    # # plt.plot(com_data["lon"], com_data["lat"], label="GPS")
    # plt.plot(com_data["snap_lon"], com_data["snap_lat"], label="Snap")
    # plt.xlabel("Longitude")
    # plt.ylabel("Latitude")
    # plt.title("Trajectory overlay (no basemap)")
    # plt.legend()
    # plt.tight_layout()
    # plt.show()

    center = [float(com_data["lat_true"].iloc[0]), float(com_data["lon_true"].iloc[0])]
    m = folium.Map(location=center, zoom_start=18, tiles="OpenStreetMap")

    fg_truth = folium.FeatureGroup(name="Truth (lat_true/lon_true)", show=True)
    fg_gps   = folium.FeatureGroup(name="GPS noisy (lat/lon)", show=True)
    fg_snap  = folium.FeatureGroup(name="Snap (snap_lat/snap_lon)", show=True)
    fg_links = folium.FeatureGroup(name="Links: GPS → Snap", show=False)

    # Draw polylines for the trajectories (optional, but very helpful)
    truth_line = list(zip(com_data["lat_true"].astype(float), com_data["lon_true"].astype(float)))
    gps_line   = list(zip(com_data["lat"].astype(float),      com_data["lon"].astype(float)))
    snap_line  = list(zip(com_data["snap_lat"].astype(float), com_data["snap_lon"].astype(float)))

    folium.PolyLine(truth_line, weight=4, opacity=0.8, tooltip="Truth").add_to(fg_truth)
    folium.PolyLine(gps_line,   weight=2, opacity=0.8, tooltip="GPS").add_to(fg_gps)
    folium.PolyLine(snap_line,  weight=2, opacity=0.8, tooltip="Snap").add_to(fg_snap)

    # Add point markers (downsample if you have many points)
    step = max(len(com_data) // 300, 1)  # limit to ~300 points for responsiveness

    for i, row in com_data.iloc[::step].iterrows():
        lat_t, lon_t = float(row["lat_true"]), float(row["lon_true"])
        lat_g, lon_g = float(row["lat"]),      float(row["lon"])
        lat_s, lon_s = float(row["snap_lat"]), float(row["snap_lon"])

        folium.CircleMarker([lat_t, lon_t], radius=3, fill=True,
                            tooltip=f"Truth ts={row['ts_unix_ns']}").add_to(fg_truth)

        folium.CircleMarker([lat_g, lon_g], radius=3, fill=True,
                            tooltip=f"GPS ts={row['ts_unix_ns']}").add_to(fg_gps)

        folium.CircleMarker([lat_s, lon_s], radius=3, fill=True,
                            tooltip=f"Snap ts={row['ts_unix_ns']}").add_to(fg_snap)

        # Optional: visualize correction vectors
        folium.PolyLine([(lat_g, lon_g), (lat_s, lon_s)], weight=1, opacity=0.6).add_to(fg_links)

    fg_truth.add_to(m)
    fg_gps.add_to(m)
    fg_snap.add_to(m)
    fg_links.add_to(m)

    folium.LayerControl(collapsed=False).add_to(m)

    out = Path.cwd() / "resources/output/compare_map.html"
    m.save(str(out))
    print(f"Wrote {out}")

if __name__ == "__main__":
    import sys
    
    sys.exit(main())