import time
import pandas as pd
import numpy as np
import neurokit2 as nk
from influxdb_client import InfluxDBClient, Point
from influxdb_client.client.write_api import SYNCHRONOUS

# InfluxDB configuration
INFLUX_URL = "http://localhost:8086"
TOKEN = 'A70C31C7933858A3C27B087DD38C917E'
ORG = 'BiozHealthScanner'
BUCKET = 'sensorData'

# Create InfluxDB client, query and write APIs
client = InfluxDBClient(url=INFLUX_URL, token=TOKEN, org=ORG)
query_api = client.query_api()
write_api = client.write_api(write_options=SYNCHRONOUS)

# Minimum samples needed for RMSSD calculation
MIN_SAMPLES = 200
# Sliding window length (number of RR intervals) for RMSSD
RMSSD_WINDOW = 5


def process_signals():
    # Query ECG and PPG from the last minute
    query = (
        f'from(bucket: "{BUCKET}") '
        '|> range(start: -1m) '
        '|> filter(fn: (r) => r["_measurement"] == "mqtt_consumer") '
        '|> filter(fn: (r) => r["_field"] == "ecg" or r["_field"] == "ppg_ir") '
        '|> pivot(rowKey: ["_time"], columnKey: ["_field"], valueColumn: "_value")'
    )
    df = query_api.query_data_frame(query)
    if df.empty or "_time" not in df.columns:
        print("No data retrieved from InfluxDB.")
        return

    # Align and drop missing
    df = df.dropna(subset=["ecg", "ppg_ir"])
    if df.empty:
        print("No aligned ECG and PPG samples found.")
        return

    # Calculate sampling rate
    df["_time"] = pd.to_datetime(df["_time"])
    diffs = df["_time"].diff().dt.total_seconds()
    mean_diff = diffs.mean()
    sampling_rate = 1 / mean_diff if mean_diff and mean_diff > 0 else 100
    print(f"Sampling rate: {sampling_rate:.2f} Hz")

    # Extract signals and timestamps
    ecg_signal = df["ecg"].to_list()
    ppg_signal = df["ppg_ir"].to_list()
    times = df["_time"].to_list()
    start_time = times[0]

    if len(ecg_signal) < MIN_SAMPLES or len(ppg_signal) < MIN_SAMPLES:
        print(f"Insufficient samples (ECG: {len(ecg_signal)}, PPG: {len(ppg_signal)})")
        return

    # Process ECG and PPG with NeuroKit2
    ecg_signals, ecg_info = nk.ecg_process(ecg_signal, sampling_rate=sampling_rate)
    ppg_signals, ppg_info = nk.ppg_process(ppg_signal, sampling_rate=sampling_rate)

    # Heart Rate Values
    hr_points = []
    for i, hr in enumerate(ecg_signals["ECG_Rate"]):
        point = Point("processed_sensors").field("ecg_rate", float(hr)).time(times[i])
        hr_points.append(point)
    for i, hr in enumerate(ppg_signals["PPG_Rate"]):
        point = Point("processed_sensors").field("ppg_rate", float(hr)).time(times[i])
        hr_points.append(point)

    # RMSSD over sliding windows
    rpeaks = ecg_info.get("ECG_R_Peaks", [])
    rmssd_points = []
    if len(rpeaks) > RMSSD_WINDOW:
        rr_intervals = np.diff(rpeaks) / sampling_rate
        for i in range(RMSSD_WINDOW, len(rr_intervals) + 1):
            window_rr = rr_intervals[i - RMSSD_WINDOW:i]
            diff_rr = np.diff(window_rr)
            rmssd = np.sqrt(np.mean(diff_rr**2))
            timestamp = start_time + pd.Timedelta(seconds=rpeaks[i] / sampling_rate)
            point = Point("processed_sensors").field("rmssd", float(rmssd)).time(timestamp)
            rmssd_points.append(point)

    # Pulse Transit Time (PTT)
    ptt_points = []
    R_peaks = rpeaks
    PPG_peaks = ppg_info.get("PPG_Peaks", [])
    for r in R_peaks:
        # find next PPG peak
        next_peaks = [p for p in PPG_peaks if p > r]
        if not next_peaks:
            continue
        p = next_peaks[0]
        ptt = (times[p] - times[r]).total_seconds()
        if ptt < 1.0:
            point = Point("processed_sensors").field("ptt", float(ptt)).time(times[r])
            ptt_points.append(point)

    # Pulse Width & Pulse Height
    troughs = []
    for i in range(len(PPG_peaks) - 1):
        start = PPG_peaks[i]
        end = PPG_peaks[i + 1]
        trough_idx = start + np.argmin(ppg_signal[start:end])
        troughs.append(trough_idx)
    # troughs before/after peaks
    if PPG_peaks:
        # before first
        idx0 = np.argmin(ppg_signal[:PPG_peaks[0]])
        troughs.insert(0, idx0)
        # after last
        last = PPG_peaks[-1]
        idx1 = last + np.argmin(ppg_signal[last:])
        troughs.append(idx1)

    pulse_points = []
    for j in range(len(troughs) - 1):
        start_tr, end_tr = troughs[j], troughs[j + 1]
        peaks_in_interval = [p for p in PPG_peaks if start_tr < p < end_tr]
        if len(peaks_in_interval) == 1:
            peak = peaks_in_interval[0]
            width = (times[end_tr] - times[start_tr]).total_seconds()
            height = ppg_signal[peak] - ppg_signal[start_tr]
            point = Point("processed_sensors")\
                .field("pulse_width", float(width))\
                .field("pulse_height", float(height))\
                .time(times[peak])
            pulse_points.append(point)

    # Write all points
    all_points = hr_points + rmssd_points + ptt_points + pulse_points
    write_api.write(bucket=BUCKET, org=ORG, record=all_points)
    print(f"Wrote {len(all_points)} points at {pd.Timestamp.now()}")


if __name__ == '__main__':
    print("Starting continuous signal processing every 60 seconds...")
    try:
        while True:
            process_signals()
            time.sleep(60)
    except KeyboardInterrupt:
        print("Stopping processing loop.")
    finally:
        client.close()
