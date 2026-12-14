"""Live plot of the espresso controller over MQTT, for tuning.

    pip install paho-mqtt matplotlib
    python plot.py --host <broker ip> [--csv run.csv]

Top: boiler temperature and setpoint. Bottom: heater output and PID terms.
"""

import argparse
import csv
import json
import threading

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import paho.mqtt.client as mqtt

FIELDS = ["Uptime", "ActualTemp", "Setpoint", "Output", "P", "I", "D", "Mode"]

parser = argparse.ArgumentParser()
parser.add_argument("--host", required=True, help="MQTT broker address")
parser.add_argument("--port", type=int, default=1883)
parser.add_argument("--topic", default="espresso/status")
parser.add_argument("--csv", help="also append every status message to this CSV")
args = parser.parse_args()

lock = threading.Lock()
rows = []
csv_writer = None
if args.csv:
    csv_file = open(args.csv, "a", newline="")
    csv_writer = csv.DictWriter(csv_file, fieldnames=FIELDS, extrasaction="ignore")
    if csv_file.tell() == 0:
        csv_writer.writeheader()


def on_message(client, userdata, msg):
    data = json.loads(msg.payload)
    with lock:
        rows.append(data)
        if csv_writer:
            csv_writer.writerow(data)
            csv_file.flush()


# paho-mqtt 2.x requires a callback API version; 1.x does not accept one
try:
    client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="espresso-plot")
except AttributeError:
    client = mqtt.Client(client_id="espresso-plot")
def on_connect(client, *_):
    # Subscribe here, not once after connect(), so the subscription is
    # restored when paho reconnects (signature differs between API versions)
    client.subscribe(args.topic)


client.on_connect = on_connect
client.on_message = on_message
client.connect(args.host, args.port)
client.loop_start()

fig, (ax_t, ax_o) = plt.subplots(2, 1, sharex=True, height_ratios=[2, 1])
(line_temp,) = ax_t.plot([], [], label="actual")
(line_sp,) = ax_t.plot([], [], label="setpoint")
ax_t.set_ylabel("deg F")
ax_t.legend(loc="lower right")
ax_t.grid()
(line_out,) = ax_o.plot([], [], label="output")
(line_i,) = ax_o.plot([], [], label="I", alpha=0.6)
(line_d,) = ax_o.plot([], [], label="D", alpha=0.6)
ax_o.set_ylabel("%")
ax_o.set_xlabel("uptime (s)")
ax_o.legend(loc="lower right")
ax_o.grid()


def update(_frame):
    with lock:
        data = list(rows)
    if not data:
        return
    x = [d["Uptime"] for d in data]
    line_temp.set_data(x, [d["ActualTemp"] for d in data])
    line_sp.set_data(x, [d["Setpoint"] for d in data])
    line_out.set_data(x, [d.get("Output", 0) for d in data])
    line_i.set_data(x, [d.get("I", 0) for d in data])
    line_d.set_data(x, [d.get("D", 0) for d in data])
    for ax in (ax_t, ax_o):
        ax.relim()
        ax.autoscale_view()
    ax_t.set_title(f"mode: {data[-1].get('Mode', '?')}")


ani = animation.FuncAnimation(fig, update, interval=1000, cache_frame_data=False)
plt.show()
client.loop_stop()
