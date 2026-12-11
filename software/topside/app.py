"""Topside control page. Sends commands to the ROV over UDP at 20 Hz and shows telemetry.
Run: ROV_HOST=<rov ip> python3 topside/app.py   (default 127.0.0.1, for simulation)"""
import json
import os
import socket
import threading
import time

from flask import Flask, jsonify, render_template, request

ROV_HOST = os.environ.get("ROV_HOST", "127.0.0.1")
CMD_PORT = int(os.environ.get("ROV_CMD_PORT", "5005"))
TELEM_PORT = int(os.environ.get("ROV_TELEM_PORT", "5006"))
STALE_S = 0.5      # if the browser goes quiet, send zeros

app = Flask(__name__)
state = {"cmd": {}, "stamp": 0.0, "telemetry": None, "telem_stamp": 0.0}
seq = 0


def sender():
    global seq
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    while True:
        cmd = dict(state["cmd"]) if time.monotonic() - state["stamp"] < STALE_S else {}
        seq += 1
        cmd["seq"] = seq
        sock.sendto(json.dumps(cmd).encode(), (ROV_HOST, CMD_PORT))
        time.sleep(0.05)


def receiver():
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind(("0.0.0.0", TELEM_PORT))
    while True:
        data, _ = sock.recvfrom(65535)
        try:
            state["telemetry"], state["telem_stamp"] = json.loads(data), time.monotonic()
        except ValueError:
            pass


@app.route("/")
def index():
    return render_template("index.html")


@app.post("/api/command")
def command():
    state["cmd"], state["stamp"] = request.get_json(force=True), time.monotonic()
    return jsonify(ok=True)


@app.get("/api/telemetry")
def telemetry():
    age = time.monotonic() - state["telem_stamp"] if state["telemetry"] else None
    return jsonify(telemetry=state["telemetry"], age=age)


if __name__ == "__main__":
    for fn in (sender, receiver):
        threading.Thread(target=fn, daemon=True).start()
    app.run(host="0.0.0.0", port=5000)
