#!/usr/bin/env python3
"""Independent mailbox checks plus optional real Godot -> detector/tracker/MPC -> debug round trip."""
import argparse
import json
import math
import shutil
import subprocess
import tempfile
import time
import uuid
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def write_json(directory, name, value):
    temporary = directory / (name + ".test.tmp")
    temporary.write_text(json.dumps(value))
    temporary.replace(directory / name)


def read_json(path):
    try:
        return json.loads(path.read_text())
    except (FileNotFoundError, json.JSONDecodeError):
        return {}


def mailbox(client_binary):
    channel = "autoaim_test_" + uuid.uuid4().hex
    directory = Path("/dev/shm/rm_aim_sim_" + channel)
    directory.mkdir(mode=0o700)
    camera = {"width": 160, "height": 120, "K": [100, 0, 80, 0, 100, 60, 0, 0, 1],
              "distortion": [0] * 5, "R_camera2gimbal": [0, 0, 1, -1, 0, 0, 0, -1, 0],
              "t_camera2gimbal": [.08, 0, .04]}
    state = {"protocol": "rm_aim_sim/2", "type": "state", "publisher_id": "test-server",
             "session_id": "session-a", "publication": 1, "sim_time": 1., "paused": False,
             "appearance": {"robot": "infantry_3", "team": "blue"}, "camera": camera,
             "gimbal": {"origin": [0, 0, .65]}, "ipc": {"enabled": True, "last_seq": 40}}
    process = None
    try:
        state["wall_unix_sec"] = time.time()
        write_json(directory, "state.json", state)
        process = subprocess.Popen([str(client_binary), channel], stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
        deadline = time.monotonic() + 8
        request_id = None
        first_command = None
        paused_command = None
        debug = None
        while process.poll() is None and time.monotonic() < deadline:
            command = read_json(directory / "command.json")
            if command.get("control"):
                first_command = command
            if command.get("session_id") == "session-b":
                paused_command = command
            request = read_json(directory / "request.json")
            if request.get("request_id") and request["request_id"] != request_id:
                request_id = request["request_id"]
                filename = "frame-" + request_id + ".raw"
                (directory / filename).write_bytes(bytes([11, 73, 211]) * 160 * 120)
                frame = dict(state, type="frame", request_id=request_id, frame_index=1,
                             frame_file=filename, encoding="rgb8", image_bytes=160 * 120 * 3)
                write_json(directory, "frame.json", frame)
            debug = read_json(directory / "debug.json") or debug
            if debug:
                state.update(session_id="session-b", paused=True)
            state["wall_unix_sec"] = time.time()
            state["publication"] += 1
            write_json(directory, "state.json", state)
            time.sleep(.005)
        out, err = process.communicate(timeout=3)
        assert process.returncode == 0, out + err
        assert first_command and first_command["seq"] == 41 and first_command["fire"] is True
        assert [first_command[k] for k in ("yaw_vel", "pitch_vel", "yaw_acc", "pitch_acc")] == [.3, -.4, .5, -.6]
        assert paused_command and paused_command["control"] is False and paused_command["fire"] is False
        assert debug["request_id"] == request_id and debug["frame_index"] == 1
        assert debug["center"] == [4, .125, .3]
        pixels = (directory / ("debug-" + debug["image_id"] + ".raw")).read_bytes()
        assert pixels == bytes([11, 73, 211]) * 6
        print(out.strip())
    finally:
        if process is not None and process.poll() is None:
            process.kill()
            process.wait()
        shutil.rmtree(directory)


def graphical(node_binary, simulator, godot):
    channel = "autoaim_graphics_" + uuid.uuid4().hex
    directory = Path("/dev/shm/rm_aim_sim_" + channel)
    with tempfile.TemporaryDirectory(prefix="autoaim_graphics_") as temp:
        temp = Path(temp)
        scenario = (simulator / "configs/default.cfg").read_text()
        scenario = scenario.replace('channel="default"', 'channel="' + channel + '"')
        (temp / "scenario.cfg").write_text(scenario)
        with (temp / "godot.log").open("w+") as godot_log, (temp / "node.log").open("w+") as node_log:
            server = subprocess.Popen([str(godot), "--path", str(simulator), "--",
                "--remote", "--config=" + str(temp / "scenario.cfg")], stdout=godot_log, stderr=subprocess.STDOUT)
            node = None
            try:
                deadline = time.monotonic() + 15
                while not read_json(directory / "state.json"):
                    assert server.poll() is None, "Godot failed to start"
                    assert time.monotonic() < deadline, "Godot IPC startup timeout"
                    time.sleep(.02)
                node = subprocess.Popen([str(node_binary), str(ROOT / "src/config/sim_standard3.yaml"),
                    "--channel=" + channel, "--duration=12", "--no-fire"], cwd=ROOT,
                    stdout=node_log, stderr=subprocess.STDOUT)
                observed_control = False
                debug = {}
                deadline = time.monotonic() + 30
                while node.poll() is None:
                    assert time.monotonic() < deadline, "Simulation node did not exit in time"
                    state = read_json(directory / "state.json")
                    command = read_json(directory / "command.json")
                    observed_control |= bool(command.get("control"))
                    if state.get("debug", {}).get("received", 0):
                        debug = state["debug"]
                    assert not command.get("fire"), "No-fire run emitted fire permission"
                    time.sleep(.02)
                node_log.seek(0)
                node_output = node_log.read()
                assert node.returncode == 0, node_output
                assert observed_control, "Detector/tracker never produced a control target:\n" + node_output
                assert debug.get("received", 0) > 0, "No paired algorithm debug was accepted:\n" + node_output
                assert state["ipc"]["received"] > 0 and state["stats"]["fired"] == 0
                assert all(math.isfinite(x) for x in debug["center"])
                print("PASS: real Godot pixels -> existing detector/PnP/tracker/MPC -> control and same-frame debug")
                print(json.dumps({"received": state["ipc"]["received"], "debug": debug}, ensure_ascii=False))
            finally:
                if node is not None and node.poll() is None:
                    node.terminate()
                    node.wait(timeout=8)
                server.terminate()
                server.wait(timeout=8)
                godot_log.seek(0)
                output = godot_log.read()
                assert "SCRIPT ERROR" not in output, output


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--client", type=Path, required=True)
    parser.add_argument("--node", type=Path)
    parser.add_argument("--simulator", type=Path, default=ROOT.parent / "rm_aim_sim")
    parser.add_argument("--godot", type=Path)
    args = parser.parse_args()
    mailbox(args.client.resolve())
    if args.node:
        graphical(args.node.resolve(), args.simulator.resolve(),
                  (args.godot or args.simulator / ".tools/godot").resolve())
