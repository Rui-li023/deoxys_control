#!/usr/bin/env python3
"""
NUC-side Orbbec → ZMQ JPEG publisher for remote RealRobotEnv (MYELIN_CAMERA_HOST).

Wire format (multipart, slow-joiner safe topic on frame 0):
  [serial: bytes, meta_json: bytes, jpeg: bytes]

  meta_json: {"serial","name","width","height","seq","ts","encoding":"jpeg"}
"""

from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
import threading
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import zmq

LOG = logging.getLogger("zmq_camera_bridge")
STOP = threading.Event()


def _load_config(path: Path) -> list[dict[str, Any]]:
    data = json.loads(path.read_text())
    if not isinstance(data, list):
        raise ValueError("camera config must be a JSON array")
    return data


def _open_orbbec(serial: str, width: int, height: int, fps: int):
    from pyorbbecsdk import Config, Context, OBFormat, OBSensorType, Pipeline

    ob_context = Context()
    devs = ob_context.query_devices()
    serials = [devs.get_device_serial_number_by_index(i) for i in range(devs.get_count())]
    if serial not in serials:
        raise RuntimeError(f"Orbbec serial {serial!r} not found; connected: {serials}")
    ob_device = devs.get_device_by_serial_number(serial)
    if ob_device is None:
        raise RuntimeError(f"Orbbec serial {serial!r} could not be opened")

    pipe = Pipeline(ob_device)
    cfg = Config()
    profile_list = pipe.get_stream_profile_list(OBSensorType.COLOR_SENSOR)
    try:
        profile = profile_list.get_video_stream_profile(width, height, OBFormat.RGB, fps)
    except Exception:
        profile = profile_list.get_default_video_stream_profile()
    cfg.enable_stream(profile)
    pipe.start(cfg)

    def read_bgr():
        frames = pipe.wait_for_frames(2000)
        if frames is None:
            return None
        color = frames.get_color_frame()
        if color is None:
            return None
        arr = np.frombuffer(color.get_data(), dtype=np.uint8)
        h, w = color.get_height(), color.get_width()
        fmt = color.get_format()
        if fmt == OBFormat.RGB:
            return cv2.cvtColor(arr.reshape(h, w, 3), cv2.COLOR_RGB2BGR)
        if fmt == OBFormat.BGR:
            return arr.reshape(h, w, 3)
        if fmt == OBFormat.MJPG:
            return cv2.imdecode(arr, cv2.IMREAD_COLOR)
        return cv2.cvtColor(arr.reshape(h, w, 3), cv2.COLOR_RGB2BGR)

    def close():
        try:
            pipe.stop()
        except Exception:
            pass

    return read_bgr, close, ob_context, ob_device


def _camera_worker(
    cam: dict[str, Any],
    pub: zmq.Socket,
    pub_lock: threading.Lock,
    jpeg_quality: int,
) -> None:
    serial = str(cam["device"]).strip()
    name = cam.get("name", serial)
    width = int(cam.get("width", 640))
    height = int(cam.get("height", 480))
    fps = int(cam.get("fps", 15))
    cam_type = cam.get("cam_type", "orbbec")
    if cam_type != "orbbec":
        raise ValueError(f"unsupported cam_type {cam_type!r} for {serial}")

    # Keep retrying open/stream so one busy camera (e.g. exterior held by
    # RGB-D bridge on :5561) does not permanently kill this worker, and so a
    # flaky USB reopen can recover without restarting the whole bridge.
    period = 1.0 / max(fps, 1)
    encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), jpeg_quality]
    seq = 0
    reopen_delay_s = 2.0

    while not STOP.is_set():
        read_bgr = close = None
        try:
            read_bgr, close, _ctx, _dev = _open_orbbec(serial, width, height, fps)
            LOG.info("camera %s (%s) streaming", serial, name)
            while not STOP.is_set():
                t0 = time.time()
                frame = read_bgr()
                if frame is None:
                    time.sleep(0.01)
                    continue
                ok, jpeg = cv2.imencode(".jpg", frame, encode_params)
                if not ok:
                    continue
                seq += 1
                meta = {
                    "serial": serial,
                    "name": name,
                    "width": int(frame.shape[1]),
                    "height": int(frame.shape[0]),
                    "seq": seq,
                    "ts": time.time(),
                    "encoding": "jpeg",
                }
                # libzmq sockets are not thread-safe — serialize PUB sends.
                with pub_lock:
                    try:
                        pub.send_multipart(
                            [
                                serial.encode("utf-8"),
                                json.dumps(meta).encode("utf-8"),
                                jpeg.tobytes(),
                            ],
                            flags=zmq.NOBLOCK,
                        )
                    except zmq.Again:
                        pass
                elapsed = time.time() - t0
                time.sleep(max(0.0, period - elapsed))
        except Exception as exc:
            LOG.warning(
                "camera %s (%s) open/stream failed: %s; retry in %.1fs",
                serial,
                name,
                exc,
                reopen_delay_s,
            )
            if STOP.wait(reopen_delay_s):
                break
        finally:
            if close is not None:
                try:
                    close()
                except Exception:
                    pass
            LOG.info("camera %s stopped", serial)


def cmd_serve(args: argparse.Namespace) -> int:
    cfg_path = Path(args.config).expanduser().resolve()
    cameras = _load_config(cfg_path)
    ctx = zmq.Context.instance()
    pub = ctx.socket(zmq.PUB)
    pub.setsockopt(zmq.SNDHWM, 4)
    pub_lock = threading.Lock()
    bind = f"tcp://{args.bind}:{args.port}"
    pub.bind(bind)
    LOG.info("ZMQ PUB bound %s (%d cameras)", bind, len(cameras))
    time.sleep(0.3)

    threads = []
    for cam in cameras:
        th = threading.Thread(
            target=_camera_worker,
            args=(cam, pub, pub_lock, args.jpeg_quality),
            daemon=True,
            name=f"cam-{cam.get('device', '?')}",
        )
        th.start()
        threads.append(th)

    def _handle_sig(*_):
        STOP.set()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    while not STOP.is_set():
        time.sleep(0.5)
    for th in threads:
        th.join(timeout=3.0)
    pub.close(0)
    return 0


def cmd_smoke_sub(args: argparse.Namespace) -> int:
    required = list(args.serial)
    if not required:
        LOG.error("smoke-sub needs at least one --serial")
        return 2

    ctx = zmq.Context.instance()
    sub = ctx.socket(zmq.SUB)
    sub.connect(f"tcp://{args.host}:{args.port}")
    sub.setsockopt(zmq.SUBSCRIBE, b"")
    sub.setsockopt(zmq.RCVTIMEO, int(args.timeout * 1000))

    seen: dict[str, int] = {s: 0 for s in required}
    deadline = time.time() + args.timeout
    while time.time() < deadline and any(seen[s] < args.min_frames for s in required):
        try:
            parts = sub.recv_multipart()
        except zmq.Again:
            break
        if len(parts) != 3:
            continue
        serial = parts[0].decode("utf-8", errors="replace")
        if serial in seen:
            seen[serial] += 1
            if seen[serial] == 1:
                meta = json.loads(parts[1].decode("utf-8"))
                LOG.info(
                    "first frame serial=%s %dx%d jpeg=%d bytes",
                    serial,
                    meta.get("width"),
                    meta.get("height"),
                    len(parts[2]),
                )

    sub.close()
    ok = all(seen[s] >= args.min_frames for s in required)
    for s in required:
        LOG.info("serial %s: %d frames (need %d)", s, seen[s], args.min_frames)
    if ok:
        print("smoke-sub OK")
        return 0
    print("smoke-sub FAIL", file=sys.stderr)
    return 1


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(description="Orbbec ZMQ camera bridge (NUC publisher / PC subscriber)")
    sub = p.add_subparsers(dest="cmd", required=True)

    serve = sub.add_parser("serve", help="NUC: publish cameras on ZMQ")
    serve.add_argument("--config", required=True, help="camera JSON config path")
    serve.add_argument("--bind", default="0.0.0.0")
    serve.add_argument("--port", type=int, default=5560)
    serve.add_argument("--jpeg-quality", type=int, default=80)
    serve.set_defaults(func=cmd_serve)

    smoke = sub.add_parser("smoke-sub", help="PC: verify ZMQ camera stream")
    smoke.add_argument("--host", default="127.0.0.1")
    smoke.add_argument("--port", type=int, default=5560)
    smoke.add_argument("--serial", action="append", default=[])
    smoke.add_argument("--timeout", type=float, default=8.0)
    smoke.add_argument("--min-frames", type=int, default=3)
    smoke.set_defaults(func=cmd_smoke_sub)

    return p


def main(argv: list[str] | None = None) -> int:
    logging.basicConfig(
        level=logging.INFO,
        format="[%(levelname)s] %(message)s",
    )
    args = build_parser().parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    raise SystemExit(main())
