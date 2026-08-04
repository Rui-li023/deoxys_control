"""NUC↔PC Orbbec RGB-D bridge over ZMQ.

NUC (cameras plugged in) publishes; PC FrankaInterface / RealRobotEnv subscribes.

Publisher (run on NUC)::

    python -m deoxys.camera.zmq_camera_bridge publish \\
        --bind tcp://*:5560 \\
        --config config/camera_config_harness_vla.json

Subscriber used by RealRobotEnv when ``MYELIN_CAMERA_HOST`` / ``camera_host`` is set.
"""

from __future__ import annotations

import argparse
import json
import os
import struct
import sys
import time
import zlib
from pathlib import Path
from typing import Any, Dict, List, Mapping, Optional, Tuple

import cv2
import numpy as np
import zmq

DEFAULT_CAMERA_PUB_PORT = 5560
TOPIC = b"rgbd"
FRAME_MAGIC = b"MYELIN_RGBD_V1"
FRAME_SCHEMA = "myelin.zmq_rgbd_frame.v2"


def _intrinsics_to_dict(value: Any) -> Optional[Dict[str, float]]:
    """Normalize Orbbec SDK intrinsics or an existing mapping for transport."""
    if value is None:
        return None
    aliases = {"px": "cx", "py": "cy"}
    out: Dict[str, float] = {}
    for source_name in ("fx", "fy", "cx", "cy", "px", "py", "width", "height"):
        if isinstance(value, Mapping):
            raw = value.get(source_name)
        else:
            raw = getattr(value, source_name, None)
        if raw is None:
            continue
        target_name = aliases.get(source_name, source_name)
        if target_name not in out:
            out[target_name] = float(raw)
    return out or None


def _intrinsics_payload(value: Any) -> Dict[str, Optional[Dict[str, float]]]:
    streams = value if isinstance(value, Mapping) else {}
    return {
        "color": _intrinsics_to_dict(streams.get("color")),
        "depth": _intrinsics_to_dict(streams.get("depth")),
    }


def _pack_frame(
    serial: str,
    rgb_bgr: np.ndarray,
    depth_m: Optional[np.ndarray],
    *,
    jpeg_quality: int = 80,
    captured_at_unix_s: Optional[float] = None,
    sequence: Optional[int] = None,
    intrinsics: Optional[Mapping[str, Any]] = None,
    depth_aligned_to_color: bool = False,
) -> bytes:
    ok, jpg = cv2.imencode(
        ".jpg", rgb_bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(jpeg_quality)]
    )
    if not ok:
        raise RuntimeError(f"failed to JPEG-encode RGB for {serial}")
    depth_blob = b""
    depth_meta: Dict[str, Any] = {"present": False}
    if depth_m is not None:
        depth = np.asarray(depth_m, dtype=np.float32)
        if depth.ndim == 3:
            depth = depth[:, :, 0]
        depth_blob = zlib.compress(depth.tobytes(), level=1)
        depth_meta = {
            "present": True,
            "dtype": "float32",
            "shape": list(depth.shape),
            "units": "m",
            "encoding": "zlib",
        }
    header = {
        "magic": FRAME_MAGIC.decode(),
        "schema": FRAME_SCHEMA,
        "serial": str(serial),
        "captured_at_unix_s": float(
            time.time() if captured_at_unix_s is None else captured_at_unix_s
        ),
        "sequence": None if sequence is None else int(sequence),
        "rgb_shape": list(np.asarray(rgb_bgr).shape),
        "rgb_encoding": "jpeg",
        "depth": depth_meta,
        "intrinsics": _intrinsics_payload(intrinsics or {}),
        "depth_alignment": {
            "aligned_to": "color" if depth_aligned_to_color else None,
            "verified": bool(depth_m is not None and depth_aligned_to_color),
        },
    }
    header_bytes = json.dumps(header, separators=(",", ":")).encode("utf-8")
    return b"".join(
        [
            struct.pack(">I", len(header_bytes)),
            header_bytes,
            struct.pack(">I", len(jpg)),
            jpg.tobytes(),
            struct.pack(">I", len(depth_blob)),
            depth_blob,
        ]
    )


def _unpack_frame(payload: bytes) -> Tuple[str, np.ndarray, Optional[np.ndarray], Dict[str, Any]]:
    if len(payload) < 4:
        raise ValueError("camera frame payload too short")
    offset = 0
    (header_len,) = struct.unpack_from(">I", payload, offset)
    offset += 4
    header = json.loads(payload[offset : offset + header_len].decode("utf-8"))
    offset += header_len
    if header.get("magic") != FRAME_MAGIC.decode():
        raise ValueError(f"unexpected camera frame magic: {header.get('magic')!r}")
    (jpg_len,) = struct.unpack_from(">I", payload, offset)
    offset += 4
    jpg = payload[offset : offset + jpg_len]
    offset += jpg_len
    rgb = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if rgb is None:
        raise ValueError("failed to decode RGB JPEG")
    (depth_len,) = struct.unpack_from(">I", payload, offset)
    offset += 4
    depth_blob = payload[offset : offset + depth_len]
    depth = None
    depth_meta = header.get("depth") or {}
    if depth_meta.get("present") and depth_blob:
        raw = zlib.decompress(depth_blob)
        shape = tuple(int(v) for v in depth_meta.get("shape") or ())
        depth = np.frombuffer(raw, dtype=np.float32).reshape(shape)
    return str(header["serial"]), rgb, depth, header


def _decode_jpeg_bgr(jpg: bytes) -> np.ndarray:
    rgb = cv2.imdecode(np.frombuffer(jpg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if rgb is None:
        raise ValueError("failed to decode RGB JPEG")
    return rgb


def _try_parse_legacy_nuc_frame(
    parts: List[bytes],
) -> Optional[Tuple[str, np.ndarray, Optional[np.ndarray], Dict[str, Any]]]:
    """Decode NUC production stream: ``[serial, meta_json, jpeg]`` (RGB-only)."""
    if len(parts) < 2:
        return None
    serial: Optional[str] = None
    meta: Dict[str, Any] = {}
    jpg: Optional[bytes] = None

    # Common shape: topic=serial, then JSON meta, then JPEG body.
    if len(parts) >= 3:
        try:
            serial = parts[0].decode("utf-8")
            meta = json.loads(parts[1].decode("utf-8"))
            if parts[2][:2] == b"\xff\xd8":
                jpg = parts[2]
        except Exception:
            serial, meta, jpg = None, {}, None

    # Occasional shape: topic is the JSON meta itself, body is JPEG.
    if jpg is None and len(parts) >= 2:
        try:
            meta = json.loads(parts[0].decode("utf-8"))
            if isinstance(meta, dict) and parts[1][:2] == b"\xff\xd8":
                serial = str(meta.get("serial") or "")
                jpg = parts[1]
        except Exception:
            pass

    if not serial or jpg is None:
        return None
    if meta.get("encoding") not in (None, "jpeg", "jpg"):
        return None
    rgb = _decode_jpeg_bgr(jpg)
    header = {
        "magic": "NUC_LEGACY_JPEG",
        "serial": serial,
        "name": meta.get("name"),
        "width": meta.get("width"),
        "height": meta.get("height"),
        "seq": meta.get("seq"),
        "ts": meta.get("ts"),
        "rgb_encoding": "jpeg",
        "depth": {"present": False},
    }
    return serial, rgb, None, header


def _parse_zmq_camera_parts(
    parts: List[bytes],
) -> Optional[Tuple[str, np.ndarray, Optional[np.ndarray], Dict[str, Any]]]:
    """Accept MYELIN packed frames or NUC legacy JPEG multipart."""
    if len(parts) < 2:
        return None
    # MYELIN: [b"rgbd", packed_payload]
    if parts[0] == TOPIC:
        try:
            return _unpack_frame(parts[1])
        except Exception:
            return None
    legacy = _try_parse_legacy_nuc_frame(parts)
    if legacy is not None:
        return legacy
    # Fall through: packed payload without topic prefix.
    try:
        return _unpack_frame(parts[1])
    except Exception:
        return None


class ZmqCameraPublisher:
    """NUC-side publisher: local MultiCamera → ZMQ PUB."""

    def __init__(
        self,
        *,
        bind: str = f"tcp://*:{DEFAULT_CAMERA_PUB_PORT}",
        config_file: Optional[str] = None,
        serial_numbers: Optional[List[str]] = None,
        jpeg_quality: int = 80,
        rate_hz: float = 15.0,
    ) -> None:
        from deoxys.camera.orbbec_camera import MultiCamera

        self.bind = bind
        self.jpeg_quality = int(jpeg_quality)
        self.period_s = 1.0 / max(float(rate_hz), 1.0)
        self.cameras = MultiCamera(
            serial_numbers=serial_numbers,
            config_file=config_file,
        )
        try:
            raw_intrinsics = self.cameras.get_camera_intrinsics(use_raw=True)
        except Exception:
            raw_intrinsics = {}
        self._intrinsics = {
            str(serial): _intrinsics_payload(streams)
            for serial, streams in (raw_intrinsics or {}).items()
        }
        self._sequence: Dict[str, int] = {}
        self.ctx = zmq.Context.instance()
        self.sock = self.ctx.socket(zmq.PUB)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.setsockopt(zmq.SNDHWM, 2)
        self.sock.bind(bind)
        # Slow-joiner: give subscribers a moment.
        time.sleep(0.2)

    def close(self) -> None:
        try:
            self.cameras.close()
        except Exception:
            pass
        try:
            self.sock.close(0)
        except Exception:
            pass

    def spin_forever(self) -> None:
        print(f"[zmq_camera_bridge] publishing on {self.bind}", flush=True)
        while True:
            started = time.monotonic()
            frames = self.cameras.get_frame()
            for serial, pair in frames.items():
                rgb = pair[0] if isinstance(pair, (tuple, list)) else pair
                depth = pair[1] if isinstance(pair, (tuple, list)) and len(pair) > 1 else None
                if rgb is None:
                    continue
                sequence = self._sequence.get(str(serial), 0) + 1
                self._sequence[str(serial)] = sequence
                camera = getattr(self.cameras, "cameras", {}).get(serial)
                aligned = bool(
                    depth is not None
                    and getattr(camera, "align_depth_to_color", False)
                    and getattr(camera, "align_filter", None) is not None
                    and np.asarray(depth).shape[:2] == np.asarray(rgb).shape[:2]
                )
                payload = _pack_frame(
                    serial,
                    rgb,
                    depth,
                    jpeg_quality=self.jpeg_quality,
                    sequence=sequence,
                    intrinsics=self._intrinsics.get(str(serial)),
                    depth_aligned_to_color=aligned,
                )
                self.sock.send_multipart([TOPIC, payload], flags=zmq.NOBLOCK)
            elapsed = time.monotonic() - started
            sleep_s = self.period_s - elapsed
            if sleep_s > 0:
                time.sleep(sleep_s)


class ZmqCameraClient:
    """PC-side MultiCamera-compatible subscriber."""

    def __init__(
        self,
        *,
        host: str,
        port: int = DEFAULT_CAMERA_PUB_PORT,
        serial_numbers: Optional[List[str]] = None,
        timeout_s: float = 3.0,
        config_file: Optional[str] = None,
    ) -> None:
        del config_file  # accepted for API parity with MultiCamera
        self.host = str(host)
        self.port = int(port)
        self.serial_numbers = list(serial_numbers or [])
        self.timeout_s = float(timeout_s)
        self.endpoint = f"tcp://{self.host}:{self.port}"
        self.ctx = zmq.Context.instance()
        self.sock = self.ctx.socket(zmq.SUB)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.setsockopt(zmq.RCVHWM, 4)
        # Empty prefix: accept MYELIN ``rgbd`` and NUC legacy serial topics.
        self.sock.setsockopt(zmq.SUBSCRIBE, b"")
        self.sock.connect(self.endpoint)
        self._latest: Dict[str, Tuple[np.ndarray, Optional[np.ndarray]]] = {}
        self._latest_metadata: Dict[str, Dict[str, Any]] = {}
        self._has_depth = False
        self.cameras = {s: object() for s in self.serial_numbers}  # MultiCamera-like
        # Wait for first full set if serials known.
        deadline = time.monotonic() + self.timeout_s
        while time.monotonic() < deadline:
            self._poll_once(timeout_ms=100)
            if self.serial_numbers and all(s in self._latest for s in self.serial_numbers):
                break
            if not self.serial_numbers and self._latest:
                break
        if self.serial_numbers and not all(s in self._latest for s in self.serial_numbers):
            missing = [s for s in self.serial_numbers if s not in self._latest]
            raise TimeoutError(
                f"no RGB from NUC camera bridge {self.endpoint}; missing={missing}"
            )
        if not self._latest:
            raise TimeoutError(
                f"no RGB from NUC camera bridge {self.endpoint} within {self.timeout_s}s"
            )
        print(
            f"[zmq_camera_bridge] subscribed {self.endpoint} "
            f"serials={sorted(self._latest.keys())} "
            f"depth={'yes' if self._has_depth else 'rgb-only'}",
            flush=True,
        )

    def _poll_once(self, timeout_ms: int = 0) -> None:
        if self.sock.poll(timeout_ms, zmq.POLLIN) == 0:
            return
        while self.sock.poll(0, zmq.POLLIN):
            parts = self.sock.recv_multipart(flags=zmq.NOBLOCK)
            parsed = _parse_zmq_camera_parts(parts)
            if parsed is None:
                continue
            serial, rgb, depth, header = parsed
            if self.serial_numbers and serial not in self.serial_numbers:
                continue
            if depth is not None:
                self._has_depth = True
            self._latest[serial] = (rgb, depth)
            self._latest_metadata[serial] = dict(header)

    def get_frame(self) -> Dict[str, Tuple[np.ndarray, Optional[np.ndarray]]]:
        # Drain recent frames then return latest snapshot for required serials.
        deadline = time.monotonic() + max(0.05, self.timeout_s)
        while time.monotonic() < deadline:
            self._poll_once(timeout_ms=50)
            if self.serial_numbers:
                if all(s in self._latest for s in self.serial_numbers):
                    break
            elif self._latest:
                break
        if self.serial_numbers:
            missing = [s for s in self.serial_numbers if s not in self._latest]
            if missing:
                raise TimeoutError(f"stale/missing NUC camera frames: {missing}")
            return {s: self._latest[s] for s in self.serial_numbers}
        return dict(self._latest)

    def get_camera_intrinsics(
        self,
        serial_numbers: Optional[List[str]] = None,
        use_raw: bool = False,
    ) -> Dict[str, Dict[str, Any]]:
        """Return live publisher intrinsics using the MultiCamera-compatible shape."""
        del use_raw
        if serial_numbers is None:
            serials = list(self.serial_numbers) or list(self._latest.keys())
        else:
            serials = list(serial_numbers)
        return {
            serial: dict(
                (self._latest_metadata.get(serial, {}).get("intrinsics") or {})
            )
            for serial in serials
        }

    def get_frame_metadata(
        self, serial_numbers: Optional[List[str]] = None
    ) -> Dict[str, Dict[str, Any]]:
        """Return the header paired with each client's latest decoded frame."""
        serials = list(serial_numbers or self.serial_numbers or self._latest.keys())
        return {
            serial: dict(self._latest_metadata.get(serial) or {}) for serial in serials
        }

    def close(self) -> None:
        try:
            self.sock.close(0)
        except Exception:
            pass


class ReplayCameraClient:
    """Serve last-known RGB from a run directory when the NUC bridge is down.

    Enough for SCRIPT Cartesian moves (snapshot/obs). Marked ``is_replay=True``
    so callers can skip live VLA contact.
    """

    is_replay = True

    def __init__(
        self,
        *,
        run_dir: Path | str,
        serial_numbers: Optional[List[str]] = None,
    ) -> None:
        self.run_dir = Path(run_dir)
        self.serial_numbers = list(serial_numbers or [])
        self._latest: Dict[str, Tuple[np.ndarray, Optional[np.ndarray]]] = {}
        self.cameras = {s: object() for s in self.serial_numbers}
        for serial in self.serial_numbers:
            matches = sorted(self.run_dir.glob(f"obs_*_{serial}_rgb.png"))
            if not matches:
                matches = sorted(self.run_dir.glob(f"*{serial}*rgb*.png"))
            if not matches:
                raise FileNotFoundError(
                    f"replay camera missing RGB for {serial} under {self.run_dir}"
                )
            rgb = cv2.imread(str(matches[-1]), cv2.IMREAD_COLOR)
            if rgb is None:
                raise FileNotFoundError(f"failed to read replay RGB {matches[-1]}")
            self._latest[serial] = (rgb, None)
        print(
            f"[zmq_camera_bridge] REPLAY cameras from {self.run_dir} "
            f"serials={sorted(self._latest.keys())}",
            flush=True,
        )

    def get_frame(self) -> Dict[str, Tuple[np.ndarray, Optional[np.ndarray]]]:
        if self.serial_numbers:
            return {s: self._latest[s] for s in self.serial_numbers}
        return dict(self._latest)

    def get_camera_intrinsics(
        self,
        serial_numbers: Optional[List[str]] = None,
        use_raw: bool = False,
    ) -> Dict[str, Dict[str, Any]]:
        del use_raw
        serials = list(serial_numbers or self.serial_numbers or self._latest.keys())
        return {serial: {"color": None, "depth": None} for serial in serials}

    def close(self) -> None:
        return None


def _latest_replay_run_dir() -> Optional[Path]:
    override = os.environ.get("MYELIN_CAMERA_REPLAY_DIR", "").strip()
    if override:
        path = Path(override)
        return path if path.is_dir() else None
    root = Path(__file__).resolve().parents[2] / "runs" / "harness_vla"
    if not root.is_dir():
        return None
    candidates = sorted(
        root.glob("real_mvp_*"),
        key=lambda p: p.stat().st_mtime,
        reverse=True,
    )
    for cand in candidates:
        if any(cand.glob("obs_*_rgb.png")):
            return cand
    return None


def open_cameras(
    *,
    camera_host: Optional[str] = None,
    camera_port: int = DEFAULT_CAMERA_PUB_PORT,
    serial_numbers: Optional[List[str]] = None,
    config_file: Optional[str] = None,
    timeout_s: float = 8.0,
) -> Any:
    """Open local MultiCamera or remote ZmqCameraClient."""
    host = (camera_host or os.environ.get("MYELIN_CAMERA_HOST") or "").strip()
    port = int(os.environ.get("MYELIN_CAMERA_PORT") or camera_port)
    allow_replay = os.environ.get("MYELIN_ALLOW_CAMERA_REPLAY", "").strip().lower() in {
        "1",
        "true",
        "yes",
        "on",
    }
    if host:
        last_err: Optional[BaseException] = None
        attempts = max(1, int(os.environ.get("MYELIN_CAMERA_CONNECT_ATTEMPTS", "5")))
        for attempt in range(1, attempts + 1):
            try:
                return ZmqCameraClient(
                    host=host,
                    port=port,
                    serial_numbers=serial_numbers,
                    config_file=config_file,
                    timeout_s=timeout_s,
                )
            except Exception as exc:  # noqa: BLE001 — retry flaky NUC publisher
                last_err = exc
                print(
                    f"[zmq_camera_bridge] connect attempt {attempt}/{attempts} "
                    f"failed: {exc}",
                    flush=True,
                )
                if attempt < attempts:
                    time.sleep(2.0)
        if allow_replay:
            replay_dir = _latest_replay_run_dir()
            if replay_dir is not None:
                print(
                    f"[zmq_camera_bridge] falling back to replay frames in {replay_dir}",
                    flush=True,
                )
                return ReplayCameraClient(
                    run_dir=replay_dir, serial_numbers=serial_numbers
                )
        assert last_err is not None
        raise last_err
    from deoxys.camera.orbbec_camera import MultiCamera

    return MultiCamera(serial_numbers=serial_numbers, config_file=config_file)


def main(argv: Optional[List[str]] = None) -> int:
    parser = argparse.ArgumentParser(description="MYELIN Orbbec ZMQ camera bridge")
    sub = parser.add_subparsers(dest="cmd", required=True)

    pub = sub.add_parser("publish", help="NUC: publish local Orbbec RGB-D")
    pub.add_argument("--bind", default=f"tcp://*:{DEFAULT_CAMERA_PUB_PORT}")
    pub.add_argument("--config", required=True)
    pub.add_argument("--jpeg-quality", type=int, default=80)
    pub.add_argument("--rate-hz", type=float, default=15.0)
    pub.add_argument("--serial", action="append", default=None)

    smoke = sub.add_parser("smoke-sub", help="PC: one-shot subscribe smoke test")
    smoke.add_argument(
        "--host", default=os.environ.get("MYELIN_CAMERA_HOST") or "10.6.8.63"
    )
    smoke.add_argument("--port", type=int, default=DEFAULT_CAMERA_PUB_PORT)
    smoke.add_argument("--timeout", type=float, default=5.0)
    smoke.add_argument("--serial", action="append", default=None)

    args = parser.parse_args(argv)
    if args.cmd == "publish":
        publisher = ZmqCameraPublisher(
            bind=args.bind,
            config_file=args.config,
            serial_numbers=args.serial,
            jpeg_quality=args.jpeg_quality,
            rate_hz=args.rate_hz,
        )
        try:
            publisher.spin_forever()
        except KeyboardInterrupt:
            print("stopped", flush=True)
        finally:
            publisher.close()
        return 0

    client = ZmqCameraClient(
        host=args.host,
        port=args.port,
        serial_numbers=args.serial,
        timeout_s=args.timeout,
    )
    try:
        frames = client.get_frame()
        summary = {
            s: {
                "rgb": None if rgb is None else list(rgb.shape),
                "depth": None if depth is None else list(depth.shape),
            }
            for s, (rgb, depth) in frames.items()
        }
        print(
            json.dumps(
                {"ok": True, "endpoint": client.endpoint, "frames": summary},
                indent=2,
            )
        )
    finally:
        client.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
