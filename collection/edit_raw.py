"""Read completed recorder episodes and supply frames to the visual editor."""

import hashlib
import json

import numpy as np
from PIL import Image

from core import SCHEMA_VERSION
from export_lerobot import FIELD_SPECS, features, load_episode, load_export_config


def scan_raw(root, episodes):
    known = {e["source_id"] for e in episodes}
    for path in sorted(root.glob("episode_*")):
        if path.name.endswith(".partial") or path.name in known or not path.is_dir():
            continue
        metadata = (path / "episode.json").read_bytes()
        meta = json.loads(metadata)
        if meta["status"] != "complete" or meta["schema_version"] != SCHEMA_VERSION:
            continue
        if type(meta["frames"]) is not int or meta["frames"] <= 0 or not meta["config"]["cameras"]:
            raise ValueError(f"Invalid recording metadata in {path}")
        episodes.append({"episode_index": len(episodes), "length": meta["frames"],
                         "source_id": path.name, "revision": hashlib.sha256(metadata).hexdigest(),
                         "config": meta["config"], "calibration": meta.get("calibration", {})})


def read_raw(root, episode):
    path = root / episode["source_id"]
    if hashlib.sha256((path / "episode.json").read_bytes()).hexdigest() != episode["revision"]:
        raise ValueError(f"Recording metadata changed: {path}")
    return load_episode(path, validate_images=False)[1]


def open_image(root, episode, row, camera):
    path = (root / episode["source_id"]).resolve()
    image_path = (path / row["images"][camera]).resolve()
    if not image_path.is_relative_to(path):
        raise ValueError(f"Image path is outside recording: {image_path}")
    with Image.open(image_path) as image:
        cfg = episode["config"]
        if image.size != (cfg["width"], cfg["height"]):
            raise ValueError(f"Unexpected image size: {image_path}")
        return image.convert("RGB")


def raw_export_info(episodes):
    cfg = episodes[0]["config"]
    keys = ("width", "height", "fps", "cameras")
    for episode in episodes[1:]:
        if (any(episode["config"][key] != cfg[key] for key in keys)
                or episode["calibration"] != episodes[0]["calibration"]):
            raise ValueError("录制帧率、相机配置或标定不同，请分开导出")
    return {"fps": cfg["fps"], "robot_type": "encos_dual_arm_towel",
            "features": features(cfg, load_export_config())}


def raw_frames(root, episode, kept, fields):
    rows = read_raw(root, episode)
    for index in kept:
        row = rows[index]
        frame = {}
        for key in fields:
            if key in FIELD_SPECS:
                spec = FIELD_SPECS[key]
                frame[key] = np.asarray(spec["value"](row), dtype=spec["dtype"])
            else:
                camera = key.removeprefix("observation.images.")
                frame[key] = np.asarray(open_image(root, episode, row, camera))
        frame["task"] = episode["config"]["task"]
        yield frame
