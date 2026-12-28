"""Offline-first vehicle 3-D bounding-box projection and export.

The core deliberately depends only on the small CARLA duck-typed surface used
by the official example: actor transforms/bounding boxes and a camera inverse
matrix.  That keeps fixtures independent of a running simulator while leaving
``export_live_frame`` as the injection point for a real CARLA adapter.
"""
from __future__ import annotations

import json
import math
import os
import zipfile
from dataclasses import dataclass
from itertools import combinations
from pathlib import Path
from typing import Any, Iterable, Mapping, Optional, Sequence

try:
    import numpy as np
except ImportError:  # optional until a bbox export operation is requested
    np = None
try:
    import cv2
except ImportError:  # optional until PNG encoding/preview is requested
    cv2 = None


NEAR_CLIP_METERS = 0.1


def _require_image_dependencies() -> None:
    missing = []
    if np is None:
        missing.append("numpy")
    if cv2 is None:
        missing.append("opencv-python")
    if missing:
        raise RuntimeError(
            "车辆标注导出需要可选依赖: %s；原 MCP 服务不受影响。"
            "请安装 llm/requirements.txt 中对应依赖。" % ", ".join(missing))


def validate_work_paths(out_dir: str, *paths: str) -> None:
    """Keep tool file IO inside the explicitly selected output directory."""
    root = Path(out_dir).resolve()
    for raw in paths:
        candidate = Path(raw).resolve()
        try:
            candidate.relative_to(root)
        except ValueError:
            raise ValueError("工具文件路径必须位于指定工作目录内: %s" % root) from None


@dataclass(frozen=True)
class FrameImage:
    frame_id: int
    width: int
    height: int
    rgba: np.ndarray
    fov: Optional[float] = None
    transform: Any = None

    @classmethod
    def from_carla_image(cls, image: Any) -> "FrameImage":
        """Convert a CARLA BGRA sensor image without changing its frame id."""
        _require_image_dependencies()
        required = ("frame", "width", "height", "raw_data", "fov", "transform")
        missing = [name for name in required if not hasattr(image, name)]
        if missing:
            raise ValueError("CARLA image is missing required same-frame fields: " + ", ".join(missing))
        raw = np.frombuffer(image.raw_data, dtype=np.uint8)
        rgba = raw.reshape((int(image.height), int(image.width), 4))[:, :, [2, 1, 0, 3]]
        return cls(int(image.frame), int(image.width), int(image.height), rgba.copy(),
                   float(image.fov), image.transform)

    def png_bytes(self) -> bytes:
        _require_image_dependencies()
        image = np.asarray(self.rgba)
        if image.shape[:2] != (self.height, self.width):
            raise ValueError("image shape does not match width/height")
        if image.ndim != 3 or image.shape[2] not in (3, 4):
            raise ValueError("image must be HxWx3 or HxWx4")
        ok, encoded = cv2.imencode(".png", cv2.cvtColor(
            image, cv2.COLOR_RGBA2BGRA if image.shape[2] == 4 else cv2.COLOR_RGB2BGR))
        if not ok:
            raise ValueError("PNG encoding failed")
        return encoded.tobytes()


def _xyz(value: Any) -> np.ndarray:
    _require_image_dependencies()
    return np.array([float(value.x), float(value.y), float(value.z)], dtype=float)


def _matrix(value: Any) -> np.ndarray:
    _require_image_dependencies()
    m = np.asarray(value, dtype=float)
    if m.shape != (4, 4):
        raise ValueError("camera inverse matrix must be 4x4")
    return m


def _projection_matrix(width: int, height: int, fov: float) -> np.ndarray:
    _require_image_dependencies()
    focal = width / (2.0 * math.tan(math.radians(fov) / 2.0))
    return np.array([[focal, 0.0, width / 2.0],
                     [0.0, focal, height / 2.0],
                     [0.0, 0.0, 1.0]], dtype=float)


def _camera_coordinates(points: np.ndarray, world_to_camera: np.ndarray) -> np.ndarray:
    # CARLA camera coordinates are x-forward, y-right, z-up.  The official
    # example converts the UE4 vector order to this projection convention.
    ue = points @ world_to_camera[:3, :3].T + world_to_camera[:3, 3]
    return ue[..., [1, 2, 0]] * [1, -1, 1]


def _pixel_coordinates(points: np.ndarray, intrinsics: np.ndarray) -> np.ndarray:
    return (points @ intrinsics.T)[..., :2] / points[..., 2, None]


def _clip_box_projection(vertices: np.ndarray, intrinsics: np.ndarray,
                         width: int, height: int) -> dict:
    front = vertices[:, 2] >= NEAR_CLIP_METERS
    if not front.any():
        status = "behind_camera" if vertices[:, 2].max() <= 0 else "inside_near_plane"
        return {"status": status}

    points = list(vertices[front])
    # All pairs include every box edge regardless of the vertex order from
    # CARLA or fixtures. Diagonal intersections lie inside the convex hull.
    for i, j in combinations(range(len(vertices)), 2):
        if front[i] != front[j]:
            a, b = vertices[i], vertices[j]
            t = (NEAR_CLIP_METERS - a[2]) / (b[2] - a[2])
            intersection = a + t * (b - a)
            intersection[2] = NEAR_CLIP_METERS
            points.append(intersection)

    pixels = _pixel_coordinates(np.asarray(points), intrinsics)
    hull = cv2.convexHull(pixels.astype(np.float32))
    viewport = np.array([[0, 0], [width - 1, 0], [width - 1, height - 1],
                         [0, height - 1]], dtype=np.float32)
    if len(hull) < 3:
        return {"status": "not_projectable"}
    area, clipped = cv2.intersectConvexConvex(hull, viewport)
    if area <= 0 or clipped is None:
        return {"status": "outside_image"}
    # A box intersecting the near plane and covering the entire image
    # cannot supply a meaningful target box (e.g. the camera is inside it).
    if not front.all() and math.isclose(area, (width - 1) * (height - 1), rel_tol=1e-6):
        return {"status": "near_plane_full_view"}
    clipped = np.clip(clipped.reshape(-1, 2), [0, 0], [width - 1, height - 1])
    bounds = np.rint(np.r_[clipped.min(axis=0), clipped.max(axis=0)]).astype(int).tolist()
    if bounds[0] >= bounds[2] or bounds[1] >= bounds[3]:
        return {"status": "not_projectable"}
    raw = np.r_[pixels.min(axis=0), pixels.max(axis=0)]
    return {"bbox_2d": bounds, "bbox_2d_raw": np.round(raw, 3).tolist()}


def _actor_frame(actor: Any) -> Optional[int]:
    value = getattr(actor, "frame", getattr(actor, "frame_id", None))
    return None if value is None else int(value)


def _vehicle(actor: Any) -> bool:
    return str(getattr(actor, "type_id", "")).startswith("vehicle.")


def project_vehicle_boxes(actors: Iterable[Any], camera: Any, image: FrameImage,
                          *, frame_id: int, max_distance: Optional[float] = None) -> dict:
    """Project vehicle OBBs for one frame and return JSON-serializable data.

    ``status`` on each skipped object is intentional: consumers can distinguish
    an empty scene from a dropped/invalid actor without parsing log text.
    """
    _require_image_dependencies()
    if int(image.frame_id) != int(frame_id):
        raise ValueError("image frame does not match requested frame")
    width, height = image.width, image.height
    bp = camera.get_transform()
    world_to_camera = _matrix(bp.get_inverse_matrix())
    intrinsics = _projection_matrix(width, height, float(camera.fov))
    camera_location = _xyz(bp.location)
    objects = []
    for actor in actors:
        if not _vehicle(actor):
            continue
        item = {"actor_id": int(actor.id), "class": str(getattr(actor, "semantic_label", "vehicle")),
                "status": "ok"}
        actor_frame = _actor_frame(actor)
        if actor_frame is not None and actor_frame != int(frame_id):
            item["status"] = "stale_actor_frame"
            objects.append(item)
            continue
        try:
            box = actor.bounding_box
            verts = np.asarray([_xyz(v) for v in box.get_world_vertices(actor.get_transform())])
            dimensions = 2 * _xyz(box.extent)
            if verts.shape != (8, 3) or not np.isfinite(verts).all() or not np.isfinite(dimensions).all():
                raise ValueError("invalid bounding box")
        except (AttributeError, RuntimeError, TypeError, ValueError):
            item["status"] = "actor_unavailable"
            objects.append(item)
            continue
        # Average world vertices so a rotated actor's local bbox offset is
        # handled correctly (the official example only needs the unrotated case).
        center = np.mean(verts, axis=0)
        distance = float(np.linalg.norm(center - camera_location))
        if max_distance is not None and distance > max_distance:
            item["status"] = "out_of_range"
            objects.append(item)
            continue
        item.update(_clip_box_projection(_camera_coordinates(verts, world_to_camera),
                                         intrinsics, width, height))
        if item["status"] == "ok":
            optical_center = _camera_coordinates(center, world_to_camera)
            depth = float(optical_center[2])
            uv = (_pixel_coordinates(optical_center, intrinsics).round(6).tolist()
                  if depth > 0 else [None, None])
            item.update({"center_camera": [*uv, round(depth, 6)],
                         "dimensions": dimensions.round(6).tolist(),
                         "distance": round(distance, 6)})
        objects.append(item)
    return {"schema_version": 1, "protocol": "vehicle-3d-bbox-export-v1",
            "frame_id": int(frame_id),
            "source": {"kind": "runtime", "synthetic": False},
            "image": {"width": width, "height": height,
                      "raw_file": f"frame_{int(frame_id):08d}.rgb.png",
                      "preview_file": f"frame_{int(frame_id):08d}.preview.png"},
            "objects": objects}


def export_frame(out_dir: str, actors: Iterable[Any], camera: Any, image: FrameImage,
                 *, frame_id: int, max_distance: Optional[float] = None) -> dict:
    """Write same-frame PNG and JSON atomically enough for local annotation use."""
    _require_image_dependencies()
    os.makedirs(out_dir, exist_ok=True)
    payload = project_vehicle_boxes(actors, camera, image, frame_id=frame_id, max_distance=max_distance)
    stem = os.path.join(out_dir, f"frame_{int(frame_id):08d}")
    annotated = np.array(image.rgba, copy=True)
    for obj in payload["objects"]:
        if obj.get("status") == "ok":
            x1, y1, x2, y2 = obj["bbox_2d"]
            cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0, 255), 2)
            cv2.putText(annotated, str(obj["actor_id"]), (x1, max(12, y1 - 3)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 0, 255), 1, cv2.LINE_AA)
    raw_path = stem + ".rgb.png"
    preview_path = stem + ".preview.png"
    json_path = stem + ".json"
    validate_work_paths(out_dir, raw_path, preview_path, json_path)
    with open(raw_path, "wb") as handle:
        raw_rgb = np.asarray(image.rgba)[..., :3]
        handle.write(FrameImage(image.frame_id, image.width, image.height, raw_rgb).png_bytes())
    with open(preview_path, "wb") as handle:
        handle.write(FrameImage(image.frame_id, image.width, image.height, annotated).png_bytes())
    payload["source"] = {"kind": "runtime", "synthetic": False}
    with open(json_path, "w", encoding="utf-8") as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
    # Compatibility aliases retain the old return shape while the files are
    # now unambiguous. ``png`` intentionally means the preview image.
    payload["raw_png"] = raw_path
    payload["preview_png"] = preview_path
    payload["png"] = preview_path
    payload["json"] = json_path
    return payload


def package_annotations(out_dir: str, zip_path: str) -> str:
    """Package only paired frame PNG/JSON outputs into a downloadable ZIP."""
    validate_work_paths(out_dir, zip_path)
    pairs = []
    for name in sorted(os.listdir(out_dir)):
        if name.endswith(".rgb.png") and os.path.isfile(os.path.join(out_dir, name)):
            json_name = name[:-8] + ".json"
            if os.path.isfile(os.path.join(out_dir, json_name)):
                validate_work_paths(out_dir, os.path.join(out_dir, name),
                                    os.path.join(out_dir, json_name))
                pairs.extend([name, json_name])
    if not pairs:
        raise ValueError("no raw RGB PNG/JSON annotation pairs found")
    os.makedirs(os.path.dirname(os.path.abspath(zip_path)), exist_ok=True)
    with zipfile.ZipFile(zip_path, "w", compression=zipfile.ZIP_DEFLATED) as archive:
        for name in pairs:
            archive.write(os.path.join(out_dir, name), arcname=name)
        manifest = {"protocol": "vehicle-3d-bbox-export-v1", "training_image": "raw RGB PNG",
                    "includes": pairs, "synthetic_sources": []}
        for name in pairs:
            if not name.endswith(".json"):
                continue
            with open(os.path.join(out_dir, name), "r", encoding="utf-8") as handle:
                data = json.load(handle)
            source = data.get("source", {})
            if source.get("synthetic"):
                manifest["synthetic_sources"].append(source.get("fixture", "synthetic"))
        archive.writestr("manifest.json", json.dumps(manifest, ensure_ascii=False, indent=2))
    return zip_path


def export_live_frame(world: Any, camera: Any, image: FrameImage, out_dir: str,
                      *, frame_id: int, max_distance: Optional[float] = None) -> dict:
    """Strict real-CARLA entry point retained for compatibility.

    It now delegates to the snapshot path; the legacy current-state path is
    intentionally gone so callers cannot silently create mixed-frame labels.
    """
    snapshot = world.get_snapshot()
    if int(snapshot.frame) != int(frame_id):
        raise ValueError("requested frame does not match world snapshot")
    return export_live_snapshot(world, camera, image, out_dir,
                                snapshot=snapshot, max_distance=max_distance)


def export_live_snapshot(world: Any, camera: Any, image: FrameImage, out_dir: str,
                         *, snapshot: Any = None, max_distance: Optional[float] = None) -> dict:
    """Export a CARLA frame using one world snapshot as the transform source.

    The caller must provide a camera image captured from the same snapshot
    frame. Actor transforms are taken from ``ActorSnapshot`` rather than a
    later ``actor.get_transform()`` call, preventing mixed-frame labels.
    """
    if not isinstance(image, FrameImage):
        image = FrameImage.from_carla_image(image)
    if image.fov is None or image.transform is None:
        raise ValueError("live camera image must provide frame, fov and transform")
    if snapshot is None:
        snapshot = world.get_snapshot()
    snapshot_frame = int(snapshot.frame)
    if int(image.frame_id) != snapshot_frame:
        raise ValueError("camera image frame does not match world snapshot")
    actor_snapshots = {int(s.id): s for s in snapshot}
    camera_id = int(camera.id)
    if camera_id not in actor_snapshots:
        raise ValueError("camera snapshot missing id: %s" % camera_id)

    class ActorAtSnapshot:
        def __init__(self, actor: Any, actor_snapshot: Any):
            self.id = actor.id
            self.type_id = actor.type_id
            self.semantic_label = getattr(actor, "semantic_label", "vehicle")
            self.bounding_box = actor.bounding_box
            self._transform = actor_snapshot.get_transform()
            self.frame = snapshot_frame

        def get_transform(self):
            return self._transform

    # The snapshot defines membership and transforms. Live handles supply
    # metadata only and may disappear while a GPU image is in flight.
    catalog = {int(actor.id): actor for actor in world.get_actors()}
    actors = []
    skipped = []
    for actor_id, actor_snapshot in actor_snapshots.items():
        if actor_id == camera_id:
            continue
        try:
            actor = catalog[actor_id]
            if _vehicle(actor):
                actors.append(ActorAtSnapshot(actor, actor_snapshot))
        except (KeyError, AttributeError, RuntimeError, TypeError, ValueError):
            skipped.append({"actor_id": actor_id, "reason": "actor_unavailable"})
    for actor_id in catalog.keys() - actor_snapshots.keys():
        actor = catalog[actor_id]
        if _vehicle(actor):
            skipped.append({"actor_id": actor_id, "reason": "not_in_snapshot"})
    # Never read camera.fov or camera.get_transform(): CARLA Sensor does not
    # expose fov, and the Image is the authoritative same-frame camera record.
    camera_view = type("SnapshotCamera", (), {
        "fov": float(image.fov),
        "get_transform": lambda self: image.transform,
    })()
    payload = export_frame(out_dir, actors, camera_view, image,
                           frame_id=snapshot_frame, max_distance=max_distance)
    payload["synchronization"] = {"world_snapshot": snapshot_frame,
                                  "camera_image": int(image.frame_id),
                                  "actor_transforms": "world_snapshot"}
    payload["skipped_actors"] = sorted(skipped, key=lambda item: item["actor_id"])
    with open(payload["json"], "w", encoding="utf-8") as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
    return payload


def export_fixture_frame(out_dir: str, fixture_path: str, *, frame_id: int,
                         max_distance: Optional[float] = None) -> dict:
    """Load an explicitly marked JSON fixture for offline/MCP verification."""
    _require_image_dependencies()
    with open(fixture_path, "r", encoding="utf-8") as handle:
        fixture = json.load(handle)
    if fixture.get("fixture") != "synthetic-bounding-box-v1":
        raise ValueError("fixture must be explicitly marked synthetic-bounding-box-v1")

    class V:
        def __init__(self, x: float, y: float, z: float):
            self.x, self.y, self.z = x, y, z

        def __add__(self, other: Any):
            return V(self.x + other.x, self.y + other.y, self.z + other.z)

    class T:
        def __init__(self, location: V, inverse: Sequence[Sequence[float]]):
            self.location, self._inverse = location, inverse

        def get_inverse_matrix(self):
            return self._inverse

    class BB:
        def __init__(self, center: V, extent: V, vertices: Sequence[Sequence[float]]):
            self.location, self.extent = center, extent
            self._vertices = [V(*p) for p in vertices]

        def get_world_vertices(self, _transform):
            return self._vertices

    class A:
        def __init__(self, data: Mapping[str, Any]):
            self.id = data["id"]
            self.type_id = data.get("type_id", "vehicle.synthetic")
            self.frame = data.get("frame_id")
            self.semantic_label = data.get("class", "vehicle")
            self._transform = T(V(*data["location"]), np.eye(4).tolist())
            self.bounding_box = BB(V(*data.get("bbox_location", [0, 0, 0])),
                                   V(*data["extent"]), data["vertices"])

        def get_transform(self):
            return self._transform

    c = fixture["camera"]
    camera = type("FixtureCamera", (), {})()
    camera.fov = c["fov"]
    camera.get_transform = lambda: T(V(*c["location"]), c["world_to_camera"])
    image_data = np.asarray(fixture["image_rgba"], dtype=np.uint8)
    image = FrameImage(int(fixture["frame_id"]), int(fixture["width"]),
                       int(fixture["height"]), image_data)
    payload = export_frame(out_dir, [A(a) for a in fixture.get("actors", [])], camera,
                           image, frame_id=frame_id, max_distance=max_distance)
    payload["source"] = {"kind": "synthetic_fixture", "synthetic": True,
                         "fixture": "synthetic-bounding-box-v1"}
    with open(payload["json"], "w", encoding="utf-8") as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
    return payload
