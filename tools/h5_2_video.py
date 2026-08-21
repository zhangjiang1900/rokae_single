#!/usr/bin/env python3
"""Export selected RGB camera streams from a ROKAE aligned H5 to MP4.

Example:
    python h5_2_video.py \
        /home/zj/rokae_single/record_data/2026-07-28/10_37_03/10_37_03_align_camera.h5 \
        --cameras head left right

The H5 stores JPEG bytes. OpenCV decodes JPEG images as BGR, so every frame is
explicitly converted to RGB before being sent to FFmpeg as ``rgb24``.
"""

from __future__ import annotations

import argparse
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Iterable

import cv2
import h5py
import numpy as np


CAMERA_NAMES = ("head", "left", "right")
DEFAULT_CRF = 18
DEFAULT_PRESET = "medium"


def _read_json_dataset(handle: h5py.File, dataset_name: str) -> dict:
    if dataset_name not in handle:
        return {}
    value = handle[dataset_name][()]
    if isinstance(value, np.ndarray) and value.ndim == 0:
        value = value.item()
    if isinstance(value, (bytes, np.bytes_)):
        value = bytes(value).decode("utf-8")
    if not isinstance(value, str):
        return {}
    try:
        parsed = json.loads(value)
    except json.JSONDecodeError:
        return {}
    return parsed if isinstance(parsed, dict) else {}


def _positive_number(value: object) -> float | None:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if np.isfinite(number) and number > 0.0 else None


def _detect_fps(
    handle: h5py.File,
    camera: str,
    requested_fps: float | None,
) -> tuple[float, str]:
    if requested_fps is not None:
        fps = _positive_number(requested_fps)
        if fps is None:
            raise ValueError(f"fps must be positive, received {requested_fps!r}")
        return fps, "command line"

    metadata = _read_json_dataset(handle, "metadata.json")
    fps = _positive_number(
        metadata.get("time_align_info", {}).get("fps")
        if isinstance(metadata.get("time_align_info"), dict)
        else None
    )
    if fps is not None:
        return fps, "metadata.json/time_align_info/fps"

    timestamp_path = f"cameras/{camera}/color/timestamp"
    if timestamp_path in handle:
        timestamps = np.asarray(handle[timestamp_path], dtype=np.int64)
        if timestamps.size >= 2:
            positive_deltas = np.diff(timestamps)
            positive_deltas = positive_deltas[positive_deltas > 0]
            if positive_deltas.size:
                median_delta_ns = float(np.median(positive_deltas))
                return 1.0e9 / median_delta_ns, f"{timestamp_path} median"

    parameters = _read_json_dataset(
        handle,
        f"parameters/camera/{camera}.json",
    )
    fps = _positive_number(parameters.get("fps"))
    if fps is not None:
        return fps, f"parameters/camera/{camera}.json"

    raise RuntimeError(
        f"could not determine FPS for camera {camera!r}; pass --fps explicitly"
    )


def _decode_rgb(
    encoded_frame: object,
    *,
    camera: str,
    frame_index: int,
) -> np.ndarray:
    encoded = np.asarray(encoded_frame, dtype=np.uint8).reshape(-1)
    if encoded.size == 0:
        raise RuntimeError(
            f"{camera} frame {frame_index} contains no encoded image bytes"
        )
    bgr = cv2.imdecode(encoded, cv2.IMREAD_COLOR)
    if bgr is None:
        raise RuntimeError(
            f"failed to decode JPEG for {camera} frame {frame_index}"
        )
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def _encode_camera_video(
    frames: h5py.Dataset,
    output_path: Path,
    *,
    camera: str,
    fps: float,
    ffmpeg_bin: str,
    crf: int,
    preset: str,
    overwrite: bool,
    show_progress: bool,
) -> tuple[int, int, int]:
    frame_count = int(frames.shape[0])
    if frame_count <= 0:
        raise RuntimeError(f"camera {camera!r} has no frames")

    first_rgb = _decode_rgb(frames[0], camera=camera, frame_index=0)
    height, width = first_rgb.shape[:2]
    temp_path = output_path.with_name(
        f".{output_path.stem}.tmp-{os.getpid()}{output_path.suffix}"
    )
    if temp_path.exists():
        temp_path.unlink()

    command = [
        ffmpeg_bin,
        "-hide_banner",
        "-loglevel",
        "error",
        "-nostdin",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "rgb24",
        "-video_size",
        f"{width}x{height}",
        "-framerate",
        f"{fps:.9f}",
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-preset",
        preset,
        "-crf",
        str(crf),
        "-vf",
        "pad=ceil(iw/2)*2:ceil(ih/2)*2",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        "-y",
        str(temp_path),
    ]

    process = subprocess.Popen(
        command,
        stdin=subprocess.PIPE,
        stderr=subprocess.PIPE,
    )
    assert process.stdin is not None
    assert process.stderr is not None

    progress_interval = max(1, frame_count // 10)
    try:
        for frame_index in range(frame_count):
            rgb = (
                first_rgb
                if frame_index == 0
                else _decode_rgb(
                    frames[frame_index],
                    camera=camera,
                    frame_index=frame_index,
                )
            )
            if rgb.shape != first_rgb.shape:
                raise RuntimeError(
                    f"{camera} frame {frame_index} shape changed from "
                    f"{first_rgb.shape} to {rgb.shape}"
                )
            process.stdin.write(np.ascontiguousarray(rgb).tobytes())
            if show_progress and (
                (frame_index + 1) % progress_interval == 0
                or frame_index + 1 == frame_count
            ):
                print(
                    f"\r[{camera}] {frame_index + 1}/{frame_count} frames",
                    end="",
                    flush=True,
                )
        process.stdin.close()
        stderr = process.stderr.read().decode("utf-8", errors="replace")
        return_code = process.wait()
    except BaseException:
        if process.stdin and not process.stdin.closed:
            process.stdin.close()
        process.terminate()
        process.wait()
        temp_path.unlink(missing_ok=True)
        if show_progress:
            print()
        raise

    if show_progress:
        print()
    if return_code != 0:
        temp_path.unlink(missing_ok=True)
        raise RuntimeError(
            f"FFmpeg failed for camera {camera!r} with exit code "
            f"{return_code}:\n{stderr.strip()}"
        )

    if output_path.exists():
        if not overwrite:
            temp_path.unlink(missing_ok=True)
            raise FileExistsError(
                f"output already exists: {output_path}; pass overwrite=True "
                "or use --overwrite"
            )
        output_path.unlink()
    temp_path.replace(output_path)
    return frame_count, width, height


def convert_h5_to_videos(
    h5_path: str | Path,
    cameras: Iterable[str] = CAMERA_NAMES,
    *,
    output_dir: str | Path | None = None,
    fps: float | None = None,
    overwrite: bool = False,
    crf: int = DEFAULT_CRF,
    preset: str = DEFAULT_PRESET,
    ffmpeg_bin: str = "ffmpeg",
    show_progress: bool = True,
) -> dict[str, Path]:
    """Convert selected H5 camera streams to color-correct H.264 MP4 files.

    Args:
        h5_path: Path to an ``*_align_camera.h5`` or compatible H5 file.
        cameras: Any subset of ``head``, ``left`` and ``right``.
        output_dir: Destination directory. By default, a sibling directory
            named ``<h5_stem>_rgb_videos`` is created.
        fps: Optional output FPS override. The aligned metadata or timestamps
            are used when omitted.
        overwrite: Replace existing output videos when true.
        crf: FFmpeg H.264 quality value. Lower is higher quality.
        preset: FFmpeg x264 encoding preset.
        ffmpeg_bin: FFmpeg executable name or path.
        show_progress: Print per-camera progress and video information.

    Returns:
        A mapping from camera name to its generated MP4 path.
    """
    source_path = Path(h5_path).expanduser().resolve()
    if not source_path.is_file():
        raise FileNotFoundError(f"H5 file not found: {source_path}")

    selected_cameras = tuple(dict.fromkeys(str(camera) for camera in cameras))
    if not selected_cameras:
        raise ValueError("select at least one camera")
    invalid = [camera for camera in selected_cameras if camera not in CAMERA_NAMES]
    if invalid:
        raise ValueError(
            f"unknown cameras {invalid!r}; valid cameras are {CAMERA_NAMES}"
        )
    if not 0 <= int(crf) <= 51:
        raise ValueError(f"crf must be in [0, 51], received {crf!r}")

    resolved_ffmpeg = shutil.which(ffmpeg_bin)
    if resolved_ffmpeg is None:
        raise FileNotFoundError(
            f"FFmpeg executable not found: {ffmpeg_bin!r}"
        )

    destination = (
        Path(output_dir).expanduser().resolve()
        if output_dir is not None
        else source_path.parent / f"{source_path.stem}_rgb_videos"
    )
    destination.mkdir(parents=True, exist_ok=True)

    output_paths = {
        camera: destination / f"{source_path.stem}_{camera}_rgb.mp4"
        for camera in selected_cameras
    }
    existing = [path for path in output_paths.values() if path.exists()]
    if existing and not overwrite:
        formatted = "\n  ".join(str(path) for path in existing)
        raise FileExistsError(
            "the following output videos already exist; use --overwrite:\n"
            f"  {formatted}"
        )

    generated: dict[str, Path] = {}
    with h5py.File(source_path, "r") as handle:
        for camera in selected_cameras:
            dataset_path = f"cameras/{camera}/color/data"
            if dataset_path not in handle:
                raise KeyError(
                    f"camera dataset {dataset_path!r} is missing from "
                    f"{source_path}"
                )
            camera_fps, fps_source = _detect_fps(handle, camera, fps)
            if show_progress:
                print(
                    f"[{camera}] fps={camera_fps:.6f} "
                    f"source={fps_source} output={output_paths[camera]}"
                )
            frame_count, width, height = _encode_camera_video(
                handle[dataset_path],
                output_paths[camera],
                camera=camera,
                fps=camera_fps,
                ffmpeg_bin=resolved_ffmpeg,
                crf=int(crf),
                preset=preset,
                overwrite=overwrite,
                show_progress=show_progress,
            )
            generated[camera] = output_paths[camera]
            if show_progress:
                duration = frame_count / camera_fps
                print(
                    f"[{camera}] wrote {frame_count} frames, "
                    f"{width}x{height}, {duration:.3f}s"
                )
    return generated


def _build_argument_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Export selected head/left/right RGB camera streams from a "
            "ROKAE aligned H5 to separate H.264 MP4 videos."
        )
    )
    parser.add_argument("h5_path", type=Path, help="Input aligned H5 file")
    parser.add_argument(
        "--cameras",
        nargs="+",
        choices=CAMERA_NAMES,
        default=list(CAMERA_NAMES),
        help="Camera streams to export (default: head left right)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=None,
        help="Output directory (default: <H5 stem>_rgb_videos beside the H5)",
    )
    parser.add_argument(
        "--fps",
        type=float,
        default=None,
        help="Override output FPS (default: read aligned H5 metadata)",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Replace output videos if they already exist",
    )
    parser.add_argument(
        "--crf",
        type=int,
        default=DEFAULT_CRF,
        help="H.264 quality, 0-51; lower is higher quality (default: 18)",
    )
    parser.add_argument(
        "--preset",
        default=DEFAULT_PRESET,
        choices=(
            "ultrafast",
            "superfast",
            "veryfast",
            "faster",
            "fast",
            "medium",
            "slow",
            "slower",
            "veryslow",
        ),
        help="H.264 encoding preset (default: medium)",
    )
    return parser


def main(argv: list[str] | None = None) -> int:
    args = _build_argument_parser().parse_args(argv)
    try:
        generated = convert_h5_to_videos(
            args.h5_path,
            args.cameras,
            output_dir=args.output_dir,
            fps=args.fps,
            overwrite=args.overwrite,
            crf=args.crf,
            preset=args.preset,
        )
    except (FileNotFoundError, FileExistsError, KeyError, RuntimeError, ValueError) as exc:
        print(f"[h5_2_video][ERROR] {exc}", file=sys.stderr)
        return 1

    print("[h5_2_video] conversion complete:")
    for camera, path in generated.items():
        print(f"  {camera}: {path}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
