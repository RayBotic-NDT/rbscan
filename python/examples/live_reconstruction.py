"""Live CT reconstruction example (cross-process SWMR).

Follows a scan while it is still being recorded by reading the segmented SWMR
series ``sensors/detector_0/image`` and ``acquisitions/ct_0/live_projections``
without touching the locked master file, updating a 2-D central-slice
backprojection on every projection and writing snapshots to ``<scan>/live/``.

Self-contained demo (spawns a separate recorder subprocess + live reader):
    python live_reconstruction.py D:/scans/live_demo [--projections 36] [--size 64]

Watch an external recording process:
    python live_reconstruction.py D:/scans/live_demo --watch
"""

from __future__ import annotations

import argparse
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

import rbscan
from rbscan import schema_api as sc

FLAT_I0 = 52000.0
FOD, FDD, PIXEL = 0.4, 1.0, 1.5e-3  # m


def record(scan_dir: Path, n: int, size: int) -> None:
    """Simulated recorder process writing image + live_projections with SWMR."""
    with rbscan.ScanWriter.create(scan_dir, description="live reco demo", overwrite=True) as scan:
        source = sc.XraySource(frame_id="scan_source", simulated=True).add(scan, "source_0")
        detector = sc.XrayDetector(
            frame_id="scan_detector", simulated=True, sensor_width=size, sensor_height=size,
            pixel_pitch_u_um=PIXEL * 1e6, pixel_pitch_v_um=PIXEL * 1e6,
        ).add(scan, "detector_0")
        acq = sc.CtAcquisition(
            type="ct_scan", source=source.path, detector=detector.path, world_frame="world",
        ).add(scan, "ct_0")

        images = detector.segmented_series(
            "image", dims={"height": size, "width": size}, segment_size=12, swmr=True, flush_every=1
        )
        live = acq.segmented_series("live_projections", segment_size=12, swmr=True, flush_every=1)

        y, x = np.mgrid[0:size, 0:size]
        t0 = rbscan.now_ns()
        for k in range(n):
            a = 2.0 * math.pi * k / n
            c, s = math.cos(a), math.sin(a)
            t = t0 + k * 20_000_000

            cx = 0.5 * size * (1.0 + 0.3 * c)
            inside = (x - cx) ** 2 + (y - 0.5 * size) ** 2 < (0.12 * size) ** 2
            img = np.where(inside, 20000, int(FLAT_I0)).astype(np.uint16)

            images.append(t, image=img)
            live.append(
                t,
                image_index=np.uint64(k),
                source_position=[FOD * c, FOD * s, 0.0],
                detector_position=[-(FDD - FOD) * c, -(FDD - FOD) * s, 0.0],
                detector_u=[-s, c, 0.0],
                detector_v=[0.0, 0.0, -1.0],
                pixel_size=[PIXEL, PIXEL],
                voltage_kv=120.0,
                current_ua=50.0,
                flags=np.uint32(0),
            )
            time.sleep(0.015)


class LiveSliceBackprojector:
    """Minimal incremental central-slice (z=0) backprojector."""

    def __init__(self, grid: int = 64, voxel_m: float = 1.2e-3) -> None:
        self.grid = grid
        self.voxel_m = voxel_m
        self.slice = np.zeros((grid, grid), dtype=np.float32)
        self.count = 0
        coords = (np.arange(grid, dtype=np.float64) - 0.5 * (grid - 1)) * voxel_m
        gx, gy = np.meshgrid(coords, coords)
        self._world = np.stack([gx, gy, np.zeros_like(gx)], axis=-1)  # [grid, grid, 3]

    def update(self, src_pos: np.ndarray, det_pos: np.ndarray, det_u: np.ndarray,
               det_v: np.ndarray, pixel_size: np.ndarray, image: np.ndarray) -> None:
        h, w = image.shape
        n = np.cross(det_u, det_v)
        sd_dot_n = float(np.dot(det_pos - src_pos, n))
        rays = self._world - src_pos
        denom = rays @ n
        valid = np.abs(denom) > 1e-12
        t = np.where(valid, sd_dot_n / np.where(valid, denom, 1.0), -1.0)
        hit = src_pos + t[..., None] * rays - det_pos
        u = np.rint((hit @ det_u) / pixel_size[0] + 0.5 * (w - 1)).astype(np.int64)
        v = np.rint((hit @ det_v) / pixel_size[1] + 0.5 * (h - 1)).astype(np.int64)
        in_bounds = (t > 0.0) & (u >= 0) & (u < w) & (v >= 0) & (v < h)
        if np.any(in_bounds):
            raw = np.maximum(1.0, image[v[in_bounds], u[in_bounds]].astype(np.float64))
            self.slice[in_bounds] += np.maximum(0.0, -np.log(raw / FLAT_I0)).astype(np.float32)
        self.count += 1

    def write_snapshot(self, scan_dir: Path) -> None:
        live_dir = scan_dir / "live"
        live_dir.mkdir(parents=True, exist_ok=True)
        self.slice.tofile(live_dir / "volume.raw")
        (live_dir / "volume.json").write_text(
            json.dumps({"dims": [self.grid, self.grid, 1], "voxel_m": self.voxel_m,
                        "projections": self.count}) + "\n",
            encoding="utf-8",
        )


def watch(scan_dir: Path, detector_node: str = "sensors/detector_0",
          acq_node: str = "acquisitions/ct_0", idle_timeout_s: float = 15.0) -> None:
    """Live reconstruction consumer loop."""
    images: rbscan.SeriesReader | None = None
    live: rbscan.SeriesReader | None = None
    next_row = 0
    skipped_invalid = 0
    reco = LiveSliceBackprojector()
    last_progress = time.monotonic()

    while True:
        # 1. Open both segmented series (retry on rbscan.Error until seg_000000.h5 appears).
        if images is None:
            try:
                images = rbscan.SeriesReader.open_segments(scan_dir, detector_node, "image")
            except rbscan.Error:
                pass
        else:
            images.refresh()

        if live is None:
            try:
                live = rbscan.SeriesReader.open_segments(scan_dir, acq_node, "live_projections")
            except rbscan.Error:
                pass
        else:
            live.refresh()

        # 2. Consume newly flushed (live_projections, image) pairs.
        progressed = False
        if images is not None and live is not None and next_row < len(live):
            cols = sc.CtAcquisitionLiveProjections.read(live, next_row, len(live) - next_row)
            img_n = len(images)
            for i in range(len(cols)):
                if int(cols.flags[i]) & 1:
                    skipped_invalid += 1
                    next_row += 1
                    progressed = True
                    continue
                img_idx = int(cols.image_index[i])
                if img_idx >= img_n:
                    break  # wait for matching detector image flush
                img = images.read_sample("image", img_idx)
                reco.update(
                    cols.source_position[i], cols.detector_position[i],
                    cols.detector_u[i], cols.detector_v[i], cols.pixel_size[i], img,
                )
                next_row += 1
                progressed = True

        if progressed:
            last_progress = time.monotonic()
            if reco.count % 10 == 0:
                reco.write_snapshot(scan_dir)
                print(f"live: reconstructed {reco.count} projections "
                      f"(skipped {skipped_invalid} invalid)")
            continue

        # 3. End-of-scan detection: ScanReader opens cleanly once finalize() completes.
        finalized = False
        try:
            with rbscan.ScanReader(scan_dir) as master:
                finalized = master.complete
        except rbscan.Error:
            pass

        if finalized:
            if images is not None:
                images.refresh()
            if live is not None:
                live.refresh()
            if live is None or next_row >= len(live):
                break
            continue

        if time.monotonic() - last_progress > idle_timeout_s:
            raise TimeoutError("live reconstruction timed out waiting for new projections")
        time.sleep(0.005)

    reco.write_snapshot(scan_dir)
    print(f"done: {reco.count} projections reconstructed, peak = {reco.slice.max():.3f}, "
          f"snapshot in {scan_dir / 'live' / 'volume.raw'}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("path", type=Path)
    parser.add_argument("--watch", action="store_true", help="only watch an external recording")
    parser.add_argument("--record", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--projections", type=int, default=36)
    parser.add_argument("--size", type=int, default=64)
    args = parser.parse_args()

    if args.record:
        record(args.path, args.projections, args.size)
        return
    if args.watch:
        watch(args.path)
        return

    # Self-contained cross-process demo: recorder runs in a child process.
    proc = subprocess.Popen(
        [sys.executable, str(Path(__file__).resolve()), str(args.path), "--record",
         "--projections", str(args.projections), "--size", str(args.size)]
    )
    try:
        watch(args.path)
        proc.wait(timeout=30)
        if proc.returncode != 0:
            raise SystemExit(proc.returncode)
    finally:
        if proc.poll() is None:
            proc.kill()
            proc.wait(timeout=10)

    report = rbscan.validate(args.path)
    print(f"validate: {'OK' if report['ok'] else 'FAILED'}")
    if not report["ok"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
