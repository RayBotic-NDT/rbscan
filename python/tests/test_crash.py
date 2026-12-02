"""A recording process that is killed mid-scan leaves a scan rebuild can repair."""

import os
import subprocess
import sys
import textwrap
import time

import numpy as np
import pytest

import rbscan

H, W = 16, 24

RECORDER = textwrap.dedent(
    """
    import os, sys
    package_dir = os.environ.get("RBSCAN_TEST_PACKAGE_DIR")
    if package_dir:
        sys.path.insert(0, package_dir)
    import numpy as np
    import rbscan

    scan = rbscan.ScanWriter.create(sys.argv[1], description="crash test")
    src = scan.add_node("source_0", "raybotic.xray_source", frame_id="scan_source",
                        simulated=True, voltage_min_kv=20.0, voltage_max_kv=225.0,
                        current_max_ua=1000.0, power_max_w=320.0)
    det = scan.add_node("detector_0", "raybotic.xray_detector", frame_id="scan_detector",
                        simulated=True, sensor_width={W}, sensor_height={H},
                        pixel_pitch_u_um=150.0, pixel_pitch_v_um=150.0)
    state = src.series("state")
    images = det.segmented_series("image", dims={{"height": {H}, "width": {W}}},
                                  segment_size=4, flush_every=1)
    scan.flush()
    i = 0
    while True:
        images.append(1000 * i, image=np.full(({H}, {W}), i % 65536, np.uint16))
        images.flush()
        print(i + 1, flush=True)
        i += 1
    """
).format(H=H, W=W)


def test_rebuild_after_killed_recording(tmp_path):
    scan_dir = tmp_path / "scan"
    child = subprocess.Popen([sys.executable, "-c", RECORDER, str(scan_dir)],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                             env=os.environ.copy())
    try:
        written = 0
        while written < 10:
            line = child.stdout.readline()
            assert line, "recorder exited early:\n" + child.stderr.read()
            written = int(line)
        # File locking keeps rebuild away from a writer that is still alive.
        with pytest.raises(rbscan.Error):
            rbscan.ScanWriter.rebuild(scan_dir)
    finally:
        child.kill()  # no finalize, no destructors: like a crash or power loss
        child.wait(timeout=30)

    # The master was not closed: readers refuse it and point at rebuild.
    with pytest.raises(rbscan.Error, match="rbscan rebuild"):
        rbscan.ScanReader(scan_dir)

    # Windows drops the file locks of a killed process a moment later.
    deadline = time.monotonic() + 10
    while True:
        try:
            rbscan.ScanReader(scan_dir)
        except rbscan.Error as e:
            if "already open for write" in str(e) or time.monotonic() > deadline:
                break
            time.sleep(0.05)

    rbscan.ScanWriter.rebuild(scan_dir)

    scan = rbscan.ScanReader(scan_dir)
    assert scan.complete
    images = scan["sensors/detector_0"]["image"]
    # Everything flushed before the kill survives; the sample being written may not.
    assert len(images) >= written
    stack = images.read("image")
    for i in range(len(images)):
        np.testing.assert_array_equal(stack[i], np.full((H, W), i, np.uint16))
    report = rbscan.validate(scan_dir)
    assert report["ok"], report["issues"]


LIVE_RECORDER = textwrap.dedent(
    """
    import importlib.machinery, math, os, sys, time
    package_dir = os.environ.get("RBSCAN_TEST_PACKAGE_DIR")
    if package_dir:
        sys.path.insert(0, package_dir)
        sys.meta_path.insert(0, importlib.machinery.PathFinder)
    import numpy as np
    import rbscan

    scan = rbscan.ScanWriter.create(sys.argv[1], description="live swmr test")
    scan.add_node("source_0", "raybotic.xray_source", frame_id="scan_source",
                  simulated=True, voltage_min_kv=20.0, voltage_max_kv=225.0,
                  current_max_ua=1000.0, power_max_w=320.0)
    det = scan.add_node("detector_0", "raybotic.xray_detector", frame_id="scan_detector",
                        simulated=True, sensor_width={W}, sensor_height={H},
                        pixel_pitch_u_um=150.0, pixel_pitch_v_um=150.0)
    acq = scan.add_node("ct_0", "raybotic.ct_acquisition", type="ct_scan",
                        source="sensors/source_0", detector="sensors/detector_0",
                        world_frame="world")
    images = det.segmented_series("image", dims={{"height": {H}, "width": {W}}},
                                  segment_size=7, swmr=True, flush_every=1)
    live = acq.segmented_series("live_projections", segment_size=7, swmr=True, flush_every=1)
    print("ready", flush=True)
    time.sleep(0.05)
    for k in range(20):
        a = 0.1 * k
        t = 10_000_000 * (k + 1)
        images.append(t, image=np.full(({H}, {W}), k, np.uint16))
        live.append(t, image_index=np.uint64(k),
                    source_position=[0.4 * math.cos(a), 0.4 * math.sin(a), 0.0],
                    detector_position=[-0.6 * math.cos(a), -0.6 * math.sin(a), 0.0],
                    detector_u=[-math.sin(a), math.cos(a), 0.0],
                    detector_v=[0.0, 0.0, -1.0],
                    pixel_size=[150e-6, 150e-6],
                    voltage_kv=120.0 + k, current_ua=50.0, flags=np.uint32(0))
        time.sleep(0.01)
    scan.finalize()
    print("done", flush=True)
    """
).format(H=H, W=W)


def test_cross_process_live_projections_swmr(tmp_path):
    scan_dir = tmp_path / "live_scan"
    child = subprocess.Popen([sys.executable, "-c", LIVE_RECORDER, str(scan_dir)],
                             stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                             env=os.environ.copy())
    try:
        line = child.stdout.readline().strip()
        assert line == "ready", f"recorder exited early ({line!r}):\n{child.stderr.read()}"
        # Master file is locked while the writer process holds ScanWriter open.
        with pytest.raises(rbscan.Error):
            rbscan.ScanReader(scan_dir)

        img_reader = None
        geo_reader = None
        seen_kv = []
        seen_px = []
        deadline = time.monotonic() + 30
        while len(seen_kv) < 20 and time.monotonic() < deadline:
            if img_reader is None:
                try:
                    img_reader = rbscan.SeriesReader.open_segments(
                        scan_dir, "sensors/detector_0", "image")
                except rbscan.Error:
                    pass
            else:
                img_reader.refresh()
            if geo_reader is None:
                try:
                    geo_reader = rbscan.SeriesReader.open_segments(
                        scan_dir, "acquisitions/ct_0", "live_projections")
                except rbscan.Error:
                    pass
            else:
                geo_reader.refresh()

            if img_reader is not None and geo_reader is not None:
                while len(seen_kv) < len(geo_reader):
                    idx = len(seen_kv)
                    img_idx = int(geo_reader.read_sample("image_index", idx))
                    if img_idx >= len(img_reader):
                        break
                    assert img_idx == idx
                    seen_kv.append(float(geo_reader.read_sample("voltage_kv", idx)))
                    seen_px.append(int(img_reader.read_sample("image", img_idx)[0, 0]))
            time.sleep(0.005)

        assert child.stdout.readline().strip() == "done"
        child.wait(timeout=30)
        assert child.returncode == 0, child.stderr.read()
    finally:
        if child.poll() is None:
            child.kill()
            child.wait(timeout=10)

    assert seen_kv == [120.0 + k for k in range(20)]
    assert seen_px == list(range(20))

    # Immediately after finalize(), ScanReader opens cleanly and complete == True.
    reader = rbscan.ScanReader(scan_dir)
    assert reader.complete
    assert reader["acquisitions/ct_0"]["live_projections"].read("voltage_kv").tolist() == seen_kv
    report = rbscan.validate(scan_dir)
    assert report["ok"], report["issues"]
