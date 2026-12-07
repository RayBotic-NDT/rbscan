import numpy as np

import rbscan

H, W = 6, 8
DETECTOR = dict(frame_id="det", simulated=True, sensor_width=W, sensor_height=H,
                pixel_pitch_u_um=100.0, pixel_pitch_v_um=100.0)


def write_scan(path):
    with rbscan.ScanWriter.create(path) as scan:
        det = scan.add_node("detector_0", "raybotic.xray_detector", DETECTOR)
        images = det.segmented_series("image", dims={"height": H, "width": W}, segment_size=2)
        for i in range(5):
            images.append(i, image=np.full((H, W), i, np.uint16))
        vol = np.ones((3, H, W), np.float32)
        for name in ("a", "b"):
            rbscan.write_volume(scan, name, vol, np.eye(4), segment_size=2)


def test_remove_nodes_and_compact(tmp_path):
    write_scan(tmp_path)
    r = rbscan.remove_nodes(tmp_path, ["volumes/a"])
    assert r["removed"] == ["volumes/a"]
    assert r["segment_bytes"] > 0
    assert r["master_bytes_after"] > 0
    assert not (tmp_path / "volumes" / "a").exists()
    reader = rbscan.ScanReader(tmp_path)
    assert reader.node_paths("volumes") == ["volumes/b"]
    del reader
    c = rbscan.compact(tmp_path)
    assert c["bytes_after"] <= c["bytes_before"]
    assert rbscan.validate(tmp_path)["ok"]


def test_deleted_images(tmp_path):
    write_scan(tmp_path)
    scan = rbscan.ScanWriter.open(tmp_path)
    scan.node("sensors/detector_0").set_attribute("deleted_images", [3, 1])
    scan.finalize()
    reader = rbscan.ScanReader(tmp_path)
    assert rbscan.deleted_images(reader["sensors/detector_0"]) == [1, 3]
