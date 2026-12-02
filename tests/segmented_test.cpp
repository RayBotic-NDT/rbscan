#include <gtest/gtest.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <optional>
#include <raybotic/scan/rbscan.hpp>
#include <raybotic/scan/schema_helpers.hpp>
#include <thread>
#include <vector>

#include "test_util.hpp"

namespace rs = raybotic::scan;
using rbscan_test::TempDir;

namespace {

constexpr std::uint64_t H = 48;
constexpr std::uint64_t W = 64;

rs::Attributes detector_attributes() {
    return {{"frame_id", std::string("scan_detector")},
            {"simulated", true},
            {"sensor_width", std::int64_t{W}},
            {"sensor_height", std::int64_t{H}},
            {"pixel_pitch_u_um", 139.0},
            {"pixel_pitch_v_um", 139.0}};
}

/// Pixel value that encodes sample and position, to catch any mix-up.
std::uint16_t pixel(std::uint64_t i, std::uint64_t y, std::uint64_t x) {
    return static_cast<std::uint16_t>((i * 7 + y * 3 + x) & 0xFFFF);
}

std::vector<std::uint16_t> image(std::uint64_t i) {
    std::vector<std::uint16_t> img(H * W);
    for (std::uint64_t y = 0; y < H; ++y) {
        for (std::uint64_t x = 0; x < W; ++x) img[y * W + x] = pixel(i, y, x);
    }
    return img;
}

void check_images(const rs::SeriesReader& s, std::uint64_t n) {
    ASSERT_EQ(s.size(), n);
    const auto all = s.read("image");
    ASSERT_EQ(all.shape(), (rs::Shape{n, H, W}));
    const auto px = all.values<std::uint16_t>();
    for (std::uint64_t i = 0; i < n; ++i) {
        ASSERT_EQ(px[i * H * W + 5 * W + 9], pixel(i, 5, 9)) << "sample " << i;
        ASSERT_EQ(px[i * H * W + (H - 1) * W + (W - 1)], pixel(i, H - 1, W - 1)) << i;
    }
    const auto t = s.time();
    for (std::uint64_t i = 0; i < n; ++i)
        ASSERT_EQ(t[i], static_cast<std::int64_t>(1000 * i));
}

}  // namespace

class SegmentedCompression : public ::testing::TestWithParam<rs::Compression> {};

TEST_P(SegmentedCompression, SplitsIntoSegmentsAndReadsBack) {
    TempDir dir;
    constexpr std::uint64_t n = 23;
    {
        auto scan = rs::ScanWriter::create(dir.path());
        auto det =
            scan.add_node("detector_0", "raybotic.xray_detector", detector_attributes());
        rs::SegmentOptions opt;
        opt.segment_size = 5;
        opt.threads = 4;
        opt.max_pending = 3;
        opt.flush_every = 2;
        opt.compression.method = GetParam();
        auto images = det.segmented_series("image", {{"height", H}, {"width", W}}, opt);
        for (std::uint64_t i = 0; i < n; ++i) {
            const auto img = image(i);
            images.append(static_cast<std::int64_t>(1000 * i),
                          {{"image", rs::view(img.data(), {H, W})}});
        }
        EXPECT_EQ(images.size(), n);
        EXPECT_EQ(images.segment_count(), 5u);
        scan.finalize();
    }
    const auto seg_dir = dir.path() / "sensors" / "detector_0" / "image";
    EXPECT_TRUE(std::filesystem::exists(seg_dir / "seg_000004.h5"));
    EXPECT_FALSE(std::filesystem::exists(seg_dir / "seg_000005.h5"));

    auto scan = rs::ScanReader::open(dir.path() / rs::master_file_name);
    auto node = scan.node("sensors/detector_0");
    EXPECT_EQ(node.series_names(), (std::vector<std::string>{"image"}));
    auto images = node.series("image");
    EXPECT_EQ(images.storage(), rs::Storage::Segmented);
    EXPECT_EQ(images.dtype("image"), rs::DType::UInt16);
    check_images(images, n);
    // A range across a segment border.
    const auto part = images.read("image", 3, 4);
    EXPECT_EQ(part.values<std::uint16_t>()[3 * H * W], pixel(6, 0, 0));
}

INSTANTIATE_TEST_SUITE_P(All, SegmentedCompression,
                         ::testing::Values(rs::Compression::None,
                                           rs::Compression::Deflate,
                                           rs::Compression::ShuffleDeflate,
                                           rs::Compression::BitshuffleLZ4));

TEST(Segmented, CompressionShrinksSmoothImages) {
    TempDir dir;
    std::uint64_t raw = 0;
    {
        auto scan = rs::ScanWriter::create(dir.path());
        auto det =
            scan.add_node("detector_0", "raybotic.xray_detector", detector_attributes());
        auto images = det.segmented_series("image", {{"height", H}, {"width", W}});
        for (std::uint64_t i = 0; i < 10; ++i) {
            const auto img = image(i);
            images.append(static_cast<std::int64_t>(i),
                          {{"image", rs::view(img.data(), {H, W})}});
            raw += H * W * 2;
        }
    }
    const auto file = dir.path() / "sensors/detector_0/image/seg_000000.h5";
    EXPECT_LT(std::filesystem::file_size(file), raw / 2);
}

TEST(Segmented, LiveReadWhileRecording) {
    TempDir dir;
    auto scan = rs::ScanWriter::create(dir.path());
    auto det =
        scan.add_node("detector_0", "raybotic.xray_detector", detector_attributes());
    rs::SegmentOptions opt;
    opt.segment_size = 4;
    opt.flush_every = 0;
    auto images = det.segmented_series("image", {{"height", H}, {"width", W}}, opt);
    for (std::uint64_t i = 0; i < 6; ++i) {
        const auto img = image(i);
        images.append(static_cast<std::int64_t>(1000 * i),
                      {{"image", rs::view(img.data(), {H, W})}});
    }
    images.flush();

    // The master is still open for writing, so read the segments directly;
    // the second segment is open in SWMR mode.
    auto live =
        rs::SeriesReader::open_segments(dir.path(), "sensors/detector_0", "image");
    check_images(live, 6);
    for (std::uint64_t i = 6; i < 9; ++i) {
        const auto img = image(i);
        images.append(static_cast<std::int64_t>(1000 * i),
                      {{"image", rs::view(img.data(), {H, W})}});
    }
    images.flush();
    live.refresh();
    check_images(live, 9);
    scan.finalize();
    check_images(
        rs::ScanReader::open(dir.path()).node("sensors/detector_0").series("image"), 9);
}

TEST(Segmented, RefreshWhileOtherThreadsRead) {
    TempDir dir;
    auto scan = rs::ScanWriter::create(dir.path());
    auto det =
        scan.add_node("detector_0", "raybotic.xray_detector", detector_attributes());
    rs::SegmentOptions opt;
    opt.segment_size = 1;  // a new segment file per image, as the live view records
    opt.flush_every = 0;
    auto images = det.segmented_series("image", {{"height", H}, {"width", W}}, opt);
    auto add = [&](std::uint64_t i) {
        const auto img = image(i);
        images.append(static_cast<std::int64_t>(1000 * i),
                      {{"image", rs::view(img.data(), {H, W})}});
        images.flush();
    };
    add(0);
    auto live =
        rs::SeriesReader::open_segments(dir.path(), "sensors/detector_0", "image");

    std::atomic<bool> stop{false};
    std::atomic<int> bad{0};
    std::vector<std::thread> readers;
    for (int t = 0; t < 4; ++t) {
        readers.emplace_back([&] {
            while (!stop.load()) {
                const auto n = live.size();
                const auto i = n - 1;
                const auto a = live.read_sample("image", i);
                if (a.values<std::uint16_t>()[5] != pixel(i, 0, 5)) ++bad;
            }
        });
    }
    for (std::uint64_t i = 1; i < 40; ++i) {
        add(i);
        live.refresh();
    }
    stop = true;
    for (auto& r : readers) r.join();
    EXPECT_EQ(bad.load(), 0);
    EXPECT_EQ(live.size(), 40u);
    scan.finalize();
}

TEST(Segmented, OtherProcessWriterIsLinkedOnFinalize) {
    TempDir dir;
    auto scan = rs::ScanWriter::create(dir.path());
    // The "camera process" only knows the scan directory, the node path and
    // the schema; the master never declared the node.
    const rs::Attributes cam_attrs = {{"frame_id", std::string("cell_cam")},
                                      {"simulated", false},
                                      {"width", std::int64_t{8}},
                                      {"height", std::int64_t{6}},
                                      {"channels", std::int64_t{3}},
                                      {"encoding", std::string("rgb8")}};
    std::thread camera([&] {
        auto cam = rs::SegmentedSeriesWriter::open(dir.path(), "sensors/cell_cam",
                                                   "raybotic.camera", "image", {}, {},
                                                   cam_attrs);
        EXPECT_EQ(cam.sample_shape("image"), (rs::Shape{6, 8, 3}));
        std::vector<std::uint8_t> rgb(6 * 8 * 3);
        for (int i = 0; i < 12; ++i) {
            std::fill(rgb.begin(), rgb.end(), static_cast<std::uint8_t>(i));
            cam.append(i, {{"image", rs::view(rgb.data(), {6, 8, 3})}});
        }
        cam.close();
    });
    camera.join();
    scan.finalize();

    auto node = rs::ScanReader::open(dir.path()).node("sensors/cell_cam");
    EXPECT_EQ(node.schema().id(), "raybotic.camera/1");
    EXPECT_EQ(std::get<std::string>(*node.attribute("encoding")), "rgb8");
    auto s = node.series("image");
    ASSERT_EQ(s.size(), 12u);
    EXPECT_EQ(s.read_sample("image", 11).values<std::uint8_t>()[17], 11);
}

TEST(Segmented, RebuildLinksLateSegments) {
    TempDir dir;
    rs::ScanWriter::create(dir.path()).finalize();
    {
        auto w = rs::SegmentedSeriesWriter::open(
            dir.path(), "sensors/detector_0", "raybotic.xray_detector", "image",
            {{"height", H}, {"width", W}}, {}, detector_attributes());
        const auto img = image(0);
        w.append(0, {{"image", rs::view(img.data(), {H, W})}});
    }  // closed by the destructor
    EXPECT_FALSE(rs::ScanReader::open(dir.path()).has_node("sensors/detector_0"));
    rs::ScanWriter::rebuild(dir.path());
    auto reader = rs::ScanReader::open(dir.path());
    EXPECT_TRUE(reader.complete());
    check_images(reader.node("sensors/detector_0").series("image"), 1);
}

TEST(Segmented, RefusesMixingRecordingsAndMissingDims) {
    TempDir dir;
    auto scan = rs::ScanWriter::create(dir.path());
    auto det =
        scan.add_node("detector_0", "raybotic.xray_detector", detector_attributes());
    EXPECT_THROW((void)det.segmented_series("image"), rs::Error);  // height/width unknown
    EXPECT_THROW((void)det.series("image"), rs::Error);  // segmented, not inline
    {
        auto images = det.segmented_series("image", {{"height", H}, {"width", W}});
        const auto img = image(0);
        images.append(0, {{"image", rs::view(img.data(), {H, W})}});
        images.close();
        EXPECT_THROW(images.append(1, {{"image", rs::view(img.data(), {H, W})}}),
                     rs::Error);
    }
    EXPECT_THROW((void)rs::SegmentedSeriesWriter::open(dir.path(), "sensors/detector_0",
                                                       "raybotic.xray_detector", "image",
                                                       {{"height", H}, {"width", W}}),
                 rs::Error);  // segments of another recording exist
}

TEST(Segmented, FloatProjectionsWhenTheSchemaAllowsThem) {
    TempDir dir;
    {
        auto scan = rs::ScanWriter::create(dir.path());
        auto det =
            scan.add_node("detector_0", "raybotic.xray_detector", detector_attributes());
        rs::SegmentOptions opt;
        opt.dtypes = {{"image", rs::DType::Int32}};
        EXPECT_THROW(
            (void)det.segmented_series("image", {{"height", H}, {"width", W}}, opt),
            rs::Error);  // not allowed for detector images
        opt.dtypes = {{"image", rs::DType::Float32}};
        auto images = det.segmented_series("image", {{"height", H}, {"width", W}}, opt);
        std::vector<float> img(H * W, 0.25f);
        img[7] = -1.5f;  // corrected data can be negative
        images.append(0, {{"image", rs::view(img.data(), {H, W})}});
    }
    const auto scan = rs::ScanReader::open(dir.path());
    const auto images = scan.node("sensors/detector_0").series("image");
    EXPECT_EQ(images.dtype("image"), rs::DType::Float32);
    EXPECT_FLOAT_EQ(images.read_sample("image", 0).values<float>()[7], -1.5f);
    EXPECT_TRUE(rs::validate(dir.path()).ok()) << rs::to_text(rs::validate(dir.path()));
}

TEST(Segmented, BitshuffleLz4OddSizesAndAllReadPaths) {
    // 33 x 29 = 957 elements: one full block of float32 (2048) does not fit,
    // so there is a short block of 952 elements (row = 119, odd) plus 5 raw
    // leftover elements.
    constexpr std::uint64_t h = 33;
    constexpr std::uint64_t w = 29;
    constexpr std::uint64_t n = 7;
    const auto value = [](std::uint64_t i, std::uint64_t k) {
        return static_cast<float>(i) * 1000.0f + static_cast<float>(k) * 0.37f - 50.0f;
    };
    TempDir dir;
    {
        auto scan = rs::ScanWriter::create(dir.path());
        auto attrs = detector_attributes();
        attrs["sensor_width"] = std::int64_t{w};
        attrs["sensor_height"] = std::int64_t{h};
        auto det = scan.add_node("detector_0", "raybotic.xray_detector", attrs);
        rs::SegmentOptions opt;
        opt.segment_size = 3;
        opt.dtypes = {{"image", rs::DType::Float32}};
        opt.compression.method = rs::Compression::BitshuffleLZ4;
        auto images = det.segmented_series("image", {{"height", h}, {"width", w}}, opt);
        std::vector<float> img(h * w);
        for (std::uint64_t i = 0; i < n; ++i) {
            for (std::uint64_t k = 0; k < h * w; ++k) img[k] = value(i, k);
            images.append(static_cast<std::int64_t>(i),
                          {{"image", rs::view(img.data(), {h, w})}});
        }
    }
    const auto check = [&](const rs::SeriesReader& s, const char* how) {
        ASSERT_EQ(s.size(), n) << how;
        const auto all = s.read("image").values<float>();
        for (std::uint64_t i = 0; i < n; ++i) {
            for (std::uint64_t k = 0; k < h * w; ++k) {
                ASSERT_EQ(all[i * h * w + k], value(i, k))
                    << how << " sample " << i << " " << k;
            }
        }
        const auto one = s.read_sample("image", 4).values<float>();
        ASSERT_EQ(one[h * w - 1], value(4, h * w - 1)) << how;
    };
    // Segment files directly (rbscan's own decoder) ...
    check(rs::SeriesReader::open_segments(dir.path(), "sensors/detector_0", "image"),
          "segments");
    // ... and the virtual dataset in the master file (HDF5 + registered filter).
    const auto scan = rs::ScanReader::open(dir.path());
    check(scan.node("sensors/detector_0").series("image"), "master");
    EXPECT_TRUE(rs::validate(dir.path()).ok()) << rs::to_text(rs::validate(dir.path()));
}

TEST(Segmented, LiveProjectionsConcurrentReadWrite) {
    namespace sc = raybotic::scan::schemas;
    constexpr std::uint64_t N = 50;
    constexpr std::uint64_t seg_size = 17;  // exercises 2 segment rollovers (0, 1, 2)

    auto make_row = [](std::uint64_t k) {
        sc::ct_acquisition::LiveProjectionsRow r;
        r.time_ns = static_cast<std::int64_t>(10'000'000 * (k + 1));
        r.image_index = k;
        r.scan_pose_index = k;
        const double a = 0.05 * static_cast<double>(k);
        const double c = std::cos(a);
        const double s = std::sin(a);
        r.source_position = {0.4 * c, 0.4 * s, 0.01 * static_cast<double>(k)};
        r.detector_position = {-0.6 * c, -0.6 * s, -0.01 * static_cast<double>(k)};
        r.detector_u = {-s, c, 0.0};
        r.detector_v = {0.0, 0.0, -1.0};
        r.pixel_size = {1.39e-4, 1.39e-4};
        r.projection_matrix =
            rs::projection_matrix(r.source_position, r.detector_position, r.detector_u,
                                  r.detector_v, r.pixel_size[0], r.pixel_size[1], W, H);
        r.voltage_kv = 120.0 + 0.25 * static_cast<double>(k);
        r.current_ua = 80.0 + 0.5 * static_cast<double>(k);
        r.integration_time_ms = 10.0;
        r.flags = 0;
        return r;
    };

    TempDir dir;

    // Startup race: before any segment exists, open_segments() throws rs::Error.
    EXPECT_THROW(
        (void)rs::SeriesReader::open_segments(dir.path(), "sensors/detector_0", "image"),
        rs::Error);
    EXPECT_THROW((void)rs::SeriesReader::open_segments(dir.path(), "acquisitions/ct_0",
                                                       "live_projections"),
                 rs::Error);

    std::atomic<bool> writer_ready{false};
    std::atomic<bool> writer_finalizing{false};
    std::atomic<std::uint64_t> read_before_finalize{0};
    std::atomic<bool> saw_master_locked{false};
    std::atomic<int> open_retries{0};
    std::vector<sc::ct_acquisition::LiveProjectionsRow> live_rows;
    std::vector<std::uint16_t> live_pixels;
    std::string reader_error;

    std::thread reader([&] {
        try {
            // Wait until the writer has created the scan (and verify master lock).
            while (!writer_ready.load(std::memory_order_acquire)) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            try {
                (void)rs::ScanReader::open(dir.path());
            } catch (const rs::Error&) {
                saw_master_locked.store(true, std::memory_order_relaxed);
            }

            std::optional<rs::SeriesReader> img_reader;
            std::optional<rs::SeriesReader> geo_reader;
            const auto deadline =
                std::chrono::steady_clock::now() + std::chrono::seconds(30);
            while (live_rows.size() < N && std::chrono::steady_clock::now() < deadline) {
                if (!img_reader) {
                    try {
                        img_reader = rs::SeriesReader::open_segments(
                            dir.path(), "sensors/detector_0", "image");
                    } catch (const rs::Error&) {
                        ++open_retries;
                    }
                } else {
                    img_reader->refresh();
                }
                if (!geo_reader) {
                    try {
                        geo_reader = rs::SeriesReader::open_segments(
                            dir.path(), "acquisitions/ct_0", "live_projections");
                    } catch (const rs::Error&) {
                        ++open_retries;
                    }
                } else {
                    geo_reader->refresh();
                }

                if (img_reader && geo_reader) {
                    const std::uint64_t g_avail = geo_reader->size();
                    const std::uint64_t i_avail = img_reader->size();
                    while (live_rows.size() < g_avail) {
                        const std::uint64_t idx = live_rows.size();
                        const auto rows = sc::ct_acquisition::read_live_projections_rows(
                            *geo_reader, idx, 1);
                        if (rows.size() != 1) {
                            throw rs::Error("missing live_projections row " +
                                            std::to_string(idx));
                        }
                        const auto& r = rows.front();
                        if (r.image_index >= i_avail) break;  // wait for image flush
                        const auto img = img_reader->read_sample("image", r.image_index);
                        const auto px = img.values<std::uint16_t>();
                        live_rows.push_back(r);
                        live_pixels.push_back(px[5 * W + 9]);
                        if (!writer_finalizing.load(std::memory_order_acquire)) {
                            read_before_finalize.fetch_add(1, std::memory_order_relaxed);
                        }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        } catch (const std::exception& e) {
            reader_error = e.what();
        }
    });

    std::thread writer([&] {
        auto scan = rs::ScanWriter::create(dir.path());
        auto src = scan.add_node("source_0", "raybotic.xray_source",
                                 {{"frame_id", std::string("scan_source")},
                                  {"simulated", true},
                                  {"voltage_min_kv", 20.0},
                                  {"voltage_max_kv", 225.0},
                                  {"current_max_ua", 1000.0},
                                  {"power_max_w", 320.0}});
        (void)src;
        auto det =
            scan.add_node("detector_0", "raybotic.xray_detector", detector_attributes());
        sc::ct_acquisition::Attributes acq_attrs;
        acq_attrs.type = "ct_scan";
        acq_attrs.source = "sensors/source_0";
        acq_attrs.detector = "sensors/detector_0";
        acq_attrs.world_frame = "world";
        auto acq = sc::ct_acquisition::add(scan, "ct_0", acq_attrs);

        rs::SegmentOptions img_opt;
        img_opt.segment_size = seg_size;
        img_opt.swmr = true;
        img_opt.flush_every = 1;
        auto images =
            det.segmented_series("image", {{"height", H}, {"width", W}}, img_opt);

        rs::SegmentOptions geo_opt;
        geo_opt.segment_size = seg_size;
        geo_opt.swmr = true;
        geo_opt.flush_every = 1;
        auto live = acq.segmented_series("live_projections", {}, geo_opt);

        writer_ready.store(true, std::memory_order_release);
        // Brief pause so reader hits open_segments() retry & master lock before seg 0.
        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        for (std::uint64_t k = 0; k < N; ++k) {
            const auto row = make_row(k);
            const auto img = image(k);
            images.append(row.time_ns, {{"image", rs::view(img.data(), {H, W})}});
            sc::ct_acquisition::append(live, row);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        writer_finalizing.store(true, std::memory_order_release);
        scan.finalize();
    });

    writer.join();
    reader.join();

    ASSERT_TRUE(reader_error.empty()) << reader_error;
    EXPECT_TRUE(saw_master_locked.load());
    EXPECT_GT(open_retries.load(), 0);
    // Nearly all samples should be observed live before finalize() starts
    // (at most one flush behind during steady-state 10 ms cadence).
    EXPECT_GE(read_before_finalize.load(), N - 2);
    ASSERT_EQ(live_rows.size(), N);
    ASSERT_EQ(live_pixels.size(), N);

    // Check every row read live matches the written data across all fields.
    for (std::uint64_t k = 0; k < N; ++k) {
        const auto expected = make_row(k);
        const auto& got = live_rows[k];
        EXPECT_EQ(got.time_ns, expected.time_ns) << "row " << k;
        EXPECT_EQ(got.image_index, expected.image_index) << "row " << k;
        ASSERT_TRUE(got.scan_pose_index.has_value()) << "row " << k;
        EXPECT_EQ(*got.scan_pose_index, *expected.scan_pose_index) << "row " << k;
        EXPECT_EQ(got.source_position, expected.source_position) << "row " << k;
        EXPECT_EQ(got.detector_position, expected.detector_position) << "row " << k;
        EXPECT_EQ(got.detector_u, expected.detector_u) << "row " << k;
        EXPECT_EQ(got.detector_v, expected.detector_v) << "row " << k;
        EXPECT_EQ(got.pixel_size, expected.pixel_size) << "row " << k;
        ASSERT_TRUE(got.projection_matrix.has_value()) << "row " << k;
        EXPECT_EQ(*got.projection_matrix, *expected.projection_matrix) << "row " << k;
        EXPECT_DOUBLE_EQ(got.voltage_kv, expected.voltage_kv) << "row " << k;
        EXPECT_DOUBLE_EQ(got.current_ua, expected.current_ua) << "row " << k;
        ASSERT_TRUE(got.integration_time_ms.has_value()) << "row " << k;
        EXPECT_DOUBLE_EQ(*got.integration_time_ms, *expected.integration_time_ms)
            << "row " << k;
        EXPECT_EQ(got.flags, expected.flags) << "row " << k;
        EXPECT_EQ(live_pixels[k], pixel(k, 5, 9)) << "row " << k;
    }

    // Segment rollovers created 3 segment files (0, 1, 2).
    const auto geo_dir = dir.path() / "acquisitions" / "ct_0" / "live_projections";
    EXPECT_TRUE(std::filesystem::exists(geo_dir / "seg_000002.h5"));
    EXPECT_FALSE(std::filesystem::exists(geo_dir / "seg_000003.h5"));

    // Post-finalize checks: master opens cleanly, complete() == true, data matches.
    const auto scan = rs::ScanReader::open(dir.path());
    EXPECT_TRUE(scan.complete());
    const auto acq_node = scan.node("acquisitions/ct_0");
    EXPECT_TRUE(acq_node.has_series("live_projections"));
    const auto master_rows = sc::ct_acquisition::read_live_projections_rows(acq_node);
    ASSERT_EQ(master_rows.size(), N);
    const auto master_imgs = scan.node("sensors/detector_0")
                                 .series("image")
                                 .read("image")
                                 .values<std::uint16_t>();
    for (std::uint64_t k = 0; k < N; ++k) {
        EXPECT_EQ(master_rows[k].time_ns, live_rows[k].time_ns);
        EXPECT_EQ(master_rows[k].image_index, live_rows[k].image_index);
        EXPECT_EQ(master_rows[k].source_position, live_rows[k].source_position);
        EXPECT_EQ(master_rows[k].detector_position, live_rows[k].detector_position);
        EXPECT_EQ(master_rows[k].detector_u, live_rows[k].detector_u);
        EXPECT_EQ(master_rows[k].detector_v, live_rows[k].detector_v);
        EXPECT_EQ(master_rows[k].pixel_size, live_rows[k].pixel_size);
        EXPECT_EQ(master_rows[k].projection_matrix, live_rows[k].projection_matrix);
        EXPECT_EQ(master_rows[k].voltage_kv, live_rows[k].voltage_kv);
        EXPECT_EQ(master_rows[k].current_ua, live_rows[k].current_ua);
        EXPECT_EQ(master_rows[k].flags, live_rows[k].flags);
        EXPECT_EQ(master_imgs[k * H * W + 5 * W + 9], live_pixels[k]);
    }

    const auto report = rs::validate(dir.path());
    EXPECT_TRUE(report.ok()) << rs::to_text(report);
    EXPECT_EQ(report.count(rs::Severity::Warning), 0u) << rs::to_text(report);
}

TEST(Segmented, MultiFieldSwmrHeterogeneousChunkSizesAndFlushVisibility) {
    namespace sc = raybotic::scan::schemas;
    TempDir dir;
    auto scan = rs::ScanWriter::create(dir.path());
    sc::ct_acquisition::Attributes acq_attrs;
    acq_attrs.type = "ct_scan";
    acq_attrs.source = "sensors/source_0";
    acq_attrs.detector = "sensors/detector_0";
    acq_attrs.world_frame = "world";
    auto acq = sc::ct_acquisition::add(scan, "ct_0", acq_attrs);

    // Small chunk_bytes gives different chunk_samples per field (e.g. 96B
    // projection_matrix -> 2 samples/chunk, 24B source_position -> 10, 4B flags -> 15).
    rs::SegmentOptions opt;
    opt.segment_size = 15;
    opt.chunk_bytes = 256;
    opt.swmr = true;
    opt.flush_every = 1;
    auto live = acq.segmented_series("live_projections", {}, opt);

    std::optional<rs::SeriesReader> reader;
    for (std::uint64_t k = 0; k < 35; ++k) {
        const double kd = static_cast<double>(k);
        sc::ct_acquisition::LiveProjectionsRow r;
        r.time_ns = static_cast<std::int64_t>(1000 * (k + 1));
        r.image_index = k;
        r.source_position = {1.0 * kd, 2.0 * kd, 3.0 * kd};
        r.detector_position = {-1.0 * kd, -2.0 * kd, -3.0 * kd};
        r.detector_u = {1.0, 0.0, 0.0};
        r.detector_v = {0.0, 1.0, 0.0};
        r.pixel_size = {1e-4, 2e-4};
        r.voltage_kv = 100.0 + kd;
        r.current_ua = 50.0 + kd;
        r.flags = static_cast<std::uint32_t>(k % 4);
        sc::ct_acquisition::append(live, r);
        live.flush();

        if (!reader) {
            reader = rs::SeriesReader::open_segments(dir.path(), "acquisitions/ct_0",
                                                     "live_projections");
        } else {
            reader->refresh();
        }
        // Immediately after flush(), sample k must be visible with complete fields.
        ASSERT_EQ(reader->size(), k + 1) << "sample " << k;
        const auto rows = sc::ct_acquisition::read_live_projections_rows(*reader, k, 1);
        ASSERT_EQ(rows.size(), 1u) << "sample " << k;
        EXPECT_EQ(rows[0].time_ns, r.time_ns) << "sample " << k;
        EXPECT_EQ(rows[0].image_index, r.image_index) << "sample " << k;
        EXPECT_EQ(rows[0].source_position, r.source_position) << "sample " << k;
        EXPECT_EQ(rows[0].detector_position, r.detector_position) << "sample " << k;
        EXPECT_EQ(rows[0].pixel_size, r.pixel_size) << "sample " << k;
        EXPECT_DOUBLE_EQ(rows[0].voltage_kv, r.voltage_kv) << "sample " << k;
        EXPECT_DOUBLE_EQ(rows[0].current_ua, r.current_ua) << "sample " << k;
        EXPECT_EQ(rows[0].flags, r.flags) << "sample " << k;
    }
    scan.finalize();
    const auto finalized = rs::ScanReader::open(dir.path());
    EXPECT_TRUE(finalized.complete());
    EXPECT_EQ(sc::ct_acquisition::read_live_projections_rows(
                  finalized.node("acquisitions/ct_0"))
                  .size(),
              35u);
}
