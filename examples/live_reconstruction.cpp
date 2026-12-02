// Live CT reconstruction example: follows a scan while it is still being
// recorded via SWMR segmented series (sensors/detector_0/image and
// acquisitions/ct_0/live_projections) without opening the locked master file.
//
// Self-contained demo (spawns a recorder thread + live reader):
//   rbscan_live_reconstruction <scan_dir> [projections=36] [size=64]
//
// Watch an external recording process:
//   rbscan_live_reconstruction --watch <scan_dir>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <numbers>
#include <optional>
#include <raybotic/scan/rbscan.hpp>
#include <raybotic/scan/schema_helpers.hpp>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;
namespace rs = raybotic::scan;
namespace src = raybotic::scan::schemas::xray_source;
namespace det = raybotic::scan::schemas::xray_detector;
namespace acq = raybotic::scan::schemas::ct_acquisition;

namespace {

constexpr double kFlatI0 = 52000.0;
constexpr double kFod = 0.4;
constexpr double kFdd = 1.0;
constexpr double kPixel = 1.5e-3;  // m (coarse pixels for a small demo)

double dot3(const std::array<double, 3>& a, const std::array<double, 3>& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}

std::array<double, 3> sub3(const std::array<double, 3>& a,
                           const std::array<double, 3>& b) {
    return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}

std::array<double, 3> cross3(const std::array<double, 3>& a,
                             const std::array<double, 3>& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2],
            a[0] * b[1] - a[1] * b[0]};
}

/// Minimal incremental central-slice backprojector (z = 0) to demonstrate
/// consuming each (live_projections row, detector image) pair as it arrives.
struct LiveSliceBackprojector {
    std::size_t grid{64};
    double voxel_m{1.2e-3};
    std::vector<float> slice;
    std::uint64_t count{0};

    LiveSliceBackprojector(std::size_t n, double voxel)
        : grid(n), voxel_m(voxel), slice(n * n, 0.0f) {}

    void update(const acq::LiveProjectionsRow& g, const rs::Array& image) {
        const auto h = static_cast<std::size_t>(image.shape()[0]);
        const auto w = static_cast<std::size_t>(image.shape()[1]);
        const auto px = image.values<std::uint16_t>();

        const auto n = cross3(g.detector_u, g.detector_v);
        const auto sd = sub3(g.detector_position, g.source_position);
        const double sd_dot_n = dot3(sd, n);
        const double half = 0.5 * static_cast<double>(grid - 1);
        const double cu = 0.5 * static_cast<double>(w - 1);
        const double cv = 0.5 * static_cast<double>(h - 1);

        for (std::size_t iy = 0; iy < grid; ++iy) {
            const double wy = (static_cast<double>(iy) - half) * voxel_m;
            for (std::size_t ix = 0; ix < grid; ++ix) {
                const double wx = (static_cast<double>(ix) - half) * voxel_m;
                const std::array<double, 3> d = sub3({wx, wy, 0.0}, g.source_position);
                const double denom = dot3(d, n);
                if (std::abs(denom) < 1e-12) continue;
                const double t = sd_dot_n / denom;
                if (t <= 0.0) continue;
                const std::array<double, 3> hit{
                    g.source_position[0] + t * d[0] - g.detector_position[0],
                    g.source_position[1] + t * d[1] - g.detector_position[1],
                    g.source_position[2] + t * d[2] - g.detector_position[2]};
                const double u = dot3(hit, g.detector_u) / g.pixel_size[0] + cu;
                const double v = dot3(hit, g.detector_v) / g.pixel_size[1] + cv;
                const auto iu = static_cast<std::int64_t>(std::llround(u));
                const auto iv = static_cast<std::int64_t>(std::llround(v));
                if (iu < 0 || iu >= static_cast<std::int64_t>(w) || iv < 0 ||
                    iv >= static_cast<std::int64_t>(h)) {
                    continue;
                }
                const std::size_t idx =
                    static_cast<std::size_t>(iv) * w + static_cast<std::size_t>(iu);
                const double raw = std::max(1.0, static_cast<double>(px[idx]));
                const double atten = std::max(0.0, -std::log(raw / kFlatI0));
                slice[iy * grid + ix] += static_cast<float>(atten);
            }
        }
        ++count;
    }

    /// Writes a live preview snapshot to <scan>/live/ (tolerated by rbscan validate).
    void write_snapshot(const fs::path& scan_dir) const {
        const fs::path live_dir = scan_dir / "live";
        fs::create_directories(live_dir);
        std::ofstream raw(live_dir / "volume.raw", std::ios::binary);
        raw.write(reinterpret_cast<const char*>(slice.data()),
                  static_cast<std::streamsize>(slice.size() * sizeof(float)));
        std::ofstream meta(live_dir / "volume.json");
        meta << "{\"dims\": [" << grid << ", " << grid << ", 1], \"voxel_m\": " << voxel_m
             << ", \"projections\": " << count << "}\n";
    }
};

/// Simulates a recording process writing both detector images and live_projections
/// with SWMR enabled and flush_every = 1.
void record_demo_scan(const fs::path& scan_dir, std::uint64_t n, std::uint64_t size) {
    auto scan = rs::ScanWriter::create(scan_dir, {.description = "live reco demo"}, true);

    src::Attributes sa;
    sa.frame_id = "scan_source";
    sa.simulated = true;
    auto source = src::add(scan, "source_0", sa);

    det::Attributes da;
    da.frame_id = "scan_detector";
    da.simulated = true;
    da.sensor_width = da.sensor_height = static_cast<std::uint32_t>(size);
    da.pixel_pitch_u_um = da.pixel_pitch_v_um = kPixel * 1e6;
    auto detector = det::add(scan, "detector_0", da);

    acq::Attributes aa;
    aa.type = "ct_scan";
    aa.source = source.path();
    aa.detector = detector.path();
    aa.world_frame = "world";
    auto acquisition = acq::add(scan, "ct_0", aa);

    rs::SegmentOptions opt;
    opt.segment_size = 12;  // small segments to exercise rollover
    opt.swmr = true;
    opt.flush_every = 1;
    auto images = detector.segmented_series(det::image_series,
                                            {{"height", size}, {"width", size}}, opt);
    auto live = acquisition.segmented_series(acq::live_projections_series, {}, opt);

    const std::int64_t t0 = std::chrono::duration_cast<std::chrono::nanoseconds>(
                                std::chrono::system_clock::now().time_since_epoch())
                                .count();
    std::vector<std::uint16_t> pixels(size * size);
    for (std::uint64_t k = 0; k < n; ++k) {
        const double a =
            2.0 * std::numbers::pi * static_cast<double>(k) / static_cast<double>(n);
        const double c = std::cos(a), s = std::sin(a);
        const std::int64_t t = t0 + static_cast<std::int64_t>(k) * 20'000'000;

        // Off-centre disc projected onto the detector.
        const double cx = 0.5 * static_cast<double>(size) * (1.0 + 0.3 * c);
        const double cy = 0.5 * static_cast<double>(size);
        const double r = 0.12 * static_cast<double>(size);
        for (std::uint64_t y = 0; y < size; ++y) {
            for (std::uint64_t x = 0; x < size; ++x) {
                const double dx = static_cast<double>(x) - cx;
                const double dy = static_cast<double>(y) - cy;
                pixels[y * size + x] = (dx * dx + dy * dy < r * r)
                                           ? 20000
                                           : static_cast<std::uint16_t>(kFlatI0);
            }
        }
        images.append(t, {{"image", rs::view(pixels.data(), {size, size})}});

        acq::LiveProjectionsRow row;
        row.time_ns = t;
        row.image_index = k;
        row.source_position = {kFod * c, kFod * s, 0.0};
        row.detector_position = {-(kFdd - kFod) * c, -(kFdd - kFod) * s, 0.0};
        row.detector_u = {-s, c, 0.0};
        row.detector_v = {0.0, 0.0, -1.0};
        row.pixel_size = {kPixel, kPixel};
        row.voltage_kv = 120.0;
        row.current_ua = 50.0;
        row.flags = 0;
        acq::append(live, row);

        std::this_thread::sleep_for(std::chrono::milliseconds(15));
    }
    scan.finalize();
}

/// Live reconstruction consumer loop: polls SWMR segments until the master file
/// unlocks and reports complete() == true.
void run_live_reconstructor(const fs::path& scan_dir,
                            const std::string& detector_node = "sensors/detector_0",
                            const std::string& acq_node = "acquisitions/ct_0") {
    using clock = std::chrono::steady_clock;
    constexpr auto idle_timeout = std::chrono::seconds(15);

    std::optional<rs::SeriesReader> images;
    std::optional<rs::SeriesReader> live;
    std::uint64_t next_row = 0;
    std::uint64_t skipped_invalid = 0;
    LiveSliceBackprojector reco(64, 1.2e-3);
    auto last_progress = clock::now();

    for (;;) {
        // 1. Open both segmented series (retry on Error while segments do not exist yet).
        if (!images) {
            try {
                images =
                    rs::SeriesReader::open_segments(scan_dir, detector_node, "image");
            } catch (const rs::Error&) {
            }
        } else {
            images->refresh();
        }
        if (!live) {
            try {
                live = rs::SeriesReader::open_segments(scan_dir, acq_node,
                                                       "live_projections");
            } catch (const rs::Error&) {
            }
        } else {
            live->refresh();
        }

        // 2. Consume all newly available (live_projections row, image) pairs.
        bool progressed = false;
        if (images && live) {
            const std::uint64_t geo_n = live->size();
            const std::uint64_t img_n = images->size();
            if (next_row < geo_n) {
                const auto rows =
                    acq::read_live_projections_rows(*live, next_row, geo_n - next_row);
                for (const auto& row : rows) {
                    if ((row.flags & 1u) != 0) {
                        ++skipped_invalid;
                        ++next_row;
                        progressed = true;
                        continue;
                    }
                    if (row.image_index >= img_n) {
                        break;  // wait until the matching detector image is flushed
                    }
                    const rs::Array img = images->read_sample("image", row.image_index);
                    reco.update(row, img);
                    ++next_row;
                    progressed = true;
                }
            }
        }

        if (progressed) {
            last_progress = clock::now();
            if (reco.count % 10 == 0) {
                reco.write_snapshot(scan_dir);
                std::printf(
                    "live: reconstructed %llu projections (skipped %llu invalid)\n",
                    static_cast<unsigned long long>(reco.count),
                    static_cast<unsigned long long>(skipped_invalid));
            }
            continue;
        }

        // 3. End-of-scan detection: once ScanWriter::finalize() finishes,
        //    ScanReader::open() succeeds and complete() returns true.
        bool finalized = false;
        try {
            const auto master = rs::ScanReader::open(scan_dir);
            finalized = master.complete();
        } catch (const rs::Error&) {
            // Master is still locked by ScanWriter: recording is in progress.
        }
        if (finalized) {
            // Drain one final refresh in case the last sample landed right before close.
            if (images) images->refresh();
            if (live) live->refresh();
            if (!live || next_row >= live->size()) break;
            continue;
        }

        if (clock::now() - last_progress > idle_timeout) {
            throw rs::Error("live reconstruction timed out waiting for new projections");
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }

    reco.write_snapshot(scan_dir);
    const float peak = *std::max_element(reco.slice.begin(), reco.slice.end());
    std::printf(
        "done: %llu projections reconstructed, peak backprojection = %.3f, "
        "snapshot in %s/live/volume.raw\n",
        static_cast<unsigned long long>(reco.count), peak, scan_dir.string().c_str());
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr,
                     "usage: %s [--watch] <scan_dir> [projections=36] [size=64]\n",
                     argv[0]);
        return 2;
    }
    const bool watch_only = std::string(argv[1]) == "--watch";
    if (watch_only && argc < 3) {
        std::fprintf(stderr, "usage: %s --watch <scan_dir>\n", argv[0]);
        return 2;
    }
    const fs::path scan_dir = watch_only ? argv[2] : argv[1];
    const std::uint64_t n =
        (!watch_only && argc > 2) ? std::strtoull(argv[2], nullptr, 10) : 36;
    const std::uint64_t size =
        (!watch_only && argc > 3) ? std::strtoull(argv[3], nullptr, 10) : 64;

    try {
        if (watch_only) {
            run_live_reconstructor(scan_dir);
        } else {
            std::thread recorder(record_demo_scan, scan_dir, n, size);
            run_live_reconstructor(scan_dir);
            recorder.join();

            const auto report = rs::validate(scan_dir);
            std::printf("validate: %s\n", report.ok() ? "OK" : "FAILED");
            if (!report.ok()) {
                std::fprintf(stderr, "%s", rs::to_text(report).c_str());
                return 1;
            }
        }
    } catch (const std::exception& e) {
        std::fprintf(stderr, "error: %s\n", e.what());
        return 1;
    }
    return 0;
}
