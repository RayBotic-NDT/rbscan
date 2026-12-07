#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>
#include <raybotic/scan/rbscan.hpp>
#include <string>
#include <vector>

#include "test_util.hpp"

namespace rs = raybotic::scan;
namespace fs = std::filesystem;
using rbscan_test::TempDir;

namespace {

constexpr std::uint64_t W = 16;
constexpr std::uint64_t H = 12;

std::vector<std::uint16_t> image(std::uint64_t k) {
    std::vector<std::uint16_t> img(W * H);
    for (std::size_t i = 0; i < img.size(); ++i)
        img[i] = static_cast<std::uint16_t>(k * 1000 + i);
    return img;
}

std::vector<float> slice(std::uint64_t k) {
    std::vector<float> s(W * H);
    for (std::size_t i = 0; i < s.size(); ++i)
        s[i] = static_cast<float>(k) + 0.001f * static_cast<float>(i);
    return s;
}

/// A detector with 6 images (segments of 2), volumes "b", "a" and "c" (in that
/// order) with 4 slices each, and a reconstruction run that made "a".
void write_scan(const fs::path& dir) {
    auto scan = rs::ScanWriter::create(dir);
    auto det = scan.add_node("detector_0", "raybotic.xray_detector",
                             {{"frame_id", std::string("det")},
                              {"simulated", true},
                              {"sensor_width", std::int64_t{W}},
                              {"sensor_height", std::int64_t{H}},
                              {"pixel_pitch_u_um", 100.0},
                              {"pixel_pitch_v_um", 100.0}});
    rs::SegmentOptions opt;
    opt.segment_size = 2;
    auto images = det.segmented_series("image", {{"height", H}, {"width", W}}, opt);
    for (std::uint64_t i = 0; i < 6; ++i) {
        const auto img = image(i);
        images.append(static_cast<std::int64_t>(i),
                      {{"image", rs::view(img.data(), {H, W})}});
    }
    for (const char* name : {"b", "a", "c"}) {
        auto vol = scan.add_node(
            name, "raybotic.volume",
            {{"width", std::int64_t{W}},
             {"height", std::int64_t{H}},
             {"depth", std::int64_t{4}},
             {"voxel_to_world", std::vector<double>{1e-3, 0, 0, 0, 0, 1e-3, 0, 0, 0, 0,
                                                    1e-3, 0, 0, 0, 0, 1}},
             {"voxel_size", std::vector<double>{1e-3, 1e-3, 1e-3}},
             // Padding the master, so compacting has something to give back.
             {"parameters", std::string(200000, 'x')}});
        auto slices = vol.segmented_series("slices", {{"height", H}, {"width", W}}, opt);
        for (std::uint64_t k = 0; k < 4; ++k) {
            const auto s = slice(k);
            slices.append(0, {{"slice", rs::view(s.data(), {H, W})}});
        }
    }
    scan.add_node("run_1", "raybotic.reconstruction",
                  {{"config", std::string("{}")},
                   {"config_format", std::string("raybotic.reco/1.0")},
                   {"volume", std::string("volumes/a")}});
    scan.finalize();
}

void expect_images_intact(const fs::path& dir) {
    const auto scan = rs::ScanReader::open(dir);
    const auto images = scan.node("sensors/detector_0").series("image");
    ASSERT_EQ(images.size(), 6u);
    for (std::uint64_t i = 0; i < 6; ++i) {
        EXPECT_EQ(images.read_sample("image", i).values<std::uint16_t>(), image(i));
    }
}

}  // namespace

TEST(RemoveNodes, RemovesNodeSegmentsAndFreesTheMaster) {
    TempDir dir;
    write_scan(dir.path());
    const fs::path master = dir.path() / rs::master_file_name;
    const auto size_before = fs::file_size(master);
    ASSERT_TRUE(fs::exists(dir.path() / "volumes" / "a" / "slices" / "seg_000000.h5"));

    const auto r = rs::remove_nodes(dir.path(), {"volumes/a", "reconstructions/run_1"});
    EXPECT_EQ(r.removed,
              (std::vector<std::string>{"reconstructions/run_1", "volumes/a"}));
    EXPECT_GT(r.segment_bytes, 0u);
    EXPECT_EQ(r.master.bytes_before, size_before);
    EXPECT_LT(r.master.bytes_after, size_before - 150000);
    EXPECT_EQ(fs::file_size(master), r.master.bytes_after);

    EXPECT_FALSE(fs::exists(dir.path() / "volumes" / "a"));
    EXPECT_TRUE(fs::exists(dir.path() / "volumes" / "b"));
    // No trash folder left behind.
    for (const auto& e : fs::directory_iterator(dir.path()))
        EXPECT_NE(e.path().filename().string().rfind(".rbscan_removed_", 0), 0u);

    const auto scan = rs::ScanReader::open(dir.path());
    EXPECT_FALSE(scan.has_node("volumes/a"));
    EXPECT_FALSE(scan.has_node("reconstructions/run_1"));
    EXPECT_TRUE(scan.complete());
    // Creation order kept: b before c.
    EXPECT_EQ(scan.node_paths("volumes"),
              (std::vector<std::string>{"volumes/b", "volumes/c"}));
    const auto c = scan.node("volumes/c").series("slices");
    ASSERT_EQ(c.size(), 4u);
    EXPECT_EQ(c.read_sample("slice", 3).values<float>(), slice(3));
    expect_images_intact(dir.path());

    const auto report = rs::validate(dir.path());
    EXPECT_TRUE(report.ok()) << rs::to_text(report);
}

TEST(RemoveNodes, UnknownNodeChangesNothing) {
    TempDir dir;
    write_scan(dir.path());
    const auto size_before = fs::file_size(dir.path() / rs::master_file_name);
    EXPECT_THROW((void)rs::remove_nodes(dir.path(), {"volumes/a", "volumes/zzz"}),
                 rs::Error);
    EXPECT_THROW((void)rs::remove_nodes(dir.path(), {"volumes"}), rs::Error);
    EXPECT_THROW((void)rs::remove_nodes(dir.path(), {"../volumes/a"}), rs::Error);
    EXPECT_EQ(fs::file_size(dir.path() / rs::master_file_name), size_before);
    EXPECT_TRUE(fs::exists(dir.path() / "volumes" / "a" / "slices" / "seg_000000.h5"));
    EXPECT_TRUE(rs::ScanReader::open(dir.path()).has_node("volumes/a"));
}

TEST(RemoveNodes, WithoutCompactKeepsTheMasterSize) {
    TempDir dir;
    write_scan(dir.path());
    rs::RemoveOptions o;
    o.compact = false;
    const auto r = rs::remove_nodes(dir.path(), {"volumes/b"}, o);
    EXPECT_EQ(r.master.bytes_after, 0u);
    EXPECT_FALSE(rs::ScanReader::open(dir.path()).has_node("volumes/b"));
    EXPECT_FALSE(fs::exists(dir.path() / "volumes" / "b"));
    // A later finalize does not bring it back.
    rs::ScanWriter::open(dir.path()).finalize();
    EXPECT_FALSE(rs::ScanReader::open(dir.path()).has_node("volumes/b"));
}

#ifdef _WIN32
TEST(RemoveNodes, SegmentOpenElsewhereStopsBeforeAnyChange) {
    TempDir dir;
    write_scan(dir.path());
    {
        // Keeps the volume's segment files open.
        const auto slices =
            rs::SeriesReader::open_segments(dir.path(), "volumes/a", "slices");
        ASSERT_EQ(slices.size(), 4u);
        EXPECT_THROW((void)rs::remove_nodes(dir.path(), {"volumes/c", "volumes/a"}),
                     rs::Error);
    }
    const auto scan = rs::ScanReader::open(dir.path());
    EXPECT_TRUE(scan.has_node("volumes/a"));
    EXPECT_TRUE(scan.has_node("volumes/c"));
    EXPECT_EQ(scan.node("volumes/c").series("slices").size(), 4u);
    EXPECT_TRUE(fs::exists(dir.path() / "volumes" / "c" / "slices" / "seg_000000.h5"));
}
#endif

TEST(Compact, KeepsEverythingButTheFreeSpace) {
    TempDir dir;
    write_scan(dir.path());
    const auto attrs_before = rs::ScanReader::open(dir.path()).attributes();
    {
        // Replacing an attribute leaves its old space behind.
        auto w = rs::ScanWriter::open(dir.path());
        w.node("volumes/b").set_attribute("parameters", std::string("{}"));
        w.finalize();
    }
    const auto r = rs::compact(dir.path());
    EXPECT_LT(r.bytes_after, r.bytes_before);
    const auto scan = rs::ScanReader::open(dir.path());
    EXPECT_EQ(scan.attributes().at("uuid"), attrs_before.at("uuid"));
    EXPECT_EQ(scan.node_paths("volumes"),
              (std::vector<std::string>{"volumes/b", "volumes/a", "volumes/c"}));
    EXPECT_EQ(std::get<std::string>(*scan.node("volumes/b").attribute("parameters")),
              "{}");
    EXPECT_EQ(
        std::get<std::string>(*scan.node("reconstructions/run_1").attribute("volume")),
        "volumes/a");
    expect_images_intact(dir.path());
    EXPECT_FALSE(
        fs::exists(fs::path(dir.path() / rs::master_file_name).concat(".compact.tmp")));
    EXPECT_TRUE(rs::validate(dir.path()).ok());
}

TEST(Compact, RefusedWhileTheScanIsOpen) {
    TempDir dir;
    write_scan(dir.path());
    auto writer = rs::ScanWriter::open(dir.path());
    EXPECT_THROW((void)rs::compact(dir.path()), rs::Error);
    writer.finalize();
    EXPECT_NO_THROW((void)rs::compact(dir.path()));
}

// A reader in this process holds the master read-only; HDF5 then refuses the
// read-write open of remove_nodes() and compact(), on every platform.
TEST(RemoveNodes, RefusedWhileTheScanIsOpenForReadingInThisProcess) {
    TempDir dir;
    write_scan(dir.path());
    {
        auto reader = rs::ScanReader::open(dir.path());
        rs::RemoveOptions keep;
        keep.compact = false;
        EXPECT_THROW((void)rs::remove_nodes(dir.path(), {"volumes/a"}, keep), rs::Error);
        EXPECT_THROW((void)rs::compact(dir.path()), rs::Error);
    }
    EXPECT_TRUE(rs::validate(dir.path()).ok());
    EXPECT_NO_THROW((void)rs::remove_nodes(dir.path(), {"volumes/a"}));
    EXPECT_TRUE(rs::validate(dir.path()).ok());
}

TEST(DeletedImages, ReadSortedAndUniqueAndValidated) {
    TempDir dir;
    write_scan(dir.path());
    EXPECT_TRUE(
        rs::deleted_images(rs::ScanReader::open(dir.path()).node("sensors/detector_0"))
            .empty());
    {
        auto w = rs::ScanWriter::open(dir.path());
        w.node("sensors/detector_0")
            .set_attribute(std::string(rs::deleted_images_attribute),
                           std::vector<std::int64_t>{4, 1, 4});
        w.finalize();
    }
    EXPECT_EQ(
        rs::deleted_images(rs::ScanReader::open(dir.path()).node("sensors/detector_0")),
        (std::vector<std::uint64_t>{1, 4}));
    const auto report = rs::validate(dir.path());
    EXPECT_TRUE(report.ok());
    EXPECT_NE(rs::to_text(report).find("2 images marked deleted"), std::string::npos);
    {
        // Cleared: an empty list.
        auto w = rs::ScanWriter::open(dir.path());
        w.node("sensors/detector_0")
            .set_attribute(std::string(rs::deleted_images_attribute),
                           std::vector<std::int64_t>{});
        w.finalize();
    }
    EXPECT_TRUE(
        rs::deleted_images(rs::ScanReader::open(dir.path()).node("sensors/detector_0"))
            .empty());
}
