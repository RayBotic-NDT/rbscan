// Removing nodes for good and compacting the master file (h5repack for one
// scan): HDF5 marks the space of an unlinked object free but never shrinks the
// file, so the master is copied into a new file that replaces it.

#include <algorithm>
#include <set>

#include "internal.hpp"
#include "raybotic/scan/reader.hpp"
#include "raybotic/scan/tools.hpp"
#include "raybotic/scan/writer.hpp"

namespace raybotic::scan {

namespace fs = std::filesystem;

namespace {

fs::path master_of(const fs::path& scan) {
    return fs::is_directory(scan) ? scan / master_file_name : scan;
}

std::uint64_t file_size_or_zero(const fs::path& p) {
    std::error_code ec;
    const auto n = fs::file_size(p, ec);
    return ec ? 0 : static_cast<std::uint64_t>(n);
}

std::uint64_t tree_size(const fs::path& dir) {
    std::uint64_t total = 0;
    std::error_code ec;
    for (auto it = fs::recursive_directory_iterator(dir, ec);
         !ec && it != fs::recursive_directory_iterator(); it.increment(ec)) {
        std::error_code fe;
        if (it->is_regular_file(fe)) total += file_size_or_zero(it->path());
    }
    return total;
}

/// Children of a group in creation order (name order where it is not tracked).
std::vector<std::string> ordered_children(hid_t group) { return h5::children(group); }

/// Copies every attribute of `from` to `to` byte for byte (variable-length
/// strings through their native memory type).
void copy_attributes(hid_t from, hid_t to) {
    hsize_t n = 0;
    H5O_info2_t info;
    h5::check(H5Oget_info3(from, &info, H5O_INFO_NUM_ATTRS), "H5Oget_info3");
    n = info.num_attrs;
    for (hsize_t i = 0; i < n; ++i) {
        h5::Id attr(h5::check_id(H5Aopen_by_idx(from, ".", H5_INDEX_NAME, H5_ITER_INC, i,
                                                H5P_DEFAULT, H5P_DEFAULT),
                                 "H5Aopen_by_idx"));
        const ssize_t name_len = H5Aget_name(attr.get(), 0, nullptr);
        std::string name(static_cast<std::size_t>(std::max<ssize_t>(name_len, 0)), '\0');
        H5Aget_name(attr.get(), name.size() + 1, name.data());
        h5::Id ftype(h5::check_id(H5Aget_type(attr.get()), "H5Aget_type"));
        h5::Id space(h5::check_id(H5Aget_space(attr.get()), "H5Aget_space"));
        h5::Id mtype(h5::check_id(H5Tget_native_type(ftype.get(), H5T_DIR_ASCEND),
                                  "H5Tget_native_type"));
        const auto points = static_cast<std::size_t>(
            std::max<hssize_t>(H5Sget_simple_extent_npoints(space.get()), 0));
        std::vector<unsigned char> buf(
            std::max<std::size_t>(points * H5Tget_size(mtype.get()), 1));
        h5::Id out(h5::check_id(H5Acreate2(to, name.c_str(), ftype.get(), space.get(),
                                           H5P_DEFAULT, H5P_DEFAULT),
                                "creating attribute " + name));
        if (points == 0) continue;
        h5::check(H5Aread(attr.get(), mtype.get(), buf.data()),
                  "reading attribute " + name);
        const herr_t written = H5Awrite(out.get(), mtype.get(), buf.data());
        if (H5Tdetect_class(mtype.get(), H5T_VLEN) > 0 ||
            H5Tis_variable_str(mtype.get()) > 0)
            H5Treclaim(mtype.get(), space.get(), H5P_DEFAULT, buf.data());
        h5::check(written, "writing attribute " + name);
    }
}

/// Copies `name` of `from` into `to`. Groups are made anew with their own
/// creation properties and attributes, and their children copied one by one
/// in creation order, down to `depth` levels; below that H5Ocopy copies the
/// whole object.
void copy_object(hid_t from, hid_t to, const std::string& name, int depth) {
    if (depth > 0 && h5::is_group(from, name)) {
        h5::Id src(h5::check_id(H5Gopen2(from, name.c_str(), H5P_DEFAULT),
                                "opening group " + name));
        h5::Id gcpl(h5::check_id(H5Gget_create_plist(src.get()), "H5Gget_create_plist"));
        h5::Id dst(h5::check_id(
            H5Gcreate2(to, name.c_str(), H5P_DEFAULT, gcpl.get(), H5P_DEFAULT),
            "creating group " + name));
        copy_attributes(src.get(), dst.get());
        for (const auto& child : ordered_children(src.get()))
            copy_object(src.get(), dst.get(), child, depth - 1);
        return;
    }
    h5::check(H5Ocopy(from, name.c_str(), to, name.c_str(), H5P_DEFAULT, H5P_DEFAULT),
              "copying " + name);
}

}  // namespace

CompactResult compact(const fs::path& scan) {
    h5::init();
    const fs::path master = master_of(scan);
    const fs::path dir = master.parent_path();
    if (!fs::exists(master)) throw Error("no scan at " + detail::utf8(scan));
    const fs::path temp = fs::path(master).concat(".compact.tmp");
    CompactResult result;
    result.bytes_before = file_size_or_zero(master);
    std::error_code ec;
    fs::remove(temp, ec);
    try {
        h5::Lock lock(h5::mutex());
        // Opened for writing: fails while another process has the scan open
        // (HDF5 file locking).
        h5::Id old;
        try {
            old = h5::open_file(detail::utf8(master), H5F_ACC_RDWR);
        } catch (const Error& e) {
            throw Error(std::string("cannot open the scan for compacting; close every "
                                    "reader or writer of it first: ") +
                        e.what());
        }
        // In this process HDF5 shares a file open for writing instead of
        // refusing it. A writer of the scan here would keep the replaced
        // master open (on Linux the rename succeeds and its writes are lost).
        if (H5Fget_obj_count(old.get(), H5F_OBJ_FILE) > 1) {
            throw Error(
                "cannot compact the scan while it is open in this process; "
                "close every reader or writer of it first");
        }
        h5::Id fresh = h5::create_file(detail::utf8(temp), true, false);
        copy_attributes(old.get(), fresh.get());
        // Root and categories by hand (they keep their creation order), the
        // nodes as a whole.
        for (const auto& child : ordered_children(old.get()))
            copy_object(old.get(), fresh.get(), child, 1);
        // Virtual datasets keep their mappings in the copy; link them again
        // all the same, as finalize() would, so they match the segments.
        detail::link_all_segments(fresh.get(), dir);
        h5::check(H5Fflush(fresh.get(), H5F_SCOPE_LOCAL), "H5Fflush");
        fresh.reset();
        old.reset();
    } catch (...) {
        fs::remove(temp, ec);
        throw;
    }
    fs::rename(temp, master, ec);
    if (ec) {
        fs::remove(temp, ec);
        throw Error("cannot replace " + detail::utf8(master) + " by its compacted copy");
    }
    result.bytes_after = file_size_or_zero(master);
    return result;
}

RemoveResult remove_nodes(const fs::path& scan, const std::vector<std::string>& paths,
                          const RemoveOptions& options) {
    h5::init();
    const fs::path master = master_of(scan);
    const fs::path dir = master.parent_path();
    if (!fs::exists(master)) throw Error("no scan at " + detail::utf8(scan));
    RemoveResult result;
    const std::set<std::string> unique(paths.begin(), paths.end());
    if (unique.empty()) return result;

    // Moved aside here first; a folder starting with '.' is never linked in.
    const fs::path trash = dir / (".rbscan_removed_" + detail::make_uuid());
    struct Moved {
        fs::path from;
        fs::path to;
    };
    std::vector<Moved> moved;
    auto move_back = [&] {
        std::error_code ec;
        for (auto it = moved.rbegin(); it != moved.rend(); ++it) {
            fs::create_directories(it->from.parent_path(), ec);
            fs::rename(it->to, it->from, ec);
        }
        fs::remove_all(trash, ec);
    };

    {
        h5::Lock lock(h5::mutex());
        h5::Id file;
        try {
            file = h5::open_file(detail::utf8(master), H5F_ACC_RDWR);
        } catch (const Error& e) {
            throw Error(std::string("cannot open the scan for removing nodes; close "
                                    "every reader or writer of it first: ") +
                        e.what());
        }
        // A reader of the scan in this process makes the open above fail. A
        // writer here shares this file (HDF5): the removal goes through it.
        // Only compact() must refuse a writer, as it replaces the file.
        for (const auto& p : unique) {
            if (p.empty() || p.front() == '/' || p.find("..") != std::string::npos ||
                !h5::is_group(file.get(), p) ||
                !h5::read_string_attribute(h5::open_group(file.get(), p).get(),
                                           "schema")) {
                throw Error("no node '" + p + "'");
            }
        }
        // Node folders aside: on Windows a segment file open elsewhere fails the
        // rename, and then nothing has changed yet. Linux allows the rename, so
        // there the caller must make sure no other process reads the scan.
        for (const auto& p : unique) {
            const fs::path node_dir = dir / fs::path(p);
            std::error_code ec;
            if (!fs::exists(node_dir, ec)) continue;
            const fs::path to = trash / std::to_string(moved.size());
            fs::create_directories(trash, ec);
            fs::rename(node_dir, to, ec);
            if (ec) {
                move_back();
                throw Error("cannot remove " + detail::utf8(node_dir) +
                            " (a file in it is open elsewhere?): " + ec.message());
            }
            moved.push_back({node_dir, to});
        }
        try {
            for (const auto& p : unique) {
                h5::check(H5Ldelete(file.get(), p.c_str(), H5P_DEFAULT), "removing " + p);
                result.removed.push_back(p);
            }
            h5::check(H5Fflush(file.get(), H5F_SCOPE_LOCAL), "H5Fflush");
        } catch (...) {
            move_back();
            throw;
        }
    }

    // The master no longer has them: the files can go. What cannot be deleted
    // now stays in the hidden folder, which nothing links in.
    for (const auto& m : moved) result.segment_bytes += tree_size(m.to);
    std::error_code ec;
    fs::remove_all(trash, ec);
    // Category folders left empty.
    for (const auto& m : moved) fs::remove(m.from.parent_path(), ec);

    if (options.compact) result.master = compact(dir);
    return result;
}

std::vector<std::uint64_t> deleted_images(const NodeReader& detector) {
    std::vector<std::uint64_t> out;
    const auto v = detector.attribute(deleted_images_attribute);
    if (!v) return out;
    if (const auto* list = std::get_if<std::vector<std::int64_t>>(&*v)) {
        for (const auto i : *list) {
            if (i >= 0) out.push_back(static_cast<std::uint64_t>(i));
        }
    } else if (const auto* one = std::get_if<std::int64_t>(&*v); one && *one >= 0) {
        out.push_back(static_cast<std::uint64_t>(*one));
    }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

}  // namespace raybotic::scan
