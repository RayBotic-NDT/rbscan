# Changelog

All notable changes to rbscan are listed here. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the library uses
[Semantic Versioning](https://semver.org/).

The library version (below) and the on-disk **format version** (`format_version`
in every scan, see [docs/format.md](docs/format.md)) are independent: a
library release can read every format version with the same major number
(`1.x`). Schemas carry their own version (`raybotic.xray_detector/1`).

## [Unreleased]

## [0.3.8] - 2026-12-07

Writes and reads format version 1.0. Publishes what 0.3.7 could not: its Linux
build failed, so only the Windows SDK of 0.3.7 was released.

### Fixed

- `compact()` refuses a scan that is open for writing in the same process
  (also the compaction at the end of `remove_nodes()`). HDF5 shares such a
  file instead of refusing it, and on Linux the rename succeeds, so the writer
  kept the replaced master open and its later writes were lost. (On Linux a
  reader in another process is not detected for the segment folders: close it
  first.)
- Linux build: a test failed with `-Werror=dangling-else` (GCC).

## [0.3.7] - 2026-12-07

Writes and reads format version 1.0.

### Added

- `raybotic.xray_detector/1` optional attribute `deleted_images` (uint64
  array): sample indices of the `image` series a user deleted. The images stay
  in the segment files; readers that list projections leave out the
  acquisition rows whose `image_index` is listed (before step or count), and
  an empty list restores them. `deleted_images(node)` (C++ and Python) reads
  it sorted and unique; `rbscan validate` reports the count and warns about
  indices beyond the series.
- `remove_nodes(scan, paths)` / `rbscan remove <scan> <node>...`: removes
  nodes for good, segment files included. Each node folder is moved aside
  first, so a segment file open elsewhere stops the removal before the master
  changes; then the master is compacted (`--no-compact` to skip).
- `compact(scan)` / `rbscan compact <scan>`: rewrites the master file without
  the space HDF5 keeps after removed nodes or replaced attributes, through a
  temporary file and a rename. Node creation order, attributes and virtual
  datasets are kept.
- `RBSCAN_HAS_REMOVE_NODES` in `tools.hpp`, for consumers that also build
  against older releases.

## [0.3.6] - 2026-12-07

Writes and reads format version 1.0. (0.3.5 is skipped: the version follows the RayBotic Projection Viewer again.)

### Fixed

- `SegmentOptions::threads` (and every internal thread pool) is clamped to at
  most twice the hardware threads. A bogus value such as `-1` read as unsigned
  (4294967295) used to start billions of threads and stall the whole machine.

## [0.3.4] - 2026-12-02

Writes and reads format version 1.0.

### Added

- `raybotic.ct_acquisition/1` optional segmented series `live_projections`:
  same fields, units and `flags` semantics as `projections`, stored in segment
  files (`acquisitions/<name>/live_projections/seg_*.h5`) for concurrent SWMR
  reading during a scan and linked into the master as virtual datasets on
  `ScanWriter::finalize()`. `rbscan validate` checks `live_projections`
  alongside `projections`, while `rbscan resolve-geometry` writes `projections`
  and leaves `live_projections` untouched.
- Generated typed series readers (`read_<series>` / `read_<series>_rows` in
  `schemas.hpp` and `<Series>.read` in `rbscan.schema_api`) now accept a
  `SeriesReader` directly (e.g. from `SeriesReader::open_segments`), not only a
  `NodeReader`.
- Live projection helpers: `ct_acquisition::LiveProjection` and
  `ct_acquisition::read_live_projection` in `schema_helpers.hpp` (from a
  `ScanReader`/`NodeReader` or directly from `SeriesReader` pairs without
  opening the master), and a `series` parameter (`"projections"` or
  `"live_projections"`) on Python's `read_projection`.
- Live CT reconstruction examples in C++ (`examples/live_reconstruction.cpp`,
  target `rbscan_live_reconstruction`) and Python
  (`python/examples/live_reconstruction.py`).

### Fixed

- Cross-process SWMR on Windows: disabled HDF5 file locking on SWMR segment
  opens/creates so a reader process's shared `LockFileEx` lock no longer blocks
  concurrent writes from the recorder with `EACCES`.
- SWMR partial-chunk rewrites now write the updated chunk before extending the
  dataset so concurrent readers never observe the new extent with stale bytes.
- SWMR segment rollovers refresh the previous segment once more when a new
  segment opens so its final samples are never skipped; `SeriesReader::open_segments`
  now leaves field metadata untouched on partial opens and throws until the
  first segment is ready.
- `ScanReader::open` now rejects opening a master file that is already open for
  writing in the same process (`H5F_ACC_RDWR`).

## [0.3.3] - 2026-11-19

Writes and reads format version 1.0.

### Added
- Schema `raybotic.spatial/1` (category `spatial`): laser tracker points, groups of points and features (line, plane, circle, frame) of a viewer's Spatial panel, with fit statistics, what each feature and constructed point was built from, the tracker pose, and reference nodes (`reference_frame`) holding points in a reference system.

## [0.3.2] - 2026-11-19

Writes and reads format version 1.0. 0.3.1 was never tagged or published; its
changes ship with this release.

### Added
- Schema `raybotic.calibration_body/1` (category `calibration_bodies`): a calibration body of known geometry (spheres, cylinders, boxes, cones in the body frame, source definition verbatim) and its fit to a scan (body-to-world `pose`, per element `world_position`, matched `sphere_id`, `residual`).
- `raybotic.calibration/1` schema (`schemas/calibration.json`) for storing named calibration results (`calibrations/<name>`) with refined `poses`, 3D `spheres`, and `observations`.
- Updated generated C++ (`schemas.hpp`) and Python (`schema_api.py`) typed APIs, added `raybotic::scan::schemas::calibration` helper in `schema_helpers.hpp`, and added calibration schema validation in `schema_api_test.cpp`.
- `raybotic.calibration/1` attribute `max_axial_shift_mm`: the largest shift of source and detector along the beam a solved pose may make.

### Changed
- `ScanWriter::open` names the handles this process still holds on the master file (read-only / read-write, open groups, datasets and attributes) when the file cannot be opened for writing.

## [0.3.0] - 2026-11-03

Writes and reads format version 1.0.

### Added

- Schema `raybotic.simulation_scene/1` (category `simulations`): the objects of
  an X-ray simulation with their meshes, stored bit for bit in file units
  (`vertices`, `triangles`), placement, material and registration points, the
  settings of simulation, tube and detector, and the application's complete
  scene document.
- Typed API for every built-in schema, generated from `schemas/*.json` by
  `tools/gen_schema_api.py`: `raybotic/scan/schemas.hpp` (C++, header-only)
  and `rbscan.schema_api` (Python dataclasses), with an attributes type per
  schema and row and column types per series (`add`, `read`, `append`,
  `read_<series>`). See [docs/api.md](docs/api.md).
- Helpers for schemas whose tables belong together, in C++
  (`raybotic/scan/schema_helpers.hpp`) and Python: volumes (now in C++ too),
  simulation scenes object by object with their meshes, trajectory plans,
  annotations, and a CT projection with its image.
- `SeriesWriter::append_many` and `SegmentedSeriesWriter::append_many` (also in
  Python): many samples in one call, as whole columns.
- Examples for the typed API in C++ (`typed_ct_scan`, `simulation_scene`,
  `plan_and_annotate`) and Python (the same three plus `dump_typed.py`).

## [0.2.1] - 2026-11-02

First release published on PyPI and GitHub. Writes and reads format version 1.0.

### Fixed

- The Linux release build no longer stops without a message on a fresh CI
  workspace (the reason 0.2.0 was never published).

### Added

- Scan directories with an HDF5 master file (`scan.rbscan.h5`) and segmented
  sensor streams (`seg_NNNNNN.h5`), linked into the master as virtual datasets.
- Inline and segmented series, multi-process recording, live reading via SWMR,
  appending to stored inline series and `refresh()` while reading.
- Compression: Bitshuffle+LZ4 (default, HDF5 filter 32008, readable with
  `hdf5plugin`), shuffle+deflate, deflate, none; parallel encoding and decoding
  outside the global HDF5 lock.
- Built-in schemas for X-ray source and detector, cameras, depth cameras,
  profile scanners, force/torque sensors, robot arms, transforms, CT
  acquisitions, volumes, annotations, reconstruction settings, trajectory plans
  and EZRT imports; custom schemas at runtime or via `RBSCAN_SCHEMA_PATH`.
- Tools in C++, Python and the `rbscan` CLI: `info`, `validate`,
  `resolve-geometry`, `rebuild`, `schemas`.
- `rebuild` recovers a scan whose recording process crashed: it clears the
  HDF5 status flags the crashed writer left in the master file and relinks
  every segment on disk.
- C++ SDK (Windows, Linux) with CMake package config.
- On PyPI (`pip install rbscan`): wheels for CPython 3.11–3.14 on Windows x64
  and Linux x86_64 (`manylinux_2_28`), plus the source distribution.
- `Array::values<T>()` returns a `std::span` on a named array and an owning
  `std::vector<T>` on a temporary (`reader.read(...).values<T>()`), so the
  result never dangles.

## [0.2.0] - 2026-11-02

Tagged but not published: its Linux release build failed. Everything is in
0.2.1.
