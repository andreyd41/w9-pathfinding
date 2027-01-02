Release history
===============

`View on PyPI <https://pypi.org/project/w9-pathfinding/#history>`_

**unpublished**

- Fixed a bug where `SpaceTimeAStar.find_path()` and
  `SpaceTimeAStar.find_path_with_length_limit()` with `stay_at_goal=True`
  could ignore a permanent reservation for the goal node in the
  `ReservationTable`.
- Reduced memory usage in `CBS` and `GCBS`.
- Migrated the pathfinding core from C++17 to C++20.
- Improved pathfinding performance by reducing the number of memory
  allocations during searches.

**0.1.6** (2026-12-26)

- Added precompiled wheels so pip can install the library without a C++ compiler.
- Fixed a compilation error when building from source with MSVC on Windows.
- Fixed a bug in directed `Graph` environments that could cause `BiBFS`,
  `BiDijkstra`, `BiAStar`, and `Graph.find_scc()` to return incorrect results
  after `Graph.reverse(inplace=True)`.
- Fixed a bug that could cause `ResumableBFS` and `ResumableDijkstra` to return
  outdated paths and distances after environment edits. The same bug could
  cause `SpaceTimeAStar`, `HCAStar`, and `ICTS` to miss valid paths or return
  longer paths than necessary after environment edits.
- Fixed a bug that could cause `ResumableSpaceTimeDijkstra` to return outdated
  paths and distances after edits to the environment or reservation table.
- Fixed a bug where `ReservationTable.add_path()` with `reserve_destination=True`
  could override an existing permanent reservation at the destination.

**0.1.5** (2026-12-18)

- Added `PIBT`
- Added `LaCAM`

**0.1.4** (2026-12-05)

- Added `ResumableSpaceTimeDijkstra`
- Added `GCBS`

**0.1.3** (2026-01-14)

- Fixed unintended nondeterministic behavior in several MAPF algorithms
  (`HCA*`, `WHCA*`, and `CBS`).
- Added an optional random seed parameter to enable reproducible results in `CBS`.

**0.1.2** (2025-08-03)

- Fixed various bugs in MAPF algorithms.
- Refactored the C++ API.

**0.1.1** (2025-06-19)

- Added more fine-grained control over pause action costs.
- Added sphinx documentation.

**0.1.0** (2025-06-07)

- Added `stay_at_goal` parameter to `SpaceTimeAStar`.
- Reorganized the Python API.
- Reduced memory footprint when creating a large number of grid-based environments.
- Fixed a bug in `SpaceTimeAStar` where the goal could be temporarily
  blocked by a dynamic obstacle.
