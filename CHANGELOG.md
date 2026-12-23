# Changelog

## [Unreleased]
### Changed
- libavoid: routing is faster for diagrams with many connectors, and routes are unchanged. After each A* search, only the vertices that search used are cleared, instead of every vertex in the router, so clearing no longer takes time proportional to connectors × vertices. In the benchmarks, a grid of 400 shapes with connectors between neighbours routes about 4× faster, the scenes of `performance01` and `reallyslowrouting` about 22% faster, and the large scenes with hyperedges routed through junctions 26–31% faster.
- libavoid: building the orthogonal visibility graph is faster for diagrams with many shapes, and the graph and routes are unchanged. Each candidate segment of the graph was compared with every horizontal segment found before it, to merge the ones that overlap, so the time grew with the square of the number of segments; it is now compared only with the segments on its own line. Building the graph of a grid of 400 shapes takes 60% fewer instructions, and of 1,200 shapes 80% fewer. A grid of 1,200 shapes with few connectors routes 35% faster. Routing as a whole gains less, since the graph build is a small part of it: in the benchmarks, 2% for a grid of 400 shapes with connectors between neighbours and 2–3% for hyperedges routed through junctions. From mjwybrow/adaptagrams#90.
- libavoid: orthogonal nudging is faster for diagrams with many connectors, and routes are unchanged. To work out the order of routes, nudging compared every pair of connectors segment by segment, twice per transaction, even when the routes are far apart; it now skips the pairs whose routes' bounding boxes don't meet. In the benchmarks, a grid of 400 shapes with connectors between neighbours routes 2.3× faster (67% fewer instructions), the large scenes with hyperedges routed through junctions 58–60% fewer instructions, and the scenes of `performance01` and `reallyslowrouting` 20% fewer. Scenes where most routes overlap, or that spend their time building the visibility graph, gain little. From mjwybrow/adaptagrams#90.
- libavoid: orthogonal nudging gathers the segments that it nudges together faster, and routes are unchanged by this. Each time a segment joined, all others were compared with the whole group again. In the benchmarks, routing 64 hyperedges among 256 shapes executes 21 to 25% fewer instructions when hyperedge improvement is off or only moves junctions. ([#52](https://github.com/Aksem/adaptagrams/pull/52))
- libavoid: rerouting connectors because of `crossingPenalty` or `fixedSharedPathPenalty` is faster, and routes are unchanged. For each step the search considered, the route of every other connector was copied and compared with the new segment; now only the routes that meet that segment are. In the benchmarks, 48 connectors from 24 shapes into two hubs, with both penalties set, execute about two thirds fewer instructions. Without these penalties, nothing changes.
- libavoid: `Router::deleteConnector()` removes the connector from the scene at once, as before, but frees it at the start of the next `processTransaction()` (or in `~Router()`) instead of immediately. Calling it again for the same connector before then does nothing.
- libavoid: `Router::newAndDeletedObjectListsFromHyperedgeImprovement()` and `HyperedgeRerouter::newAndDeletedObjectLists()` describe only the last `processTransaction()`. They used to keep the entries of an earlier transaction, some of them freed. The improvement lists are empty after a transaction in which hyperedge improvement did not run.
- libavoid: `HyperedgeRerouter::newAndDeletedObjectLists(index)` accepts only an index returned by `registerHyperedgeForRerouting()` before the last `processTransaction()`. Any other index, for example one read after a later transaction that rerouted nothing, fails an assertion in debug builds, and prints a warning and returns empty lists in release builds.
- libavoid: a hyperedge registered with `HyperedgeRerouter` that can't be rerouted gets empty lists from `newAndDeletedObjectLists(index)` and a warning on stderr, as an invalid hyperedge already did. This now also covers a hyperedge registered more than once in a transaction (only the first registration is rerouted), a registration whose junction, terminal shape or hyperedge contents are deleted with `deleteJunction()` or `deleteShape()` before the transaction, and a list of fewer than three terminals. A terminal on a pin class its shape doesn't have is a caller error: it fails an assertion in debug builds, and prints a warning and is ignored in release builds. ([#47](https://github.com/Aksem/adaptagrams/issues/47))
- libavoid: `Router::deleteCluster()` frees the cluster as well as removing it from the scene, at once and whether or not the router is using transactions. It used to leave the cluster allocated, and nothing could free it. **Breaking:** code that reads a cluster (its `id()` or `polygon()`) after `deleteCluster()` must read it before the call. ([#111](https://github.com/Aksem/adaptagrams/issues/111))
- libavoid: the constructors of `ShapeRef` and `ClusterRef`, and `ClusterRef::setNewPoly()`, take the polygon as a `const Polygon&` instead of a `Polygon&`, so a const polygon or a temporary can be passed, as in `new ShapeRef(router, Rectangle(...))`. `ShapeRef` copies the polygon; `ClusterRef`, as before, copies each point whose `id` is 0 and refers to the shape that any other point names (see its constructor's header). `ClusterRef::polygon()` and `ClusterRef::rectangularPolygon()` are const and return const references, so a `const ClusterRef` gives access to its geometry, and callers set a cluster's boundaries only with `setNewPoly()`, which updates both: changing the polygon through `polygon()` left the rectangular boundary as it was, and changing `rectangularPolygon()` gave orthogonal routing a boundary that didn't match the polygon. **Breaking:** programs built against 2.0.0 must be recompiled, since the constructors, `setNewPoly()` and the two accessors changed their exported symbols. Code that binds `polygon()` or `rectangularPolygon()` to a non-const reference must bind a const one, and code that changes a cluster through them must call `setNewPoly()`. Calls of the constructors and of `setNewPoly()` compile unchanged; code that takes the address of a changed function must name its new type, for example `void (ClusterRef::*)(const Polygon&)` for `setNewPoly`. ([#126](https://github.com/Aksem/adaptagrams/pull/126))

### Fixed
- libavoid: in orthogonal routing, a checkpoint's arrival or departure direction toward a side with nothing beyond the checkpoint is followed. The router adds room beyond the scene on that side, and the route turns there when that side is its cheapest way: at `idealNudgingDistance` from the scene's outermost point (1 when it is 0 or too small to tell the two apart); nudging can move that segment, as any other. A departure gave an invalid route ending in a diagonal segment, and an arrival skipped the checkpoint while `hasValidRoute()` stayed true. Scenes without such a checkpoint are routed as before, and so are scenes where only connectors with a fixed route have one: they aren't routed, so their checkpoints add no room. In a scene with one, other orthogonal connectors can use the added room too, for example to go around a cluster they crossed before or, with `crossingPenalty` set, to avoid crossing the connector that leaves the scene there. ([#75](https://github.com/Aksem/adaptagrams/issues/75), [libavoid-js#50](https://github.com/Aksem/libavoid-js/issues/50))
- libavoid: `JunctionRef::removeJunctionAndMergeConnectors()` keeps the connector with the lower id and deletes the other. It kept whichever came first in a set ordered by address, so the connector kept, and with it the id and the route of the merged connector, could differ between runs, between platforms, and after unrelated changes to libavoid that allocate memory differently. When the connector it would delete ends at a free point instead of a shape's pin or a junction, it still merges nothing and returns `nullptr`; which connector that is now depends on the ids alone. Reported in mjwybrow/adaptagrams#77.
- libavoid: with the routing option `nudgeSharedPathsWithCommonEndPoint` off, `processTransaction()` no longer reads past the end of the nudging solver's variables, which failed an assertion in debug builds, crashed release builds, and aborted libavoid-js with "memory access out of bounds" ([libavoid-js#54](https://github.com/Aksem/libavoid-js/issues/54)). It happened in orthogonal routing when connectors end at the same point (for example, share a pin) and the last segment nudged in a dimension has a channel bounded on its left only. Routes are unchanged in scenes that didn't crash. ([#64](https://github.com/Aksem/adaptagrams/issues/64))
- libavoid: after `HyperedgeRerouter` reroutes an orthogonal hyperedge, routing a connector no longer reads freed memory (use after free, which crashed some release builds). The spanning tree of the rerouting left pointers on the router's vertices, to temporary vertices it freed and to vertices that the next transaction frees. The search of a connector whose source vertex the tree went through followed them, in the same transaction when crossing connectors were rerouted, or in a later one. ([#59](https://github.com/Aksem/adaptagrams/issues/59))
- libavoid: when several trees of a hyperedge are equally short, `HyperedgeRerouter` picks the same one whatever the heap layout and the order in which shapes and connectors were created (two terminals at the same point are still ordered by which was created first). It chose by the addresses of the terminals' vertices, so the junctions and routes of the same scene could differ between runs, between platforms, and after unrelated changes to libavoid that allocate memory differently. For the same scene, the tree it picks now can differ from the one earlier versions picked. A hyperedge registered through a junction still depends on where that junction was: the old junction is part of the visibility graph that the new tree is searched in. With hyperedge improvement on, the improved routes still depend on heap layout. ([#48](https://github.com/Aksem/adaptagrams/issues/48))
- libavoid: the connectors that `HyperedgeRerouter` creates for a hyperedge registered as a list of terminals are attached to the terminals. They used to have empty ends. ([#47](https://github.com/Aksem/adaptagrams/issues/47))
- libavoid: the connectors of a hyperedge that `HyperedgeRerouter` finds invalid are routed as normal connectors. They were skipped by the router, and kept the pin visibility assigned for rerouting. ([#47](https://github.com/Aksem/adaptagrams/issues/47))
- libavoid: `HyperedgeRerouter` no longer reads a junction or shape that was deleted after the hyperedge was registered (use after free), and no longer reroutes a hyperedge twice when it is registered through two of its junctions (use after free). ([#47](https://github.com/Aksem/adaptagrams/issues/47))
- libavoid: the lists of objects created and deleted by hyperedge improvement and rerouting, and every object in them, are valid until the next `processTransaction()`, as documented. Connectors deleted by the improver or the rerouter were freed before the lists could be read, and deleted junctions were freed while the next transaction could still return them. ([#44](https://github.com/Aksem/adaptagrams/issues/44))
- libavoid: `HyperedgeRerouter::newAndDeletedObjectLists(index)` checks `index` against the results of the last transaction. It checked against `count()`, which is 0 once the transaction has been processed, so the results of any hyperedge but the first failed the assertion.
- libavoid: every `ActionInfo` constructor initialises `firstMove`. All but the shape-move constructor left it uninitialised (undefined behaviour), and a junction move read it to decide whether to reroute connectors when `PartialFeedback` and `PartialTime` are set.
- libavoid: the router frees its clusters: those still in it when it is destroyed, and those removed with `Router::deleteCluster()`. Every `ClusterRef` leaked, and callers couldn't free one themselves: its destructor aborts unless the router calls it. ([#111](https://github.com/Aksem/adaptagrams/issues/111))
- CMake: libdialect builds with MinGW GCC. Its own directory was on its include path, so the `<io.h>` that MinGW's `sys/stat.h` includes resolved to libdialect's `io.h`, and `io.cpp` didn't compile.
- libavoid: connectors whose first or last segments lie on one line, e.g. for ports at the same height, are drawn on top of each other there less often. These segments are fixed during nudging (unless `nudgeOrthogonalSegmentsConnectedToShapes` is set), and the segments they lead to were ordered mainly by position, which could make the fixed segments overlap. Nudging now orders them so that the fixed segments head away from each other. An overlap stays where that order doesn't fit into the space between the obstacles, where a connector would have to leave its end point in another direction, or where the orders that several connectors need contradict each other. Routes of some other diagrams change slightly, and in rare ones other segments overlap more. ([#52](https://github.com/Aksem/adaptagrams/pull/52))
- libavoid: `fixedSharedPathPenalty` and `crossingPenalty` also count at the last step of an orthogonal route, next to the end of the connector. They were left out there, so rerouting could find the same route again whatever the penalty: a connector stayed on top of another one's first or last segment, or crossed it, although a route without that cost less. With `penaliseOrthogonalSharedPathsAtConnEnds`, two connectors to one pin now use different sides of it, if it is visible on several and the penalty is larger than what the detour costs. An overlap that ends exactly where one of the two connectors ends is still not penalised without that option. The other penalties for a route's segments, such as `reverseDirectionPenalty`, count at that step too while connectors are rerouted. Routes change only if `fixedSharedPathPenalty` or `crossingPenalty` is set, and can have more bends or be longer. Among others, the scene of [#108](https://github.com/Aksem/adaptagrams/issues/108) has 1 crossing instead of 2.

### Added
- CMake: option `ADAPTAGRAMS_SANITIZE` builds everything with AddressSanitizer (LeakSanitizer included) and UndefinedBehaviorSanitizer, for GCC and Clang. CI runs the unit tests with it on Linux.
- Benchmarks of libavoid in `cola/libavoid/benchmarks/`, built with the CMake option `ADAPTAGRAMS_BENCHMARKS` (Google Benchmark, fetched by CMake; the build type defaults to Release): the large scenes of the tests `performance01`, `slowrouting` and `reallyslowrouting`, hyperedges routed through junctions with each hyperedge improvement option and through `HyperedgeRerouter`, a fan-in scene like the one of [#38](https://github.com/Aksem/adaptagrams/issues/38), a grid of shapes with connectors between neighbours, from mjwybrow/adaptagrams#90, and the same grid with connectors in one row only.
- `tools/bench-compare.sh BASE [HEAD]` compares wall time, instructions executed (Callgrind) and peak heap (Massif) of the benchmarks between two versions of libavoid. CI runs it on pull requests that change `cola/libavoid/` against their merge base, and fails if a workload executes more than 2% more instructions.
- CMake: option `AVOID_PROFILE` defines the macro of the same name, which turns on libavoid's timers of routing phases (`libavoid/timer.h`), printed by `Router::printInfo()` and by the benchmarks.
- libavoid: with `AVOID_PROFILE`, a new timer, `Crossings`, times the rerouting of crossing connectors (`Router::improveCrossings()`, run when `crossingPenalty` or `fixedSharedPathPenalty` is set). It could take most of a transaction without showing in any timer.

## [2.0.0] - 2026-12-03
This release changes behaviour that existing code may rely on; see the items marked **Breaking**.

### Changed
- libavoid: `ConnDirUp` and `ConnDirDown` in a `Checkpoint`'s arrival and departure directions were swapped. They now follow libavoid's y-down convention, as connection pins do: `ConnDirUp` is the side with smaller y. **Breaking:** code that passed the opposite flag to work around this must be updated. ([#36](https://github.com/Aksem/adaptagrams/issues/36))
- libavoid: orthogonal nudging is faster. When the VPSC solver finds no split point for a violated constraint, `Block::findMinLMBetween` now returns `nullptr` instead of throwing `UnsatisfiableException`, and `IncSolver::satisfy` marks the constraint unsatisfiable as before. Routes are unchanged. A scene could throw hundreds of thousands of times, which was very slow in WebAssembly builds ([libavoid-js#51](https://github.com/Aksem/libavoid-js/issues/51)); natively, the scene from that issue routes about 2× faster.
- CMake: the shared library's SOVERSION now follows the major version, so libavoid is `libavoid.so.2`.
- Autotools: the package version (`VERSION`, and `Version` in the `.pc` files) is read from `project()` in `cola/CMakeLists.txt` instead of being fixed at 0.1.

### Removed
- libavoid: `Avoid::UnsatisfiableException` (in `libavoid/vpsc.h`). Nothing throws it any more. **Breaking** for code that names the type.
- The `cola/bindings/webassembly/libavoid-js` submodule. libavoid-js is developed in its own repository, and CI now builds it against each commit of this one.

### Fixed
- Windows: the libraries build with MSVC, and CI builds and tests them on Windows. `<windows.h>` in the log headers no longer defines `min`/`max` macros, MFC's `<afx.h>` is used only when `USE_MFC_ASSERT` is defined, and static builds define `LIBAVOID_NO_DLL` for libavoid and the targets that link it.
- The autotools build no longer fails for want of GNU files such as `NEWS` (`AUTOMAKE_OPTIONS = foreign`).
- libavoid: the "Unsatisfied constraint" error of the VPSC solver used in orthogonal nudging is now thrown as `std::runtime_error`, readable through `what()`. It was thrown as a `const char*` that pointed into a destroyed temporary string, so the message read by the catcher was freed memory. **Breaking:** code that catches `const char*` around `Router::processTransaction()` has to catch `std::runtime_error` (or `std::exception`) instead.

## [1.0.9] - 2026-11-13
### Fixed
- libavoid: the junction constructor of `ShapeConnectionPin` now initialises `m_unique_id`. It was left uninitialised (undefined behaviour), so a junction pin whose garbage id clashed with an existing pin's id was never stored in the pin set and was never deleted by the junction.

## [1.0.8] - 2026-11-11
### Fixed
- libdialect: the TGLF reader (`buildGraphFromTglf`) no longer does its parsing inside `COLA_ASSERT`. Under `NDEBUG` (Release builds) nothing was parsed, so graphs had no edges or constraints and tests such as `chainconfig01` and `treeboxes01` crashed.

## [1.0.7] - 2026-11-11
### Fixed
- libavoid: routing is now deterministic: ties in `CmpVertInf`, crossing removal and `CmpNodesInDim` are broken by creation order instead of heap layout.
- libavoid: `getNewUniqueId()` is safe to call from several threads, so concurrent Routers give the same result as a single thread.
- Corrected the description of `ConnRef::hasValidRoute`.

## [1.0.6] - 2026-02-23
### Added
- `ConnRef::hasValidRoute` and `ConnRef::hasCrossingObstacles`.
### Fixed
- Router destructor assertion when objects (e.g. connections) were added but `processTransaction` was not called.

## [1.0.5] - 2026-02-23
### Fixed
- Reroute a connection if its checkpoints were changed.

## [1.0.4] - 2025-04-23
### Fixed
- Better detection of whether variables in orthogonal nudging are satisfied, avoiding an assertion error.

## [1.0.3] - 2025-04-19
### Added
- `ConnRef::setCallbackFunction` accepts `std::function`.
### Changed
- CI: Ubuntu 24.04 and macOS 13.

## [1.0.2] - 2025-04-11
### Fixed
- Another assertion error in orthogonal nudging, for variables with `id == channelRightID` (similar to 1.0.1).

## [1.0.1] - 2025-04-10
### Fixed
- Assertion error in orthogonal nudging (#24).

## [1.0.0] - 2024-03-12
- First versioned release of the adaptagrams package.
