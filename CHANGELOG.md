# Changelog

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
