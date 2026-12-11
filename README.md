# VexLibraries

Each directory includes its own build, tests, and installation instructions.
Run the commands from the library directory. A regular clone includes the
source for every library. You can copy any one of these directories to
build it separately.

## Guantune · PID tuning

- To build, run `python3 scripts/prepare_build.py --kernel-version 4.2.2 --lemlib-version 0.5.6 /tmp/guantune-build`.
  From the prepared project, run `pros make library` and `pros make template`.
- To test, run `bash scripts/test_host.sh`.
- To install, apply the `autotune` template to a PROS project with LemLib, or
  copy the `include/autotune/` and `src/autotune/` directories.
  See the [Guantune guide](guantune/docs/getting-started.md).

## GuanLog · Telemetry

- To build the PROS template in `dist/`, run `make template`.
- To test, run `make test`.
- To install, fetch and apply the `guanlog` template in your PROS project.
  See the [GuanLog guide](guanlog/README.md#install-in-a-pros-project).

## GuanID · System identification

- To build, run `make template` for PROS or
  `cmake -S . -B build && cmake --build build` for the host analyzer and C++ headers.
- To test, run `make test check-template` or `python3 scripts/test_cmake.py`
  for the CMake build, install, and consumer check.
- To install, apply the `guanid` template in your PROS project or run
  `cmake --install build --prefix /path/to/install` for host use.
  See the [GuanID guide](guanid/README.md).

## GuanTrain · Chassis

- To build the PROS template in `depot/`, run `make template`.
- To test, run `make test check-template`. Run `make integration` with the
  PROS CLI and V5 ARM toolchain to verify installation and linking in a
  fresh robot project.
- To install, fetch the ZIP from `depot/` and apply the `GuanTrain` template
  in a PROS project using C++20 or newer and LemLib 0.5.6.
  See the [GuanTrain guide](guantrain/README.md).

## VexCommands · Command scheduler

- To build, run `cmake -S . -B build && cmake --build build`.
- To test, run `ctest --test-dir build --output-on-failure`.
- To install, copy `include/vexcommands/` into your project's include directory.
  See the [VexCommands guide](command-scheduler/README.md).

## Dependencies

All five libraries currently build without sibling libraries. PROS and LemLib
are external dependencies where listed in the install instructions.

Guantune, GuanLog, and VexCommands are leaf libraries. GuanID may depend on
GuanLog, and GuanTrain may depend on Guantune and GuanLog. Use public APIs
and declare any such dependency explicitly. Shared code between GuanID
and GuanTrain belongs in a separate library with its own public interface.

The [root workflows](.github/workflows/) run each library's host checks
with only its own library directory checked out. Workflow files inside
library directories accompany the standalone projects.
