# Contributing to SLAMForge

Thanks for your interest in SLAMForge. Bug reports, benchmark results, documentation fixes and
code are all welcome. [ROADMAP.md](ROADMAP.md) lists the work that matters most right now; if
you plan a larger change, open an issue first so the approach can be agreed on before you
invest time in it.

## Development setup

```bash
sudo apt-get install -y build-essential cmake ninja-build \
    libopencv-dev libeigen3-dev libceres-dev libyaml-cpp-dev python3-dev python3-numpy

git clone https://github.com/JackXing875/SLAMForge.git && cd SLAMForge
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release \
    -DSLAMFORGE_BUILD_TESTS=ON -DSLAMFORGE_BUILD_PYBIND=ON \
    -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

Optional components have their own switches: `-DSLAMFORGE_BUILD_ROS2=ON` (source your ROS 2
installation first), `-DSLAMFORGE_BUILD_DESKTOP=ON` (Qt 6, see [docs/desktop.md](docs/desktop.md))
and `-DSLAMFORGE_BUILD_BENCHMARKS=ON`.

## Before you open a pull request

1. **Tests pass**: `ctest --test-dir build --output-on-failure`. This includes the accuracy
   gate (`ctest -L accuracy`, about 40 seconds in a Release build), which replays a synthetic
   loop and fails when frames tracked, ATE, scale drift or loop closure regress, or when two
   runs differ. Skip it during quick iterations with `ctest -LE accuracy`.
2. **New behavior is tested**: C++ tests live in `tests/unit/` (GoogleTest, one executable per
   file), binding tests in `tests/python/`.
3. **Formatting is clean**: CI uses clang-format 14 with the repository's `.clang-format`:
   ```bash
   find include src apps tests pybind -name '*.h' -o -name '*.cpp' | xargs clang-format -i
   ```
4. **clang-tidy is clean** on the files you touched:
   `clang-tidy -p build --warnings-as-errors='*' <files>`.
5. **Algorithm changes report their effect.** The offline pipeline is deterministic, so a pure
   refactoring must leave outputs byte-identical. Run the CLI on the same sequence before and
   after your change and compare:
   ```bash
   ./build/apps/slamforge_cli run --config <cfg> --input <images> \
       --output after.txt --map-output after.ply
   cmp before.txt after.txt && cmp before.ply after.ply
   ```
   If outputs change on purpose, include the accuracy gate's table and the public benchmark
   results before and after (`tools/benchmark.py`, see
   [docs/benchmarks.md](docs/benchmarks.md)) in the pull request description. When the gate's
   numbers improve, tighten `tests/accuracy/thresholds.json` in the same pull request.

## Code style

- C++20. Prefer the standard library and Eigen over hand-written utilities.
- Types and functions use `PascalCase`, variables `snake_case`, data members a trailing
  underscore (`config_`), constants `kPascalCase`.
- Namespaces follow the directory: `slamforge::tracking`, `slamforge::mapping`, ...
- Public headers document their classes and functions with `///` Doxygen comments.
- Keep comments for intent and non-obvious reasoning; the code shows what happens.
- Do not add a dependency without discussing it in an issue first.

## Commits and pull requests

- Branch from `main`; one topic per pull request.
- Use [Conventional Commits](https://www.conventionalcommits.org/): `feat(tracking): ...`,
  `fix(mapping): ...`, `perf: ...`, `refactor: ...`, `docs: ...`, `test: ...`, `build: ...`.
- Describe what changed, why, and how you verified it. CI builds and tests on Ubuntu 22.04 and
  24.04 with GCC and Clang, builds the ROS 2 node, checks formatting and runs clang-tidy.
- Add a line to the `Unreleased` section of [CHANGELOG.md](CHANGELOG.md) for user-visible
  changes.

## Project layout

```
include/slamforge/   Public headers, one directory per pipeline stage
src/                 Implementation, mirroring include/
apps/                CLI, ROS 2 node, Qt desktop application
pybind/              Python bindings and packaging
tests/unit/          GoogleTest unit tests
tests/python/        Python tests
tests/accuracy/      Synthetic-loop renderer and the accuracy gate
tests/bench/         Google Benchmark micro-benchmarks
tools/               Dataset download, benchmark and trajectory evaluation scripts
config/              YAML presets
docs/                Documentation
```

## Questions

Open an issue or a discussion on GitHub.
