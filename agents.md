# mola_input_ouster: AI agent context

## What this package is

A MOLA `RawDataSourceBase` module (`mola::OusterDirectInput`) for Ouster LiDARs
through the native Ouster C++ SDK, without ROS middleware. Three modes: live
sensor, PCAP replay (with a metadata JSON) and OSF replay. It emits
`CObservationPointCloud` and `CObservationIMU`, and implements `Dataset_UI`
(pause, speed, seek) in the replay modes. See `README.md` for usage.
Docs: https://docs.mola-slam.org/latest/

## Layout

| path | what |
|---|---|
| `include/mola_input_ouster/`, `src/` | the module |
| `tests/` | unit test: module registration, YAML validation, helpers |
| `ouster-sdk/` | git submodule with the Ouster SDK, used when no system SDK is found (or with `-DUSE_BUNDLED_OUSTER_SDK=ON`) |
| `mola-cli-launchs/` | `mola-cli` launch files (just view, or LiDAR odometry; live, PCAP or OSF) |
| `scripts/` | `mola-lo-gui-ouster-{live,pcap}` wrappers, `formatter.sh`, `release.py` |

## Build and test

On the development server, in the shared colcon workspace:

```bash
cd ~/ros2_ws
colcon build --packages-select mola_input_ouster
colcon test --packages-select mola_input_ouster
colcon test-result --verbose
```

Elsewhere, clone with `--recurse-submodules` into the `src/` of a ROS 2 colcon
workspace, then:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to mola_input_ouster
colcon test --packages-select mola_input_ouster
```

CI: `.github/workflows/build-ros.yml` (colcon build and tests on ROS 2 Docker
images) and `check-clang-format.yml`.

## Code style

- clang-format-14 with the repo's `.clang-format`: `scripts/formatter.sh`
  (`--check` for a dry run).
- Braces on every `if`/`for`/`while`, never one-line statements.
- One variable per declaration.
- Anonymous namespaces instead of `static` for file-local symbols.
- American spelling. No long dashes. Comments short and generic.

## Key dependencies

`mola_kernel`, `mola_yaml`, MRPT 3 (`mrpt_obs`, `mrpt_maps`; released in
rosdistro as `mrpt3`, MRPT 2.x is not supported), and the Ouster SDK
(`ouster_client`, `ouster_pcap`, `ouster_osf`) with its system libraries
(libtins, flatbuffers, zstd, libzip, libpng, OpenSSL, curl).

## ABI and versions

- Shared libraries get the SOVERSION `MAJOR.MINOR` of `package.xml`, so a patch
  release must keep the ABI. Changing the layout of a public type (data members
  added, removed or reordered, virtual functions) or an exported signature
  needs a minor bump (`catkin_prepare_release --bump minor`).
- A `version_gte` in `package.xml` must never exceed the version in the
  dependency's own `package.xml`: the release pipeline cannot satisfy it.
- **Compatibility gates:** when code is gated by a header check, feature macro or version test (`__has_include`, `*_HAS_*`, `MRPT_VERSION >= ...`) only so it builds against dependency versions already released in the active ROS 2 distros, add it to "Compatibility gates" below (gate, dependency, first version with it, date). About once a month, check whether every active (non-EOL) ROS 2 distro ships that version (`ros/rosdistro` `<distro>/distribution.yaml`, then the binary sync); once all do, delete the fallback code and the entry.

## Compatibility gates

Last checked 2026-11-30, against the binary sync of humble, jazzy, kilted (active until its EOL is
announced) and lyrical, and rosdistro for rolling (no synced binaries for its platform yet).

| Gate | Used in | Provided by | First version | Added | In all active distros |
|---|---|---|---|---|---|
| `MOLA_KERNEL_DATASET_UI_HAS_TIME` | `OusterDirectInput.{h,cpp}` | mola_kernel | 3.2.1 | 2026-09-26 | yes: ready to remove |
| `MOLA_KERNEL_DATASET_UI_HAS_ENABLED` | `OusterDirectInput.{h,cpp}` | mola_kernel | 3.3.1 | 2026-09-26 | no: lyrical (3.3.0) |

Not listed: `$<TARGET_NAME_IF_EXISTS:OusterSDK::ouster_sensor>` in `CMakeLists.txt`, which
supports both a system and the bundled Ouster SDK on purpose.
