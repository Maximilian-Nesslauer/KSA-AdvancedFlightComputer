# Native solver build

Guidance builds Clarabel and SCS, and the route search builds Yarnball, from the sources in `third_party/`.
Clarabel serves G-FOLD and all three SCvx planners (convex ascent, 3-DOF entry and 6-DOF touchdown) via persistent native workspaces; SCS remains built and available behind the `IScvxConicWorkspace` switch.

| Runtime | Clarabel | SCS | Yarnball |
| --- | --- | --- | --- |
| `win-x64` | `build/native/win-x64/clarabel_c.dll` | `build/native/win-x64/scs.dll` | `build/native/win-x64/yarnball.dll` |
| `linux-x64` | `build/native/linux-x64/libclarabel_c.so` | `build/native/linux-x64/libscs.so` | `build/native/linux-x64/libyarnball.so` |
| `osx-arm64` | `build/native/osx-arm64/libclarabel_c.dylib` | `build/native/osx-arm64/libscs.dylib` | `build/native/osx-arm64/libyarnball.dylib` |

`build/GuidanceNative.props` defines the output layout.
A mod package can carry every runtime, with each platform loading its own libraries.

## Build and test locally

Run these commands from the repository root in PowerShell 7.
The installer downloads Rust 1.90.0 and Zig 0.14.1, verifies their hashes, and returns their executable paths.

```powershell
$toolsRoot = Join-Path ([IO.Path]::GetTempPath()) "afc-guidance-tools"
$nativeTools = ./build/ci/install-native-tools.ps1 -InstallRoot $toolsRoot -RuntimeIdentifier win-x64
./build/ci/test-guidance.ps1 -RepositoryRoot $PWD -RuntimeIdentifier win-x64 -CargoExe $nativeTools.CargoExe -ZigExe $nativeTools.ZigExe
```

On Linux, use `linux-x64` in both commands, and on an Apple silicon Mac, `osx-arm64`.
Windows also needs the Visual Studio C++ build tools and Windows SDK for Rust's MSVC target.
Linux needs a GNU linker.
macOS needs the Xcode Command Line Tools.

The check builds the three native libraries and eleven game-free managed projects, then checks native layouts and exports against the C# bindings in the Conic and Routes.Engine assemblies.
It runs each Scvx check (`--fd`, `--aero`, `--impact`, `--sub-scs`, `--loop`, `--ascent`, `--ascent-glimit`, `--ascent-qceiling`, `--cold-shift`, `--hermite`, `--slope`, `--3dof`, `--3dof-model`, `--3dof-ksa`), the Gfold checks (the default `81 120` run, `--clarabel-smoke`, `--realtime`, `--terminal-braking`, `--accel-limit`), `Worker.Tests`, `UiLogic.Tests`, and `Routes.Tests`, stopping on failure.
The default `Gfold 81 120` run checks its plan against the boundary conditions and the dynamics. It only prints its fuel comparison and does not check it.

To build a single library with tools already on PATH, run:

```powershell
./build/build-clarabel.ps1 -Rid win-x64
./build/build-scs.ps1 -Rid win-x64
./build/build-yarnball.ps1 -Rid win-x64
```

All three scripts default to the host runtime and accept `-OutDir` for a different output directory.
Zig can cross-compile SCS.
Clarabel and Yarnball cross builds need the selected Rust target and a suitable linker.
ABI checks must run on the target platform.

## Clarabel persistent-workspace C-ABI contract

Persistent `ClarabelWorkspace` reuse across SCvx iterations relies on four native update exports in `clarabel_c`:

- `clarabel_DefaultSolver_f64_update_P`
- `clarabel_DefaultSolver_f64_update_A`
- `clarabel_DefaultSolver_f64_update_q`
- `clarabel_DefaultSolver_f64_update_b`

Two runtime settings are mandatory whenever numeric updates are active:

- `PresolveEnable = false` and `InputSparseDropzeros = false`: Clarabel's native `update_A` requires exact CSC sparsity invariance against the initial symbolic factorisation; enabling presolve alters the internal sparsity pattern and causes `update_A` to fail.
- `EquilibrateEnable = true` (`EquilibrateMaxIter = 3` for real-time 6-DOF warm updates; default `10` for multi-stage ascent with workspace reset on $\ge 2.0\times$ stage-duration shifts) and `IterativeRefinementEnable = false` by default, with automatic one-shot `IR = true` rebuild on numerical faults and terminal `IR = true` / $\epsilon = 10^{-8}$ polish on ascent.

## Public CI

`.github/workflows/ci.yml` runs on pull requests, pushes to `main`, and manual dispatch.
Its Windows, Linux and macOS native jobs run the same checks and upload exactly three native libraries per runtime.
Missing, empty, or extra artifact files fail the job.
The native jobs use read-only repository access and need no game files or private tokens.

The `mod` job then builds and packages the whole mod in Release, with the native libraries from every runtime.
It compiles against KSA reference assemblies, which keep the game's API and strip every method body.
They live in a private Backblaze B2 bucket, not in this repository.
`build/ci/fetch-ksa-refs.ps1` downloads the zip for `TestedGameVersion` in `Mod.cs`, using the `KSAREFS_ID` and `KSAREFS_KEY` secrets.
Pull requests from forks get no secrets, so the job is skipped for them.
The reference assemblies stay in the runner's temp folder and are never uploaded or cached.
The package check in `GuidancePayload.targets` keeps game assemblies out of the uploaded mod zip.

After installing a new KSA build, run `build/publish-ksa-refs.ps1` on a machine with the game.
It reads the installed `KSA.dll` version and does nothing if that zip is already in the bucket.
Otherwise it runs Refasmer on the game's managed DLLs, skipping the bundled .NET runtime and native libraries, and uploads the result.
It needs `B2_APPLICATION_KEY_ID`, `B2_APPLICATION_KEY` and `B2_BUCKET`, set to a key that can write to the bucket.
Until the zip for a new `TestedGameVersion` is uploaded, the `mod` job fails.

`build/hooks/pre-push` runs this check on every push, once enabled with `git config core.hooksPath build/hooks`.
It reads `TestedGameVersion` from each pushed commit and uploads the zip if it is missing and that build is installed.
Otherwise it warns, and without the B2 variables it does nothing.
It never blocks a push.

Actions are pinned to commits.
`install-native-tools.ps1` holds the Rust and Zig versions and hashes, including the Rust manifest used to verify compiler components.
`global.json` selects .NET SDK 10.0.400 and allows later patches in the same feature band.
`NuGet.config` selects nuget.org without inherited feeds.

CI uses locked Cargo and NuGet restores to reject unexpected dependency changes.
Each `packages.lock.json` covers every runtime declared in `Directory.Build.props`.
Restore must run without `--runtime`, then build with `--no-restore --runtime <rid>`.
Passing `--runtime` to restore narrows the runtime set and causes NU1004 in locked mode.
After an intended package change, run a plain restore and review the updated lock file with the change.

The ABI check also requires fixed counts to catch removed bindings that would otherwise go unchecked.
Review binding changes before updating these values in `test-guidance.ps1`.

| Library | Layout checks | Exports |
| --- | --- | --- |
| Clarabel | 62 | 5 |
| SCS | 73 | 6 |
| Yarnball | 98 | 19 |

## Packaging

A local Release build packages the host runtime and checks the ZIP against its payload list.
To package every runtime, build the three native libraries of each first, then pass the runtime identifiers to the mod build.
Do not pass `--runtime` to that build: it marks the assemblies for one architecture, and .NET on another refuses to load them.
Use `DeployToMods=false` and `GenerateLaunchProfile=false` for a compile-only check.

## Building on macOS

Set `USERPROFILE`, which sets where the mod deploys, and `KsaDir`, which locates the game.

```sh
USERPROFILE="$HOME" dotnet build AdvancedFlightComputer/AdvancedFlightComputer.csproj -c Release -p:GenerateLaunchProfile=false -p:KsaDir="$HOME/Applications/Kitten Space Agency.app/Contents/Resources"
```

If Gatekeeper blocks a downloaded library, choose Allow Anyway under Privacy & Security, then restart the game.

