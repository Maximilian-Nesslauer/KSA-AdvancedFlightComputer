# AFC guidance

Guidance is part of AFC under `AdvancedFlightComputer/Features/Guidance/`.
`GuidanceFeature` registers three patch blocks. The diagnostics block owns the hook the AFC menu draws from, the driver block owns the per-vehicle step, the worker hooks and the guidance pages of the AFC console, and the save block owns the save record postfix of the RCS hold of a landing burn.
Every guidance write to a craft goes through the ownership described in [../control-ownership.md](../control-ownership.md).

| Path | Purpose |
| --- | --- |
| `AdvancedFlightComputer/Features/Guidance/Modes` | Guidance modes and vehicle state. |
| `AdvancedFlightComputer/Features/Guidance/Control` | Attitude, engine, and gimbal adapters. |
| `AdvancedFlightComputer/Features/Guidance/Adapters` | Game data conversion for the solvers. |
| `AdvancedFlightComputer/Features/Guidance/Upfg` | Ascent guidance. |
| `AdvancedFlightComputer/Features/Guidance/Ui` | The guidance pages of the AFC console, their tier kit and the world overlays. The console itself is in `AdvancedFlightComputer/Features/Ui`, drawn from the loader's after-GUI hook. |
| `AdvancedFlightComputer/Features/Guidance/Numerics` | Game-independent numerical primitives and flight models. |
| `AdvancedFlightComputer/Features/Guidance/Conic` | Game-independent conic programs, frozen-sparsity `CcsAssembler`, persistent `ClarabelWorkspace` (`IScvxConicWorkspace`), and optional `ScsWorkspace` bindings. |
| `AdvancedFlightComputer/Features/Guidance/Gfold` | Game-independent G-FOLD solver. |
| `AdvancedFlightComputer/Features/Guidance/Scvx` | Game-independent successive-convexification solvers: 6-DOF touchdown in `SixDof`, 3-DOF atmospheric entry in `ThreeDof`, convex ascent in `Ascent`, the orbital entry planner in `OrbitalEntry` and the bellyflop planner in `Bellyflop`. |
| `tests/AdvancedFlightComputer.Guidance.Tests` | Console checks and Python reference fixtures, no game needed. |
| `tests/AdvancedFlightComputer.UiLogic.Tests` | Console checks of the pure console rules (stop, commit, status, setting tiers), no game needed. |
| `tests/AdvancedFlightComputer.HarnessTests` | The HeadlessHarness test mod, runs inside the real game. |
| `third_party` | Vendored native solver sources and their licenses. |
| `build` | Native build scripts and the shared payload contract. |

The root solution builds the AFC mod, the separate harness test mod, four numerical libraries, four console check projects, and the NativeChecks build check.
The four numerical projects have no game references.
Only `Conic` calls native code, so both native solvers are copied beside it.
The enclosing AFC project excludes their source trees from its compile items and uses explicit project references.

Build the solution in Debug with `dotnet build AdvancedFlightComputer.slnx -p:DeployToMods=false -p:GenerateLaunchProfile=false -p:KsaDir="<game install>" --disable-build-servers` for a managed compile check.
This command does not need native solver DLLs.
Run `build/build-clarabel.ps1` with Rust and `build/build-scs.ps1` with Zig to produce the native libraries in `build/native/<rid>/`.
Deployment and Release builds need both native libraries for their target runtime.
See [native-build.md](native-build.md) for the toolchains, runtime identifiers, ABI check, and package check.

The production payload has one `AdvancedFlightComputer` folder and one production `mod.toml`.
It includes the AFC assembly, the four numerical assemblies, both native solvers, XML patches, the root license, third-party notices, and the license texts in `licenses/`.
The same explicit `ModPayloadFile` list supplies deployment and Release packaging.
Game assemblies, loader assemblies, test assemblies, and native source files are not payload files.

The console checks can run without a game process.
For example, after a Debug build, run `dotnet tests/AdvancedFlightComputer.Guidance.Tests/Scvx/bin/Debug/net10.0/AdvancedFlightComputer.Guidance.Tests.Scvx.dll --fd` from the repository root.
The `--fd`, `--aero`, and `--impact` checks need no native solver.
The `python_ref` folders contain the retained numerical references and fixtures.
The console rules run with `dotnet run --project tests/AdvancedFlightComputer.UiLogic.Tests/UiLogic.Tests.csproj`, and exit code 0 is a pass. CI runs them in `build/ci/test-guidance.ps1`.

## Documents in this folder

| Document | What it covers |
| --- | --- |
| [runtime.md](runtime.md) | How guidance hangs on AFC: entry, patch blocks, ownership, staging, layout, console. |
| [native-build.md](native-build.md) | Building the two native solvers, the ABI check, and the package check. |
| [gfold.md](gfold.md) | The G-FOLD planner. |
| [scvx/index.md](scvx/index.md) | Successive convexification: what the ascent, entry and touchdown planners share. |
| [scvx/ascent.md](scvx/ascent.md) | The convex ascent problem. |
| [scvx/entry.md](scvx/entry.md) | The entry guidance problem (3-DOF glide and burn). |
| [scvx/touchdown.md](scvx/touchdown.md) | The touchdown guidance problem (6-DOF). |
| [orbital-entry.md](orbital-entry.md) | Orbital entry and bellyflop: the energy-domain entry planner, its tracker, the aimed deorbit, the bellyflop planner and the hand-over to touchdown. |
| [scvx-bridge.md](scvx-bridge.md) | Touchdown guidance on the craft: from the 6-DOF plan to vehicle commands. |
| [catch/index.md](catch/index.md) | Tower catches: bellyflop to the arms, the last metres, and the tower's own logic (branch code). |
| [attitude/index.md](attitude/index.md) | The attitude controller and the gimbal, RCS and fin mixers. |
| [scvx-bridge-devnotes.md](scvx-bridge-devnotes.md) | What had to be true besides the maths, learned by flying the 6-DOF path. |
| [CHANGELOG.md](CHANGELOG.md) | The release history of the guidance feature before it joined AFC. |

The solver documents keep the imported design and its notation.
Authorship remains in the Git history and root `LICENSE`.
See the root `THIRD-PARTY-NOTICES.md` for the solver attribution.

Delete the standalone PoweredGuidance, AutoStage and AutoRemoveFinishedBurns folders under `mods`, because a disabled mod still applies its XML patches.
The AFC build does not change the user's manifest.
