# Yarnball

Trajectory search engine: Lambert transfers, porkchop grids, a search over flyby sequences, and refinement with one deep-space burn per leg.
AFC uses it for the route search of the mission planner (**MODE > SEARCH**).

- Source: [cairn5/ksa-yarnball](https://github.com/cairn5/ksa-yarnball), commit `be77cd2909900c86aea710e818ad295ec8e1a50b`, the `engine/` crate. The web app in `web/` is not included.
- Licence: MIT, see `LICENSE`. Copyright (c) 2026 Oliver Cairns.

Changes against that commit:

- `engine/`: works for any central body and list of bodies instead of only the Sun and its planets, with the parking and capture orbits as input. Solar system results are unchanged. The wasm interface is behind the `wasm` feature, which stays on by default.
- `engine/`: `System::arrival`, an optional table of arrival prices over speed and angle to a plane, for a target that is only a stop on the way. The search, its pruning and the refinement use it in place of the capture burn, and a search can keep routes that arrive from other directions beside the best of a sequence.
- `capi/`: new, a C interface for native programs. `capi/include/yarnball.h` documents it.

`build/build-yarnball.ps1` builds the library AFC loads.
`cargo test --release` in this folder runs the tests of the engine and of the C interface.
