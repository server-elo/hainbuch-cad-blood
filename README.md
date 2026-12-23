# Hainbuch CAD — Pure Blood Edition (`v1.0.0`)

Complete, verified **Blood (`0.0.20`)** rewrite of the **Hainbuch CAD (`v19.0.1`)** precision workholding & mechanical engineering platform — built with linear ownership, explicit effect/failure rows, zero `unsafe` in all pure packages, and zero lint warnings across the entire 5-package workspace.

## Verified Workspace Quality Gates

- **Compiler**: `anomalyco/blood v0.0.20`
- **Workspace size**: **5 packages**, **66 `.blood` files**, **48,976 LOC**
- **Type & Linearity Check**: `blood check --all-errors` -> `ok: check`
- **Dev Test Suite**: `blood test` -> **55/55 passed** (`0 failed`, `0 skipped`, `0 refused`)
- **Optimized Native Release Suite**: `blood test --release` -> **55/55 passed** (`0 failed`, `0 skipped`, `0 refused`)
- **Static Linter**: `blood lint` -> **`ok: 0 lint findings`**
- **Memory & FFI Hygiene**:
  - `0` `unsafe` / `std.Unsafe` / FFI declarations in all 4 pure packages (`cad_core`, `cad_sketch`, `cad_mcp`, `cad_cli`)
  - `0` `TODO` / `FIXME` / `STUB` markers
  - `0` uninterpolated `{var}` format bugs
- **Native Executable**: `blood build cad_cli.main.main --release -o target/hainbuch-cad-cli` produces a standalone native binary (`Mach-O 64-bit arm64` / native host target) with both CLI subcommands and a real-time line-streaming JSON-RPC 2.0 `mcp-stdio` server.

---

## Workspace Architecture (5 Packages)

| Package | Files | LOC | FFI / `unsafe` | Responsibility |
| --- | ---: | ---: | --- | --- |
| `packages/cad_core` | 54 | 43,098 | Pure (`0`) | Complete engineering core: certified math, ISO 286/965, clamping physics, rotordynamics, metrology, FEM/GCI, CalculiX, OpenFOAM, CAM, TNP 3.0, Evidence Graph, Assembly Sparse QR/LDL^T, Sheet Metal, Toolbox, Weldments, Pipe Routing, STEP PMI, Optimizer, Document/FeatureWorks, Verification & Security |
| `packages/cad_sketch` | 6 | 2,890 | Pure (`0`) | 8-variable Dual-AD, exact rounding-free `u128` 2D predicates (`orient2d_sign`), 2D LM/QR constraint solver with branch preservation & MUS SketchXpert repair, 3D Catmull-Rom/Helix sketches, 2D arc sampling, self-intersection & even-odd profile nesting |
| `packages/cad_kernel_ffi` | 2 | 1,658 | C-ABI (`occt_*`) | `@repr(C)` OpenCASCADE ABI structs, `extern service OcctBridge`, deterministic C11 header emitter (`emit_occt_c_header`), plus pure-Blood ports of `PlaneFrame`, 3-state `BrepPointProjection`, `InertiaTensor`, healing prerequisite checks, Kuhn-Munkres global bipartite face assignment with second-best ambiguity verification, and 27-neighbor spatial-hash `RenderMesh` quality auditing |
| `packages/cad_mcp` | 2 | 837 | Pure (`0`) | Stateful JSON-RPC 2.0 Model Context Protocol (`2024-11-05`) server engine exposing 20 executable CAD/CAE/CAM/Standards tools |
| `packages/cad_cli` | 2 | 493 | Pure (`0`) | Native executable CLI (`iso286`, `thread-fit`, `clamping`, `campbell`, `openfoam`, `sheet-metal`, `toolbox`, `pipe-ybc`, `weldment`, `tolerance-scan`, `eval`, `sketch-demo`, `cam-demo`, `verify-demo`, `mcp-call`) + real-time streaming `mcp-stdio` server |

---

## 2-Repo Parity Matrix vs. Rust `hainbuch-cad v19.0.1` (`d91e2b1`)

### 1. Pure Engineering, Math, Physics, Standards, Solvers & Automation (100% Ported)

| Rust Reference (`hainbuch-cad v19.0.1`) | Blood Target (`hainbuch-cad-blood v1.0.0`) | Key Capabilities Verified |
| --- | --- | --- |
| `certified_math`, `engineering`, `failure`, `job`, `lib` | `cad_core.{sha256, certified_math, engineering, failure, job, lib}` | Outward-rounded interval arithmetic (`sqrt_nonneg`, `distance3_certified`), 6-product exact `orient2d`, bound-safe `GeometryFit` & `RepairProvenance`, atomic/isolated `JobFuel` & cancellation |
| `iso286`, `threads`, `step_validation` | `cad_core.{iso286, threads, step_validation}` | ISO 286-1/2 hole/shaft tables, ISO 261/DIN 13/ISO 965-1 thread limits & mating clearance, DIN 103/UN/NPT, DIN 82 knurling, STEP AP214/AP242 validator |
| `materials`, `clamping`, `rotordynamics`, `metrology` | `cad_core.{materials, clamping, rotordynamics, metrology}` | 11 engineering alloys, nonlinear clamping operating envelope + physical re-evaluation calibration, gyroscopic damped Campbell + Sturm/bisection critical speeds + synchronous orbit, 3-state GD&T (`PASS`/`FAIL`/`NOT_VERIFIED`), 3-source measurement uncertainty & GLS spatial covariance |
| `params`, `dag`, `history`, `library`, `design_table`, `command_engine`, `evidence`, `workholding` | `cad_core.{params, dag, history, library, design_table, command_engine, evidence, workholding}` | Recursive-descent parameter evaluator, cycle-blocking DAG, deterministic `UndoHistory`, CSV design tables, transactional command engine, SHA-256/HMAC Evidence Graph with release policies, Hainbuch workholding catalog |
| `fem_direct`, `fem_physics`, `fem_nonlinear`, `fem` (GCI), `tnp`, `naming` | `cad_core.{fem_direct, fem_physics, fem_nonlinear, fem_gci, tnp}` | Sparse LDL^T with residual/PD check, 6x6 Gram rigid-body verification, Tet4 dihedral/Jacobian audit, coupled thermal-mechanical FEM, 3-grid & strict 4-grid Richardson GCI (`StationaryUnverified`/`OrderUnresolved` blocking), TNP 3.0 bijective face/edge lineage & fingerprints |
| `openfoam`, `cam_advanced`, `cam`, `tolerance_scan` | `cad_core.{openfoam, cam_advanced, cam, tolerance_scan}` | Strict KSS hydraulic/windage conservation + `MRFProperties`/`topoSet` case generation + 3-state convergence log parser, swept-cylinder collision, Fanuc/Siemens 840D/Heidenhain TNC 640 postprocessors & cross-dialect validator, Halton QMC 360° tolerance scan, CalculiX `.inp` exporter/validator & `.frd` parser |
| `wall_thickness`, `mesh_fit`, `export_3mf`, `diff`, `surfacing` | `cad_core.{wall_thickness, mesh_fit, export_3mf_diff}` | 3D DDA + Möller-Trumbore wall thickness with honest `Unmeasured`, Kahan volume, Kåsa circle, Gauss Theorema Egregium developability, CRC-32 + 3MF OPC ZIP, 3D spatial moment diff |
| `sheet_metal`, `toolbox`, `weldments`, `routing`, `assembly` | `cad_core.{sheet_metal, toolbox, weldments, routing, assembly}` | DIN 6935 bends/hems/jogs/collisions + Laser DXF/SVG, DIN 912/933/934/125/7/625 analytical volumes, 9 EN weldment profiles + parallel-transport miter cut list, 9 DIN 2605 pipes + CNC YBC schedule, hybrid dense/Sparse-LDL^T assembly LM + Sparse Givens QR `O(nnz(R))` movability (`Unverified` guard for `rem > 64`) + 3D AABB BVH |
| `drawing`, `optimizer`, `verify`, `cache`, `disk_cache`, `document`, `featureworks`, `project`, `live_sync`, `hainbuch-web/security` | `cad_core.{drawing_pmi, optimizer, verify_security, document_featureworks}` | Strict STEP AP242 semantic PMI verification + SHA-256 revision chain + ISO A4..A0 SVG title block, ISO 1940-1 auto-balance & uncertainty-aware Pareto frontier, LRU content-addressable cache, DoS resource budgets & path-traversal sandbox, certified one-click repair (`apply_certified_remedy`), B-Rep FeatureWorks recognizer |
| `hainbuch-sketch/{ad, exact, lib, sketch3d, tests}` + `eval_profiles` | `cad_sketch.{ad, exact, sketch2d, sketch3d, profiles2d, sketch_tests}` | Complete 2D/3D sketch constraint solver, Dual-AD, exact `u128` `orient2d_sign`, branch preservation, deletion-based MUS SketchXpert repair, 3-point arc sampling, self-intersection & even-odd nesting |
| `hainbuch-agent/{mcp, session}` | `cad_mcp.server` + `cad_cli.main` | Stateful JSON-RPC 2.0 MCP server (20 tools) + standalone CLI + real-time line-streaming `mcp-stdio` |

### 2. External C++ / GPU / OS Boundaries (Transparently Separated)

| Rust Component | External Runtime Dependency | Blood Representation |
| --- | --- | --- |
| `hainbuch-kernel/cpp/occt_bridge.cpp` (13.4 kLOC C++) | OpenCASCADE (OCCT) C++ B-Rep kernel | `packages/cad_kernel_ffi/src/occt_abi.blood`: exact `@repr(C)` ABI structs, `extern service OcctBridge` (`occt_*`), C11 header emitter (`emit_occt_c_header`), plus pure-Blood ports of `PlaneFrame`, `BrepPointProjection`, `InertiaTensor`, Kuhn-Munkres bipartite healing matcher, and `RenderMesh.audit_mesh_quality` |
| `hainbuch-app` (WGPU / egui desktop GUI) & `hainbuch-web` (axum / Three.js) | Native GPU / browser DOM rendering | All non-UI core logic (command engine, undo/redo, certified one-click repair, resource DoS budgets, path sandbox, live-sync envelopes, verification gates, MCP & CLI) is ported in pure Blood; viewport/UI shells remain external presentation layers |

---

## Build, Test, Lint & Run

```bash
# Type check & linear ownership verification
blood check --all-errors

# Run all 55 tests (dev and optimized -O3 native release)
blood test
blood test --release

# Static lint check (0 findings)
blood lint

# Build standalone native CLI & MCP server executable
mkdir -p target
blood build cad_cli.main.main --release -o target/hainbuch-cad-cli
```

### Example CLI & Live MCP Usage

```bash
# ISO 286-1/2 clearance/transition/interference fit
./target/hainbuch-cad-cli iso286 50 H7 g6

# ISO 965-1 metric thread pair clearance
./target/hainbuch-cad-cli thread-fit M10-6g M10-6H

# Nonlinear clamping operating envelope (6000 RPM, 40 kN draw force, Ø40 mm bar)
./target/hainbuch-cad-cli clamping 6000 40000 40

# DIN 6935 sheet-metal flat pattern & Laser DXF
./target/hainbuch-cad-cli sheet-metal
./target/hainbuch-cad-cli sheet-metal --dxf

# Real-time streaming JSON-RPC 2.0 MCP server over stdio
printf '%s\n%s\n' \
  '{"jsonrpc":"2.0","id":1,"method":"initialize","params":{}}' \
  '{"jsonrpc":"2.0","id":2,"method":"tools/list"}' \
| ./target/hainbuch-cad-cli mcp-stdio
```
