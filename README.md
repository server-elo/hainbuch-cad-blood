# Hainbuch CAD — Pure Blood Edition (`v2.0.0`)

Complete, verified **Blood (`0.0.20`)** rewrite of the **Hainbuch CAD (`v19.0.1`)** precision workholding & mechanical engineering platform — built with linear ownership, explicit effect/failure rows, zero `unsafe` in all 5 pure packages, **44 MCP tools (36/36 canonical Rust parity + 8 helpers)**, pure-Blood 3D PNG software renderer, pure-Blood HTTP/1.1 Web CAD Workbench (`cad_web`), native OpenCASCADE 7.9.3 C-ABI bridge (`occt_blood_bridge.cpp`), and zero lint findings across the entire 6-package workspace.

## Verified Workspace Quality Gates (`v2.0.0`)

- **Compiler**: `anomalyco/blood v0.0.20`
- **Workspace size**: **6 packages**, **98 `.blood` files** (92 source modules + 6 `package.blood` manifests), **62,696 LOC** Blood + **584 LOC** OpenCASCADE C-ABI C++/H bridge
- **Type & Linearity Check**: `blood check --all-errors` -> **`ok: check`**
- **Dev Test Suite**: `blood test` -> **`74/74 passed`** (`0 failed`, `0 skipped`, `0 refused`)
- **Optimized Native Release Suite**: `blood test --release` -> **`74/74 passed`** (`0 failed`, `0 skipped`, `0 refused`)
- **Static Linter**: `blood lint` -> **`ok: 0 lint findings`**
- **Memory & Hygiene**:
  - `0` `unsafe` / `std.Unsafe` / FFI declarations in all 5 pure packages (`cad_core`, `cad_sketch`, `cad_mcp`, `cad_cli`, `cad_web`)
  - `0` `TODO` / `FIXME` / `STUB` markers
- **Standalone Native Binaries** (`Mach-O 64-bit arm64` / native host target):
  - `blood build cad_cli.main.main --release -o target/hainbuch-cad-cli` — full CLI (`iso286`, `thread-fit`, `clamping`, `campbell`, `openfoam`, `sheet-metal`, `toolbox`, `pipe-ybc`, `weldment`, `tolerance-scan`, `eval`, `sketch-demo`, `fem`, `modal`, `drawing`, `cam-full`, `urdf`, `render`, `cam-demo`, `verify-demo`, `mcp-call`, `mcp-stdio`)
  - `blood build cad_web.server.main --release -o target/hainbuch-cad-web` — live pure-Blood HTTP/1.1 Web CAD Workbench & API server on `std.sys.Net`
- **Native OpenCASCADE 7.9.3 C-ABI Bridge**:
  - `./scripts/build_occt_bridge.sh` compiles `packages/cad_kernel_ffi/cpp/occt_blood_bridge.cpp` against Homebrew/system OpenCASCADE and verifies live B-Rep box/cylinder/cut/inertia/projection/STEP AP242 roundtrip (`OCCT 7.9.3 C-ABI Smoke PASS`).

---

## Workspace Architecture (6 Packages)

| Package | `.blood` Files | LOC | FFI / `unsafe` | Responsibility |
| --- | ---: | ---: | --- | --- |
| `packages/cad_core` | 74 | 53,378 | Pure (`0`) | Complete engineering core: 3D Tet4/Tet10/Hex8 FEM + HRZ Modal Subspace Iteration + PCG/LDLT + Gmsh MSH2 + 3/4-grid Richardson GCI, AssemblyDocument + Sparse QR/LDLT + Motion Study + Steiner Inertia + URDF XML, BVH CMM + Point-to-Plane ICP + GLS Covariance + 3-state ISO 1101 B-Rep GD&T, HLR 2D Drawing + ISO 128 Hatch + SVG/DXF/PDF 1.4, Multi-OP 2.5D/3-Axis/5-Axis CAM + Drop-Cutter Gouge Verification + Tri-Dexel + Postprocessors, All 50 `FeatureKind` variants + Incremental SHA-256 `eval_pipeline` + `.hcproj` Manifest + Disk Cache, 2-Plane ISO 1940-1 Optimizer + 301-pt Wall Ligament Cage, Certified Math, Clamping, Rotordynamics, OpenFOAM CFD, CalculiX, Tolerance Scan, Sheet Metal, Toolbox, Weldments, Pipe Routing, TNP 3.0, Evidence Graph, Workholding Pareto, Benchmarks (Bench01–50) & Independent Validation Lab (Val01–22) |
| `packages/cad_sketch` | 9 | 4,398 | Pure (`0`) | 8-variable Dual-AD, exact `u128` 2D predicates (`orient2d_sign`), 2D LM/QR constraint solver with branch preservation & MUS SketchXpert repair, full 2D sketch editing ops (arcs, slots, ellipses, centripetal Catmull-Rom splines, polygons, fillet, chamfer, trim, split, extend, offset, mirror, linear/circular patterns, DXF import/export), 3D sketches, 2D profile nesting |
| `packages/cad_kernel_ffi` | 3 (+C++/H) | 1,665 (+584 C++) | C-ABI (`occt_*`) | `@repr(C)` OpenCASCADE ABI structs, `extern service OcctBridge` (20 `occt_*` symbols), C11 header + native OpenCASCADE 7.9.3 C++ bridge (`cpp/occt_blood_bridge.cpp`), plus pure-Blood `PlaneFrame`, 3-state `BrepPointProjection`, `InertiaTensor`, Kuhn-Munkres bipartite healing matcher, and spatial-hash `RenderMesh` quality auditing |
| `packages/cad_mcp` | 5 | 2,293 | Pure (`0`) | Stateful JSON-RPC 2.0 MCP (`2024-11-05`) server exposing **all 36 canonical Rust MCP tools** + 8 helpers (**44 total**), plus pure-Blood zero-GPU 3D Z-buffer software rasterizer (2x2 SSAA, 3-point Blinn-Phong, Quad-view composer, RFC-2083 PNG + RFC-4648 Base64 encoder) |
| `packages/cad_cli` | 3 | 577 | Pure (`0`) | Standalone native CLI exposing all core engines + real-time line-streaming `mcp-stdio` server |
| `packages/cad_web` | 4 | 385 | Pure (`0`) | Pure-Blood HTTP/1.1 Web CAD Workbench (`std.sys.Net`) with hardened security layer (constant-time auth, loopback/remote policy, path traversal guard, CSP headers), live HTML5 workbench UI (`/`), `/api/render.png`, `/api/drawing.svg`, `/api/state`, `/api/health`, and `POST /api/mcp` |

---

## 2-Repo Parity Matrix vs. Rust `hainbuch-cad v19.0.1` (`d91e2b1`)

| Rust Reference Subsystem | Blood Equivalent (`v2.0.0`) | Status |
| --- | --- | --- |
| `fem`, `fem_direct`, `fem_physics`, `fem_nonlinear` | `cad_core.{fem_solver, fem_modal, fem_direct, fem_physics, fem_nonlinear, fem_gci}` | **1:1 Ported** (Tet4/Tet10/Hex8, HRZ Modal, PCG/LDLT, Gmsh MSH2, 6-DOF equilibrium, 4-grid GCI) |
| `hainbuch-sketch` + `eval_profiles` | `cad_sketch.{ad, exact, sketch2d, sketch_ops, sketch3d, profiles2d}` | **1:1 Ported** (Dual-AD LM, branch preservation, MUS repair, all edit ops, splines, DXF) |
| `assembly` | `cad_core.{assembly, assembly_doc}` | **1:1 Ported** (Sparse QR/LDLT, patterns, configs, face-pick inference, rigid groups, motion study, Steiner inertia, URDF XML) |
| `metrology` | `cad_core.{metrology, metrology_cmm}` | **1:1 Ported** (3D TriBVH CMM inspector, Point-to-Plane ICP, GLS covariance, 3-state ISO 1101 B-Rep GD&T) |
| `drawing` | `cad_core.{drawing_pmi, drawing_engine}` | **1:1 Ported** (4-view HLR, ISO 5455 scale, broken/detail views, ISO 128 hatch, SVG, DXF, native multi-page PDF 1.4, strict STEP AP242 PMI) |
| `cam`, `cam_advanced` | `cad_core.{cam, cam_advanced, cam_gen}` | **1:1 Ported** (OP1–OP5, exact ball-mill drop-cutter & gouge check, hole detection, G83/G84/helical/3+2 Euler, Adaptive Trochoidal, Tri-Dexel, Fanuc/Siemens/Heidenhain) |
| `document`, `eval`, `project`, `disk_cache`, `featureworks` | `cad_core.{document_featureworks, part_doc_full, eval_pipeline}` | **1:1 Ported** (all 50 `FeatureKind` variants, incremental SHA-256 `RebuildCache`, TNP 3.0, `.hcproj` SHA-256 manifest, disk cache LRU, FeatureWorks) |
| `optimizer`, `workholding`, `evidence`, `tolerance_scan`, `openfoam`, `clamping`, `rotordynamics` | `cad_core.{optimizer, optimizer_full, workholding, evidence, tolerance_scan, openfoam, clamping, rotordynamics}` | **1:1 Ported** (301-pt wall-ligament cage, 2-plane ISO 1940-1 balance optimizer, PMI GD&T loosening, KSS channels, 12-node Evidence Graph, 3-stage Pareto) |
| `iso286`, `threads`, `sheet_metal`, `toolbox`, `weldments`, `routing`, `wall_thickness`, `mesh_fit`, `export_3mf`, `diff`, `certified_math`, `failure`, `job`, `verify`, `tnp`, `params`, `dag`, `history`, `design_table`, `command_engine` | Corresponding `cad_core.*` modules | **1:1 Ported** |
| `hainbuch-agent/{mcp, session, render}` | `cad_mcp.{server, tools_ext, render}` + `cad_cli.main` | **1:1 Ported** (all 36/36 canonical MCP tools + 8 helpers, zero-GPU PNG/Base64 3D renderer, streaming stdio) |
| `hainbuch-kernel` + `occt_bridge.cpp` | `cad_kernel_ffi.{occt_abi}` + `cpp/occt_blood_bridge.cpp` | **Native OCCT 7.9.3 C-ABI Bridge + Pure Kernel Math** |
| `hainbuch-web` (`main.rs`, `security.rs`) | `packages/cad_web/{server, security}` | **Pure-Blood HTTP/1.1 Web CAD Workbench & Hardened API** |
| `hainbuch-app` (Desktop WGPU/egui GUI) | Headless 3D PNG Renderer + `cad_web` Interactive Workbench + `cad_cli` | **Native GPU/egui desktop shell intentionally separated from pure Blood core** |
| `tests/{engineering_benchmarks, independent_validation_lab, tnp_edit_sequences}` | `cad_core.{benchmarks_suite_tests, validation_lab_tests}` + module test suites | **74/74 dev & `--release` tests PASS** |

---

## Build, Test, Lint & Run

```bash
# Type check & linear ownership verification
blood check --all-errors

# Run all 74 tests (dev and optimized native release)
blood test
blood test --release

# Static lint check (0 findings)
blood lint

# Build standalone native CLI & Web CAD binaries
mkdir -p target
blood build cad_cli.main.main --release -o target/hainbuch-cad-cli
blood build cad_web.server.main --release -o target/hainbuch-cad-web

# Optional: build & smoke-test the native OpenCASCADE 7.9.3 C-ABI bridge
./scripts/build_occt_bridge.sh
```

### Live CLI, Web CAD & MCP Examples

```bash
# 3D Structural FEM (Hex8/Tet10 with 6-DOF equilibrium check)
./target/hainbuch-cad-cli fem hex8 1000

# 3D HRZ Tet10 Natural-Frequency Modal Analysis
./target/hainbuch-cad-cli modal 3

# 4-View HLR 2D Engineering Drawing (ISO SVG + Multi-Layer DXF + Native PDF 1.4)
./target/hainbuch-cad-cli drawing

# Zero-GPU 3D CAD Software Render (Pure Blood PNG + Base64)
./target/hainbuch-cad-cli render quad

# Full Multi-OP CNC CAM Generator (Fanuc / Siemens 840D / Heidenhain TNC 640)
./target/hainbuch-cad-cli cam-full siemens

# Export Hainbuch TOPlus Chuck Assembly to ROS/MuJoCo URDF XML
./target/hainbuch-cad-cli urdf

# Launch Pure-Blood Web CAD Workbench on http://127.0.0.1:8088/
./target/hainbuch-cad-web

# Live line-streaming JSON-RPC 2.0 MCP server (44 tools) over stdio
./target/hainbuch-cad-cli mcp-stdio
```
