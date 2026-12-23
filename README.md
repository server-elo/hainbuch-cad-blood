# Hainbuch CAD — Pure Blood Edition (`v3.0.0`)

Complete, verified **Blood (`0.0.20`)** rewrite of the **Hainbuch CAD (`v19.0.1`)** precision workholding & mechanical engineering platform — built with linear ownership, explicit effect/failure rows, zero `unsafe` in all 6 pure Blood packages, **44 typed MCP tools (36/36 canonical Rust parity + 8 helpers)**, pure-Blood RFC-1951 LZ77+Fixed-Huffman DEFLATE 3D PNG renderer with `F<id>` face-ID badges, Interactive 3D CAD Web Workbench (`cad_web`), pure-Blood Desktop CAD Architecture (`cad_app`), native OpenCASCADE 7.9.3 C-ABI bridge (**42 C-ABI functions**), real `std.sys.Fs` ZIP+SHA-256 `.hcproj` / disk cache / live-sync persistence, and zero lint findings across the entire 7-package workspace.

## Verified Workspace Quality Gates (`v3.0.0`)

- **Compiler**: `anomalyco/blood v0.0.20`
- **Workspace size**: **7 packages**, **108 `.blood` files** (101 source modules + 7 `package.blood` manifests), **68,850 LOC** Blood + **1,529 LOC** native OpenCASCADE 7.9.3 C++/H bridge
- **Type & Linearity Check**: `blood check --all-errors` -> **`ok: check`**
- **Dev Test Suite**: `blood test` -> **`83/83 passed`** (`0 failed`, `0 skipped`, `0 refused`)
- **Optimized Native Release Suite**: `blood test --release` -> **`83/83 passed`** (`0 failed`, `0 skipped`, `0 refused`)
- **Static Linter**: `blood lint` -> **`ok: 0 lint findings`**
- **Memory & Hygiene**:
  - `0` `unsafe` / `std.Unsafe` / `extern` declarations in all 6 pure packages (`cad_core`, `cad_sketch`, `cad_mcp`, `cad_cli`, `cad_web`, `cad_app`)
  - `0` `TODO` / `FIXME` / `STUB` markers across the entire repository
- **Standalone Native Release Binaries**:
  - `blood build cad_cli.main.main --release -o target/hainbuch-cad-cli` — full CLI (`iso286`, `thread-fit`, `clamping`, `campbell`, `openfoam`, `sheet-metal`, `toolbox`, `pipe-ybc`, `weldment`, `tolerance-scan`, `eval`, `sketch-demo`, `fem`, `modal`, `drawing`, `cam-full`, `urdf`, `render`, `cam-demo`, `verify-demo`, `mcp-call`, `mcp-stdio`)
  - `blood build cad_web.server.main --release -o target/hainbuch-cad-web` — live pure-Blood HTTP/1.1 Interactive 3D Orbit/Pan/Zoom Web CAD Workbench (`IpRateLimiter`, CORS allowlist, CRLF sanitizer, multi-chunk `Content-Length` reader, `/api/mesh.json`, `/api/features`, `/api/render.png`, `/api/drawing.{svg,dxf,pdf}`, `/api/export.{3mf,urdf}`, `POST /api/mcp`)
  - `blood build cad_app.main.main --release -o target/hainbuch-cad-app` — pure-Blood Desktop CAD Architecture (`CameraState` 64-bit floating origin, Möller–Trumbore ray-triangle picking, ViewCube, SectionPlane, TransformGizmo, 4/8-way Mouse Gestures, DE/EN i18n, fuzzy Command Palette, atomic multi-step `TransactionManager`, real `.hcproj` `AutosaveManager`, `PdmRevisionTracker` + 3D Diff, headless PNG viewport, embedded Web Workbench launcher)
- **Native OpenCASCADE 7.9.3 C-ABI Bridge (42 Functions)**:
  - `./scripts/build_occt_bridge.sh` compiles `packages/cad_kernel_ffi/cpp/occt_blood_bridge.cpp` against Homebrew/system OpenCASCADE 7.9.3 and verifies live B-Rep box/cylinder/Boolean recovery + `ShapeHistory`/tessellation/face+edge inspection/Loft/Sweep/Draft/Variable Fillet/Asymmetric Chamfer/Multi-Thickness Shell/Mirror/Transform/Sewing/Solid Point Classification/XCAF STEP AP242 PMI/IGES/STL (`OCCT 7.9.3 Extended C-ABI (42 fns) Smoke PASS`).

---

## Workspace Architecture (7 Packages)

| Package | `.blood` Files | LOC | FFI / `unsafe` | Responsibility |
| --- | ---: | ---: | --- | --- |
| `packages/cad_core` | 77 | 56,164 | Pure (`0`) | Complete engineering core: 3D Tet4/Tet10/Hex8 FEM + HRZ Modal + PCG/LDLT + Gmsh MSH2 + 3/4-grid Richardson GCI, AssemblyDocument + Sparse QR/LDLT + Motion Study + Steiner Inertia + URDF XML, BVH CMM + Surface Coverage + Point-to-Plane ICP + GLS Covariance + 3-state ISO 1101 B-Rep GD&T, Multi-sheet HLR 2D Drawing + Aux/Offset Section + Approval Fingerprints + SVG/DXF/PDF 1.4, Multi-OP 2.5D/3-Axis/5-Axis CAM + Drop-Cutter Gouge Check + Tri-Dexel + Native Fanuc / Siemens 840D (`CYCLE83/84/800`) / Heidenhain TNC 640 (`CYCL DEF 200/207/PLANE SPATIAL`), All 50 `FeatureKind` variants + Dynamic Sketch-Driven 3D Mesh Eval + Incremental SHA-256 `eval_pipeline` + TNP 3.0 `ShapeHistory` + Checked DAG Move/Delete/Suppress + Real `std.sys.Fs` PKWARE ZIP `.hcproj` & Disk Cache & Live-Sync (`storage_io`), `diff_part_documents`, `plan_engineering_design`, Physics Inference (`infer_clamping/openfoam/scan`, `defeature_for_simulation`), Mesh Thread & Pocket Recognition, Benchmarks (Bench01–50) & Independent Validation Lab (Val01–22) |
| `packages/cad_sketch` | 9 | 4,667 | Pure (`0`) | 8-variable Dual-AD, exact `u128` 2D predicates (`orient2d_sign`), 2D LM/QR constraint solver with branch preservation & deletion-based MUS conflict core (`analyze_conflicts`, `find_minimal_conflict_core`), full 2D sketch ops (`update_dimension_value`, `set_rectangle_dims`, `set_ellipse_dims`, `apply_named_dimensions`, `toggle_construction`, arcs, slots, ellipses, Catmull-Rom splines, fillet, chamfer, trim, split, extend, offset, mirror, patterns, DXF), 3D sketches, 2D profile nesting |
| `packages/cad_mcp` | 5 | 3,271 | Pure (`0`) | Stateful JSON-RPC 2.0 MCP (`2024-11-05`) server exposing **all 36 canonical Rust MCP tools + 8 helpers (44 total)** with full typed `inputSchema.properties` + `required`, live feature-tree mesh synchronization, sandboxed `std.sys.Fs` save/load, inline MCP `image/png` content blocks, and pure-Blood zero-GPU 3D Z-buffer rasterizer with RFC-1951 LZ77+Fixed-Huffman DEFLATE PNG compression (~28–33×), PNG Sub filter, 2×2 SSAA, and `F<id>` face-ID badges |
| `packages/cad_kernel_ffi` | 3 (+2 C++/H) | 1,771 (+1,529 C++) | C-ABI (`occt_*`) | `@repr(C)` OpenCASCADE ABI structs, `extern service OcctBridge` (**42 `occt_*` symbols**), C11 header + native OpenCASCADE 7.9.3 C++ bridge (`cpp/occt_blood_bridge.cpp`), plus pure-Blood `PlaneFrame`, 3-state `BrepPointProjection`, `InertiaTensor`, Kuhn-Munkres bipartite healing matcher, and spatial-hash `RenderMesh` quality auditing |
| `packages/cad_app` | 6 | 1,544 | Pure (`0`) | Core Desktop CAD Architecture: 64-bit floating-origin `CameraState`, ViewCube hit-testing, `SectionPlane`, Möller–Trumbore ray-triangle face picking, Window/Crossing box selection & breadcrumbs, `TransformGizmo`, 4/8-way `MouseGestureState`, DE/EN i18n, theme palettes, fuzzy Command Palette, atomic multi-step `TransactionManager`, real `.hcproj` `AutosaveManager`, `PdmRevisionTracker` + 3D Diff, headless PNG viewport & embedded Web Workbench launcher |
| `packages/cad_web` | 5 | 856 | Pure (`0`) | Pure-Blood HTTP/1.1 Interactive 3D CAD Web Workbench (`std.sys.Net`) with sliding-window `IpRateLimiter` (429), CORS origin allowlist (403/204), CRLF header sanitizer, SHA-256 session nonce, multi-chunk `Content-Length` reader, offline-first HTML5 Canvas 3D orbit/pan/zoom/wireframe workbench (`/`), `/api/mesh.json`, `/api/features`, `/api/render.png`, `/api/drawing.{svg,dxf,pdf}`, `/api/export.{3mf,urdf}`, and `POST /api/mcp` |
| `packages/cad_cli` | 3 | 577 | Pure (`0`) | Standalone native CLI exposing all core engines + real-time line-streaming `mcp-stdio` server |

---

## 2-Repo Parity Matrix vs. Rust `hainbuch-cad v19.0.1` (`d91e2b1`)

| Rust Reference Subsystem | Blood Equivalent (`v3.0.0`) | Status |
| --- | --- | --- |
| `fem`, `fem_direct`, `fem_physics`, `fem_nonlinear` | `cad_core.{fem_solver, fem_modal, fem_direct, fem_physics, fem_nonlinear, fem_gci}` | **1:1 Ported** |
| `hainbuch-sketch` + `eval_profiles` | `cad_sketch.{ad, exact, sketch2d, sketch_ops, sketch3d, profiles2d}` | **1:1 Ported** (incl. MUS conflict core & named dims) |
| `assembly` | `cad_core.{assembly, assembly_doc}` | **1:1 Ported** |
| `metrology` | `cad_core.{metrology, metrology_cmm}` | **1:1 Ported** (incl. `SurfaceCoverageReport`) |
| `drawing` | `cad_core.{drawing_pmi, drawing_engine}` | **1:1 Ported** (multi-sheet, aux/offset sections, approval fingerprints, SVG/DXF/PDF 1.4, STEP AP242 PMI) |
| `cam`, `cam_advanced` | `cad_core.{cam, cam_advanced, cam_gen}` | **1:1 Ported** (incl. native Siemens 840D & Heidenhain TNC 640 postprocessors) |
| `document`, `eval`, `project`, `disk_cache`, `featureworks`, `diff` | `cad_core.{document_featureworks, part_doc_full, eval_pipeline, storage_io, export_3mf_diff}` | **1:1 Ported** (dynamic 3D eval mesh, TNP `ShapeHistory`, real ZIP+SHA-256 `.hcproj`, disk cache, live-sync, `diff_part_documents`) |
| `optimizer`, `workholding`, `evidence`, `tolerance_scan`, `openfoam`, `clamping`, `rotordynamics`, `verify` | `cad_core.{optimizer, optimizer_full, workholding, evidence, tolerance_scan, openfoam, clamping, rotordynamics, verify_security}` | **1:1 Ported** (incl. physics inference helpers & `plan_engineering_design`) |
| `hainbuch-agent/{mcp, session, render}` | `cad_mcp.{server, tools_ext, render}` + `cad_cli.main` | **1:1 Ported** (44 typed MCP tools, inline DEFLATE PNG + `F<id>` badges, sandboxed FS) |
| `hainbuch-kernel` + `occt_bridge.cpp` | `cad_kernel_ffi.{occt_abi}` + `cpp/occt_blood_bridge.cpp` | **42 Native OCCT 7.9.3 C-ABI Functions + Pure Kernel Math** |
| `hainbuch-web` (`main.rs`, `security.rs`, `static/`) | `packages/cad_web/{server, security, workbench_ui}` | **1:1 Ported** (Interactive 3D HTML5 Canvas Workbench, rate limiter, CORS, full REST/export routes) |
| `hainbuch-app` (`viewport/`, `ui/`, `document/`) | `packages/cad_app/{viewport, ui_state, doc_runtime, main}` | **Core Desktop Architecture Ported** (GPU WGPU/egui windowing replaced by headless PNG + embedded 3D Web Workbench) |
| `tests/{engineering_benchmarks, independent_validation_lab, tnp_edit_sequences}` | `cad_core.{benchmarks_suite_tests, validation_lab_tests, phase4_parity_tests, phase5_parity_tests}` + module tests | **83/83 Dev & `--release` Tests PASS** |

---

## Build, Test, Lint & Run

```bash
# Type check & linear ownership verification
blood check --all-errors

# Run all 83 tests (dev and optimized native release)
blood test
blood test --release

# Static lint check (0 findings)
blood lint

# Build all 3 standalone native release binaries
mkdir -p target
blood build cad_cli.main.main --release -o target/hainbuch-cad-cli
blood build cad_web.server.main --release -o target/hainbuch-cad-web
blood build cad_app.main.main --release -o target/hainbuch-cad-app

# Build & smoke-test the native OpenCASCADE 7.9.3 C-ABI bridge (42 functions)
./scripts/build_occt_bridge.sh
```

### Live CLI, Desktop App, Web CAD & MCP Examples

```bash
# Desktop CAD Architecture end-to-end demo (Viewport, Picking, Gestures, Undo/Redo, PDM Diff, Autosave, PNG)
./target/hainbuch-cad-app demo

# Launch Interactive 3D Web CAD Workbench on http://127.0.0.1:8088/
./target/hainbuch-cad-web
# (or via Desktop launcher: ./target/hainbuch-cad-app web 8088)

# 3D Structural FEM, HRZ Modal, Drawing (SVG/DXF/PDF 1.4), Siemens 840D / Heidenhain TNC 640 CAM, URDF
./target/hainbuch-cad-cli fem hex8 1000
./target/hainbuch-cad-cli modal 3
./target/hainbuch-cad-cli cam-full siemens
./target/hainbuch-cad-cli cam-full heidenhain
./target/hainbuch-cad-cli render quad

# Live line-streaming JSON-RPC 2.0 MCP server (44 typed tools) over stdio
./target/hainbuch-cad-cli mcp-stdio
```
