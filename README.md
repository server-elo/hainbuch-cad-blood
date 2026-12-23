# Hainbuch CAD — Pure Blood Edition (`v4.0.0`)

Complete, verified **Blood (`0.0.20`)** rewrite of the **Hainbuch CAD (`v19.0.1`)** precision workholding & mechanical engineering platform — now featuring **live linked OpenCASCADE 7.9.3 B-Rep geometry (42 C-ABI functions)** across CLI, MCP, Web & Desktop, **native `std.sys.Process` external solver runners** (live `gmsh 4.15.2` → MSH2 → Blood 3D FEM, CalculiX `ccx`, OpenFOAM `simpleFoam`), and a **real native macOS / Linux / Windows Metal-accelerated Desktop CAD GUI window** built on Blood's official `pkg/ui` + `pkg/ui.app`!

## Verified Workspace Quality Gates (`v4.0.0`)

- **Compiler**: `anomalyco/blood v0.0.20`
- **Workspace size**: **7 packages**, **113 `.blood` files** (106 source modules + 7 `package.blood` manifests), **71,299 LOC** Blood + **1,536 LOC** native OpenCASCADE 7.9.3 C++/H bridge
- **Type & Linearity Check**: `blood check --all-errors` -> **`ok: check`**
- **Dev Test Suite**: `blood test` -> **`86/86 passed`** (`0 failed`, `0 skipped`, `0 refused`)
- **Optimized Native Release Suite**: `blood test --release` -> **`86/86 passed`** (`0 failed`, `0 skipped`, `0 refused`)
- **Static Linter**: `blood lint packages/` -> **`ok: 0 lint findings`**
- **Code Hygiene**:
  - `0` `unsafe` / `std.Unsafe` / `extern` keywords in all 6 Blood packages (`cad_core`, `cad_sketch`, `cad_mcp`, `cad_cli`, `cad_web`, `cad_app`)
  - `0` `TODO` / `FIXME` / `STUB` markers across the entire repository
- **Standalone Native Release Binaries**:
  - **`target/hainbuch-cad-app`** (`./target/hainbuch-cad-app` or `gui` / `demo` / `web [port]`): **Native macOS / Linux / Windows Metal-accelerated Desktop CAD Window** (`pkg/ui` + `pkg/ui.app`) with unlimited Metal GPU shaded 3D viewport (`ui.View.tris`), mouse-drag 3D orbit & click-to-pick ray-triangle face highlighting (`ui.View.on_drag`), Ribbon toolbar, Workspace tabs, live FeatureManager, editable PropertyManager (`v.field`), Live OpenCASCADE 7.9.3 B-Rep & STEP AP242 export, Live Gmsh → Blood 3D FEM, atomic Undo/Redo, PDM check-in & `.hcproj` autosave!
  - **`target/hainbuch-cad-web`**: Live HTTP/1.1 Interactive 3D CAD Web Workbench (`127.0.0.1:8088`) with `IpRateLimiter`, CORS allowlist, `/api/mesh.json`, `/api/features`, `/api/render.png`, `/api/drawing.{svg,dxf,pdf}`, **live OCCT 7.9.3 `/api/export.step` & `/api/export.stl`**, `/api/export.{3mf,urdf}`, and `POST /api/mcp` (44 typed tools).
  - **`target/hainbuch-cad-cli`**: Full CLI (`occt-demo`, `solvers`, `gmsh-fem`, `iso286`, `thread-fit`, `clamping`, `campbell`, `openfoam`, `sheet-metal`, `toolbox`, `pipe-ybc`, `weldment`, `tolerance-scan`, `eval`, `sketch-demo`, `fem`, `modal`, `drawing`, `cam-full`, `urdf`, `render`, `cam-demo`, `verify-demo`, `mcp-call`, `mcp-stdio`).
- **Live Native OpenCASCADE 7.9.3 C-ABI Bridge (42 Functions)**:
  - `./scripts/build_occt_bridge.sh` builds `packages/cad_kernel_ffi/lib/libocct_blood_bridge.dylib` (linked directly by Blood at runtime!) and verifies all 42 C-ABI B-Rep/Boolean/Fillet/Chamfer/Shell/Loft/Sweep/XCAF STEP AP242 PMI/IGES/STL operations.

---

## Workspace Architecture (7 Packages)

| Package | `.blood` Files | LOC | Native Bridge | Responsibility |
| --- | ---: | ---: | --- | --- |
| `packages/cad_core` | 79 | 56,642 | Pure (`0`) | Complete engineering core: 3D Tet4/Tet10/Hex8 FEM + HRZ Modal + PCG/LDLT + Gmsh MSH2 + 3/4-grid Richardson GCI, **native `std.sys.Process` external solver runners (`solver_runner`: `gmsh`, `ccx`, `simpleFoam` with SIGKILL timeouts & strict convergence gates)**, AssemblyDocument + Sparse QR/LDLT + Motion Study + URDF, BVH CMM + Surface Coverage + ICP + GLS Covariance + 3-state ISO 1101 GD&T, Multi-sheet HLR 2D Drawing + SVG/DXF/PDF 1.4, Multi-OP CAM + Native Fanuc / Siemens 840D / Heidenhain TNC 640, All 50 `FeatureKind` variants + Incremental SHA-256 `eval_pipeline` + TNP 3.0 `ShapeHistory` + Real `std.sys.Fs` PKWARE ZIP `.hcproj` & Disk Cache & Live-Sync (`storage_io`), Benchmarks (Bench01–50) & Validation Lab (Val01–22) |
| `packages/cad_sketch` | 9 | 4,667 | Pure (`0`) | 8-variable Dual-AD, exact `u128` 2D predicates, 2D LM/QR constraint solver with branch preservation & MUS conflict core, full 2D sketch ops, 3D sketches, DXF, 2D nesting |
| `packages/cad_mcp` | 5 | 3,337 | Live OCCT | Stateful JSON-RPC 2.0 MCP (`2024-11-05`) server exposing **44 typed CAD tools** evaluated on **Live OpenCASCADE 7.9.3 B-Rep** (incl. real STEP/IGES/STL export & STEP import), sandboxed `std.sys.Fs` persistence, inline DEFLATE PNG + `F<id>` face-ID badges |
| `packages/cad_kernel_ffi` | 5 (+2 C++/H) | 2,571 (+1,536 C++) | OCCT 7.9.3 C-ABI | **Live linked 42-function OpenCASCADE 7.9.3 C-ABI (`libocct_blood_bridge.dylib`)** + high-level `live_occt` B-Rep evaluator, tessellator, exact `BRepExtrema` projection, `BRepClass3d` solid classifier, XCAF STEP AP242 PMI/IGES/STL I/O + pure-Blood kernel math |
| `packages/cad_app` | 7 | 2,511 | Metal `pkg/ui` + OCCT | **Native macOS / Linux / Windows Metal-accelerated Desktop CAD GUI (`desktop_gui.blood`)** + 64-bit floating-origin camera, Möller–Trumbore ray-triangle face picking, ViewCube, SectionPlane, TransformGizmo, 4/8-way Mouse Gestures, DE/EN i18n, fuzzy Command Palette, atomic `TransactionManager`, `.hcproj` `AutosaveManager`, `PdmRevisionTracker` + 3D Diff, headless `demo` & embedded `web` launcher |
| `packages/cad_web` | 5 | 895 | Live OCCT | Pure-Blood HTTP/1.1 Interactive 3D CAD Web Workbench (`std.sys.Net`) with sliding-window `IpRateLimiter` (429), CORS allowlist (403/204), live OCCT 7.9.3 `/api/export.step` & `/api/export.stl`, `/api/mesh.json`, `/api/features`, `/api/render.png`, `/api/drawing.{svg,dxf,pdf}`, `/api/export.{3mf,urdf}`, `POST /api/mcp` |
| `packages/cad_cli` | 3 | 676 | Live OCCT + Process | Standalone native CLI exposing all core engines, live `occt-demo`, live `solvers` & `gmsh-fem`, plus real-time `mcp-stdio` server |

---

## Build, Test, Lint & Run

```bash
# 1. Build the linked native OpenCASCADE 7.9.3 C-ABI dylib (once per machine)
./scripts/build_occt_bridge.sh

# 2. Type check, full Dev & Release test suites (86/86), and linter (0 findings)
blood check --all-errors
blood test
blood test --release
blood lint packages/

# 3. Build all 3 standalone native release binaries
mkdir -p target
blood build cad_app.main.main --release -o target/hainbuch-cad-app
blood build cad_web.server.main --release -o target/hainbuch-cad-web
blood build cad_cli.main.main --release -o target/hainbuch-cad-cli
```

### Live Usage Examples

```bash
# Open the REAL native macOS Metal-accelerated Desktop CAD Window (default mode!)
./target/hainbuch-cad-app

# Or run the headless Desktop demo / launch the embedded 3D Web Workbench
./target/hainbuch-cad-app demo
./target/hainbuch-cad-app web 8088

# Live OpenCASCADE 7.9.3 B-Rep + STEP AP242 demo from CLI
./target/hainbuch-cad-cli occt-demo

# Detect installed external solvers & run live Gmsh 4.15.2 -> MSH2 -> Blood 3D FEM
./target/hainbuch-cad-cli solvers
./target/hainbuch-cad-cli gmsh-fem 80 20 20

# Live line-streaming JSON-RPC 2.0 MCP server (44 typed tools, Live OCCT 7.9.3)
./target/hainbuch-cad-cli mcp-stdio
```
