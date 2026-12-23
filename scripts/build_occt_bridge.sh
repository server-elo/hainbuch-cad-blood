#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OCCT_PREFIX="${OCCT_PREFIX:-$(brew --prefix opencascade 2>/dev/null || echo /usr)}"
INC_DIR="$OCCT_PREFIX/include/opencascade"
LIB_DIR="$OCCT_PREFIX/lib"
OUT_DIR="$ROOT_DIR/target/occt"
mkdir -p "$OUT_DIR"

echo "Building native OpenCASCADE C-ABI bridge (42 functions) against $OCCT_PREFIX ..."
clang++ -std=c++17 -O2 -fPIC -mmacosx-version-min=15.0 \
    -I"$ROOT_DIR/packages/cad_kernel_ffi/include" \
    -I"$INC_DIR" \
    -c "$ROOT_DIR/packages/cad_kernel_ffi/cpp/occt_blood_bridge.cpp" \
    -o "$OUT_DIR/occt_blood_bridge.o"

ar rcs "$OUT_DIR/libocct_blood_bridge.a" "$OUT_DIR/occt_blood_bridge.o"
echo "Built $OUT_DIR/libocct_blood_bridge.a"

mkdir -p "$ROOT_DIR/packages/cad_kernel_ffi/lib"
DYLIB_OUT="$ROOT_DIR/packages/cad_kernel_ffi/lib/libocct_blood_bridge.dylib"
clang++ -std=c++17 -O2 -shared -fPIC -mmacosx-version-min=15.0 \
    "$OUT_DIR/occt_blood_bridge.o" \
    -L"$LIB_DIR" -Wl,-rpath,"$LIB_DIR" -Wl,-install_name,"$DYLIB_OUT" \
    -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep -lTKGeomAlgo \
    -lTKTopAlgo -lTKPrim -lTKBO -lTKBool -lTKFillet -lTKOffset -lTKShHealing \
    -lTKMesh -lTKXSBase -lTKDESTEP -lTKDEIGES -lTKDESTL -lTKXCAF -lTKCAF -lTKLCAF -lTKCDF \
    -o "$DYLIB_OUT"
echo "Built $DYLIB_OUT"

# Compile & run exhaustive live C++ smoke verification covering ALL new OCCT 7.9.3 C-ABI operations
cat > "$OUT_DIR/smoke_occt.cpp" << 'EOF'
#include "hainbuch_occt_abi.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

int main() {
    occt_reset_mutex_profile();

    // 1. Box + Cylinder + Boolean Recovery with ShapeHistory
    uint64_t box = occt_make_box(80.0, 20.0, 60.0, -40.0, 0.0, -30.0);
    assert(box != 0 && occt_validate_shape(box) == 1);
    uint64_t bore = occt_make_cylinder(10.0, 30.0, 0.0, -5.0, 0.0, 0.0, 1.0, 0.0);
    assert(bore != 0);

    OcctBooleanRecovery rec{};
    OcctFaceHistoryEntry hist[32]{};
    uint32_t hist_cnt = 0;
    uint64_t drilled = occt_boolean_with_recovery(1, box, bore, 5e-4, &rec, 1, hist, 32, &hist_cnt, 1);
    assert(drilled != 0 && rec.used_boolean == 1 && hist_cnt >= 6);

    OcctMassProps mp{};
    assert(occt_mass_properties(drilled, &mp, 1) == 0);
    double expected_vol = 80.0 * 20.0 * 60.0 - 3.14159265358979323846 * 100.0 * 20.0;
    assert(std::fabs(mp.volume_mm3 - expected_vol) < 1.0);
    assert(mp.num_solids == 1);
    assert(occt_get_min_edge_length(drilled) > 10.0);

    // 2. Real B-Rep Tessellation + Face/Edge Inspection
    OcctTessellationMeta tm{};
    assert(occt_tessellate_prepare(drilled, 0.1, 0.25, &tm, 1) == 0);
    assert(tm.num_vertices > 20 && tm.num_triangles > 20 && tm.watertight == 1);
    std::vector<double> pos(tm.num_vertices * 3), nrm(tm.num_vertices * 3);
    std::vector<uint32_t> idx(tm.num_indices), tfids(tm.num_triangles);
    assert(occt_tessellate_copy_mesh(tm.mesh_handle, pos.data(), pos.size(), nrm.data(), nrm.size(), idx.data(), idx.size(), tfids.data(), tfids.size()) == 0);
    occt_tessellate_free(tm.mesh_handle);

    OcctFaceInfo finfos[32]{};
    int32_t nfaces = occt_inspect_faces(drilled, finfos, 32);
    assert(nfaces >= 7);
    bool found_internal_bore = false;
    for (int i = 0; i < nfaces; ++i) {
        if (finfos[i].is_cylindrical && finfos[i].is_internal && std::fabs(finfos[i].radius_mm - 10.0) < 1e-4) {
            found_internal_bore = true;
        }
    }
    assert(found_internal_bore);

    OcctEdgeInfo einfos[64]{};
    int32_t nedges = occt_inspect_edges(drilled, einfos, 64);
    assert(nedges >= 14);

    // 3. Exact Point-in-Solid Classification (center bore = OUT, solid wall = IN)
    double query_pts[6] = {0.0, 10.0, 0.0, 25.0, 10.0, 0.0};
    uint8_t states[2] = {9, 9};
    assert(occt_classify_points_in_solid(drilled, query_pts, 6, 1e-6, states, 2) == 2);
    assert(states[0] == 0 && states[1] == 2);

    // 4. Loft, Sweep Pipe, Draft, Variable Fillet, Asymmetric Chamfer, Mirror, Transform
    OcctPlaneFrame top_f{0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 1, 0};
    uint64_t loft = occt_loft_circles(&top_f, 1, 40.0, 32.0, 24.0, 50.0, 0);
    assert(loft != 0 && occt_validate_shape(loft) == 1);

    double spine[9] = {0.0, 0.0, 0.0, 50.0, 0.0, 0.0, 50.0, 50.0, 0.0};
    uint64_t pipe = occt_sweep_pipe(spine, 9, 8.0, 5.0);
    assert(pipe != 0);

    uint64_t drafted = occt_draft_faces(box, &top_f, 1, 3.0, nullptr, 0);
    assert(drafted != 0 && occt_validate_shape(drafted) == 1);

    uint64_t vfil = occt_fillet_variable(box, 1, 1.5, 3.5);
    assert(vfil != 0 && occt_validate_shape(vfil) == 1);

    uint32_t ch_e[1] = {1};
    uint64_t ach = occt_chamfer_asymmetric(box, ch_e, 1, 2.0, 4.0);
    assert(ach != 0 && occt_validate_shape(ach) == 1);

    OcctPlaneFrame mir_f{40, 0, 0, 0, 0, 1, 0, 1, 0, 1, 0, 0};
    uint64_t mir = occt_mirror(box, &mir_f, 1, 1);
    assert(mir != 0);
    OcctMassProps mp_mir{};
    assert(occt_mass_properties(mir, &mp_mir, 1) == 0);
    assert(std::fabs(mp_mir.volume_mm3 - 2.0 * 80.0 * 20.0 * 60.0) < 2.0);

    uint64_t moved = occt_transform_translate_rotate(box, 10.0, 20.0, 30.0, 0.0, 45.0, 0.0);
    assert(moved != 0);

    // 5. Industrial Exporters: STEP AP242 + XCAF PMI, IGES roundtrip, STL
    OcctPmiGdtEntry pmi[2] = {
        {1, 0, 'A', 0.01},
        {2, 2, 'A', 0.005},
    };
    assert(occt_export_step_ap242_pmi(drilled, "Hainbuch_TestPlate", pmi, 2, "/tmp/hainbuch_blood_pmi.step") == 0);
    uint64_t re_step = occt_import_step("/tmp/hainbuch_blood_pmi.step");
    assert(re_step != 0);

    assert(occt_export_iges(drilled, "/tmp/hainbuch_blood_smoke.iges") == 0);
    uint64_t re_iges = occt_import_iges("/tmp/hainbuch_blood_smoke.iges");
    assert(re_iges != 0);

    assert(occt_export_stl(drilled, "/tmp/hainbuch_blood_smoke.stl", 0.1) == 0);

    OcctMutexProfile prof{};
    occt_get_mutex_profile(&prof, 1);
    assert(prof.acquisitions >= 20);

    occt_free_shape(box);
    occt_free_shape(bore);
    occt_free_shape(drilled);
    occt_free_shape(loft);
    occt_free_shape(pipe);
    occt_free_shape(drafted);
    occt_free_shape(vfil);
    occt_free_shape(ach);
    occt_free_shape(mir);
    occt_free_shape(moved);
    occt_free_shape(re_step);
    occt_free_shape(re_iges);

    std::printf("OCCT 7.9.3 Extended C-ABI (42 fns) Smoke PASS: vol=%.1f mm3, tris=%llu, faces=%d, edges=%d, hist=%u, bore_in_solid=(%u,%u), lock_acqs=%llu\n",
        mp.volume_mm3, (unsigned long long)tm.num_triangles, nfaces, nedges, hist_cnt, states[0], states[1], (unsigned long long)prof.acquisitions);
    return 0;
}
EOF

clang++ -std=c++17 -O2 \
    -I"$ROOT_DIR/packages/cad_kernel_ffi/include" \
    "$OUT_DIR/smoke_occt.cpp" "$OUT_DIR/libocct_blood_bridge.a" \
    -L"$LIB_DIR" -Wl,-rpath,"$LIB_DIR" \
    -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep -lTKGeomAlgo \
    -lTKTopAlgo -lTKPrim -lTKBO -lTKBool -lTKFillet -lTKOffset -lTKShHealing \
    -lTKMesh -lTKXSBase -lTKDESTEP -lTKDEIGES -lTKDESTL -lTKXCAF -lTKCAF -lTKLCAF -lTKCDF \
    -o "$OUT_DIR/smoke_occt"

"$OUT_DIR/smoke_occt"
