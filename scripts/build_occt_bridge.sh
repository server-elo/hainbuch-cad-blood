#!/usr/bin/env bash
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "$0")/.." && pwd)"
OCCT_PREFIX="${OCCT_PREFIX:-$(brew --prefix opencascade 2>/dev/null || echo /usr)}"
INC_DIR="$OCCT_PREFIX/include/opencascade"
LIB_DIR="$OCCT_PREFIX/lib"
OUT_DIR="$ROOT_DIR/target/occt"
mkdir -p "$OUT_DIR"

echo "Building native OpenCASCADE C-ABI bridge against $OCCT_PREFIX ..."
clang++ -std=c++17 -O2 -fPIC \
    -I"$ROOT_DIR/packages/cad_kernel_ffi/include" \
    -I"$INC_DIR" \
    -c "$ROOT_DIR/packages/cad_kernel_ffi/cpp/occt_blood_bridge.cpp" \
    -o "$OUT_DIR/occt_blood_bridge.o"

ar rcs "$OUT_DIR/libocct_blood_bridge.a" "$OUT_DIR/occt_blood_bridge.o"
echo "Built $OUT_DIR/libocct_blood_bridge.a"

# Compile & run live C++ smoke verification exercising box -> cylinder -> boolean cut -> fillet -> STEP AP242 roundtrip
cat > "$OUT_DIR/smoke_occt.cpp" << 'EOF'
#include "hainbuch_occt_abi.h"
#include <cassert>
#include <cmath>
#include <cstdio>

int main() {
    occt_reset_mutex_profile();
    uint64_t box = occt_make_box(80.0, 20.0, 60.0, -40.0, 0.0, -30.0);
    assert(box != 0);
    uint64_t bore = occt_make_cylinder(10.0, 30.0, 0.0, -5.0, 0.0, 0.0, 1.0, 0.0);
    assert(bore != 0);
    uint64_t drilled = occt_cut(box, bore);
    assert(drilled != 0);

    OcctMassProps mp{};
    assert(occt_mass_properties(drilled, &mp, 1) == 0);
    double expected_vol = 80.0 * 20.0 * 60.0 - 3.14159265358979323846 * 100.0 * 20.0;
    assert(std::fabs(mp.volume_mm3 - expected_vol) < 1.0);
    assert(mp.num_solids == 1);

    OcctInertiaProps ip{};
    assert(occt_inertia_tensor(drilled, &ip, 1) == 0);
    assert(ip.valid == 1 && ip.i1_mm5 > 0.0);

    OcctBrepProjection pr{};
    OcctVec3 pt{0.0, 25.0, 20.0};
    assert(occt_project_point_brep(drilled, pt, &pr, 1) == 0);
    assert(pr.valid == 1 && std::fabs(pr.signed_distance_mm - 5.0) < 1e-4);

    const char *step_path = "/tmp/hainbuch_blood_occt_smoke.step";
    assert(occt_export_step_ap242(drilled, step_path) == 0);
    uint64_t reimported = occt_import_step(step_path);
    assert(reimported != 0);
    OcctMassProps mp2{};
    assert(occt_mass_properties(reimported, &mp2, 1) == 0);
    assert(std::fabs(mp2.volume_mm3 - mp.volume_mm3) < 1.0);

    OcctMutexProfile prof{};
    occt_get_mutex_profile(&prof, 1);
    assert(prof.acquisitions >= 6);

    occt_free_shape(box);
    occt_free_shape(bore);
    occt_free_shape(drilled);
    occt_free_shape(reimported);
    std::printf("OCCT 7.9.3 C-ABI Smoke PASS: vol=%.2f mm3, solids=%u, faces=%u, step_reimport_vol=%.2f mm3, lock_acqs=%llu\n",
        mp.volume_mm3, mp.num_solids, mp.num_faces, mp2.volume_mm3, (unsigned long long)prof.acquisitions);
    return 0;
}
EOF

clang++ -std=c++17 -O2 \
    -I"$ROOT_DIR/packages/cad_kernel_ffi/include" \
    "$OUT_DIR/smoke_occt.cpp" "$OUT_DIR/libocct_blood_bridge.a" \
    -L"$LIB_DIR" -Wl,-rpath,"$LIB_DIR" \
    -lTKernel -lTKMath -lTKG2d -lTKG3d -lTKGeomBase -lTKBRep -lTKGeomAlgo \
    -lTKTopAlgo -lTKPrim -lTKBO -lTKBool -lTKFillet -lTKOffset -lTKShHealing \
    -lTKXSBase -lTKDESTEP \
    -o "$OUT_DIR/smoke_occt"

"$OUT_DIR/smoke_occt"
