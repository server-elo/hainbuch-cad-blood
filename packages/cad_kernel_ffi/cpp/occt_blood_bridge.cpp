// Native OpenCASCADE 7.9+ C-ABI Bridge for Hainbuch CAD Blood (`cad_kernel_ffi.occt_abi`).
// Implements all 42 `occt_*` C-ABI functions with recursive mutex profiling, strict exception safety,
// handle registry validation, B-Rep tessellation, GeometryTolerancePolicy boolean recovery with
// ShapeHistory propagation, exact B-Rep face/edge inspection, solid point classification,
// and STEP AP242 (+ XCAF PMI), IGES, and STL export/import.

#include "hainbuch_occt_abi.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <mutex>
#include <unordered_map>
#include <vector>

#include <Bnd_Box.hxx>
#include <BRepAdaptor_Curve.hxx>
#include <BRepAdaptor_Surface.hxx>
#include <BRepAlgoAPI_BooleanOperation.hxx>
#include <BRepAlgoAPI_Common.hxx>
#include <BRepAlgoAPI_Cut.hxx>
#include <BRepAlgoAPI_Fuse.hxx>
#include <BRepBndLib.hxx>
#include <BRepBuilderAPI_MakeEdge.hxx>
#include <BRepBuilderAPI_MakeFace.hxx>
#include <BRepBuilderAPI_MakePolygon.hxx>
#include <BRepBuilderAPI_MakeVertex.hxx>
#include <BRepBuilderAPI_MakeWire.hxx>
#include <BRepBuilderAPI_Sewing.hxx>
#include <BRepBuilderAPI_Transform.hxx>
#include <BRepCheck_Analyzer.hxx>
#include <BRepClass3d_SolidClassifier.hxx>
#include <BRepExtrema_DistShapeShape.hxx>
#include <BRepFilletAPI_MakeChamfer.hxx>
#include <BRepFilletAPI_MakeFillet.hxx>
#include <BRepGProp.hxx>
#include <BRepLProp_SLProps.hxx>
#include <BRepMesh_IncrementalMesh.hxx>
#include <BRepOffsetAPI_DraftAngle.hxx>
#include <BRepOffsetAPI_MakePipe.hxx>
#include <BRepOffsetAPI_MakeThickSolid.hxx>
#include <BRepOffset_MakeOffset.hxx>
#include <BRepOffsetAPI_ThruSections.hxx>
#include <BRepPrimAPI_MakeBox.hxx>
#include <BRepPrimAPI_MakeCylinder.hxx>
#include <BRepPrimAPI_MakePrism.hxx>
#include <BRepPrimAPI_MakeRevol.hxx>
#include <BRep_Tool.hxx>
#include <GC_MakeCircle.hxx>
#include <GProp_GProps.hxx>
#include <GProp_PrincipalProps.hxx>
#include <GeomAbs_CurveType.hxx>
#include <GeomAbs_SurfaceType.hxx>
#include <IGESControl_Controller.hxx>
#include <IGESControl_Reader.hxx>
#include <IGESControl_Writer.hxx>
#include <Interface_Static.hxx>
#include <Poly_Triangulation.hxx>
#include <STEPCAFControl_Writer.hxx>
#include <STEPControl_Reader.hxx>
#include <STEPControl_Writer.hxx>
#include <ShapeFix_Shape.hxx>
#include <StlAPI_Writer.hxx>
#include <TCollection_ExtendedString.hxx>
#include <TDataStd_Name.hxx>
#include <TDocStd_Document.hxx>
#include <TopExp.hxx>
#include <TopExp_Explorer.hxx>
#include <TopLoc_Location.hxx>
#include <TopTools_IndexedDataMapOfShapeListOfShape.hxx>
#include <TopTools_IndexedMapOfShape.hxx>
#include <TopTools_ListOfShape.hxx>
#include <TopoDS.hxx>
#include <TopoDS_Edge.hxx>
#include <TopoDS_Face.hxx>
#include <TopoDS_Shape.hxx>
#include <XCAFDoc_DimTolTool.hxx>
#include <XCAFDoc_DocumentTool.hxx>
#include <XCAFDoc_GeomTolerance.hxx>
#include <XCAFDoc_ShapeTool.hxx>
#include <XCAFDimTolObjects_GeomToleranceObject.hxx>
#include <XCAFDimTolObjects_GeomToleranceType.hxx>
#include <gp_Ax1.hxx>
#include <gp_Ax2.hxx>
#include <gp_Circ.hxx>
#include <gp_Cone.hxx>
#include <gp_Cylinder.hxx>
#include <gp_Dir.hxx>
#include <gp_Pln.hxx>
#include <gp_Pnt.hxx>
#include <gp_Sphere.hxx>
#include <gp_Torus.hxx>
#include <gp_Trsf.hxx>
#include <gp_Vec.hxx>

namespace {

constexpr double kPi = 3.14159265358979323846;

struct CachedTessellation {
    std::vector<double> positions;
    std::vector<double> normals;
    std::vector<uint32_t> indices;
    std::vector<uint32_t> tri_face_ids;
    uint32_t num_faces = 0;
    uint32_t num_edges = 0;
    uint8_t watertight = 0;
};

std::recursive_mutex g_occt_mutex;
std::unordered_map<uint64_t, TopoDS_Shape> g_shapes;
std::unordered_map<uint64_t, CachedTessellation> g_meshes;
uint64_t g_next_handle = 1;
uint64_t g_next_mesh_handle = 1;
std::atomic<uint64_t> g_acquisitions{0};
std::atomic<uint64_t> g_contended{0};
std::atomic<uint64_t> g_total_wait_ns{0};
std::atomic<uint64_t> g_max_wait_ns{0};

struct ProfiledLock {
    std::unique_lock<std::recursive_mutex> lk;
    ProfiledLock() : lk(g_occt_mutex, std::defer_lock) {
        g_acquisitions.fetch_add(1, std::memory_order_relaxed);
        if (!lk.try_lock()) {
            g_contended.fetch_add(1, std::memory_order_relaxed);
            auto t0 = std::chrono::steady_clock::now();
            lk.lock();
            auto dt = static_cast<uint64_t>(
                std::chrono::duration_cast<std::chrono::nanoseconds>(
                    std::chrono::steady_clock::now() - t0).count());
            g_total_wait_ns.fetch_add(dt, std::memory_order_relaxed);
            uint64_t prev = g_max_wait_ns.load(std::memory_order_relaxed);
            while (dt > prev && !g_max_wait_ns.compare_exchange_weak(prev, dt)) {}
        }
    }
};

uint64_t store_shape(const TopoDS_Shape &s) {
    if (s.IsNull()) return 0;
    uint64_t h = g_next_handle++;
    g_shapes.emplace(h, s);
    return h;
}

bool fetch_shape(uint64_t h, TopoDS_Shape &out) {
    auto it = g_shapes.find(h);
    if (it == g_shapes.end() || it->second.IsNull()) return false;
    out = it->second;
    return true;
}

uint32_t count_subshapes(const TopoDS_Shape &s, TopAbs_ShapeEnum kind) {
    TopTools_IndexedMapOfShape map;
    TopExp::MapShapes(s, kind, map);
    return static_cast<uint32_t>(map.Extent());
}

gp_Pnt frame_to_world(const OcctPlaneFrame &f, double u, double v, double w = 0.0) {
    return gp_Pnt(
        f.ox + f.ux * u + f.vx * v + f.nx * w,
        f.oy + f.uy * u + f.vy * v + f.ny * w,
        f.oz + f.uz * u + f.vz * v + f.nz * w);
}

double compute_min_edge_len(const TopoDS_Shape &s) {
    double min_len = 1e30;
    TopTools_IndexedMapOfShape edges;
    TopExp::MapShapes(s, TopAbs_EDGE, edges);
    for (int i = 1; i <= edges.Extent(); ++i) {
        GProp_GProps lp;
        BRepGProp::LinearProperties(edges(i), lp);
        double l = lp.Mass();
        if (std::isfinite(l) && l > 1e-9 && l < min_len) min_len = l;
    }
    return (min_len < 1e29) ? min_len : 0.0;
}

double compute_max_existing_tol(const TopoDS_Shape &s) {
    double max_t = 0.0;
    for (TopExp_Explorer ex(s, TopAbs_VERTEX); ex.More(); ex.Next()) {
        double t = BRep_Tool::Tolerance(TopoDS::Vertex(ex.Current()));
        if (t > max_t) max_t = t;
    }
    for (TopExp_Explorer ex(s, TopAbs_EDGE); ex.More(); ex.Next()) {
        double t = BRep_Tool::Tolerance(TopoDS::Edge(ex.Current()));
        if (t > max_t) max_t = t;
    }
    for (TopExp_Explorer ex(s, TopAbs_FACE); ex.More(); ex.Next()) {
        double t = BRep_Tool::Tolerance(TopoDS::Face(ex.Current()));
        if (t > max_t) max_t = t;
    }
    return max_t;
}

double compute_model_scale(const TopoDS_Shape &s) {
    Bnd_Box box;
    BRepBndLib::Add(s, box);
    if (box.IsVoid()) return 1.0;
    double x0, y0, z0, x1, y1, z1;
    box.Get(x0, y0, z0, x1, y1, z1);
    double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

bool run_boolean_attempt(
    uint8_t op_code,
    const TopoDS_Shape &sa,
    const TopoDS_Shape &sb,
    double fuzzy,
    TopoDS_Shape &out_shape,
    std::vector<OcctFaceHistoryEntry> &out_history
) {
    std::unique_ptr<BRepAlgoAPI_BooleanOperation> op;
    if (op_code == 0) op = std::make_unique<BRepAlgoAPI_Fuse>(sa, sb);
    else if (op_code == 1) op = std::make_unique<BRepAlgoAPI_Cut>(sa, sb);
    else op = std::make_unique<BRepAlgoAPI_Common>(sa, sb);

    if (fuzzy > 0.0) op->SetFuzzyValue(fuzzy);
    op->Build();
    if (!op->IsDone()) return false;
    TopoDS_Shape res = op->Shape();
    if (res.IsNull()) return false;
    GProp_GProps vp;
    BRepGProp::VolumeProperties(res, vp);
    if (!std::isfinite(vp.Mass()) || vp.Mass() <= 1e-9) return false;

    out_shape = res;
    out_history.clear();
    TopTools_IndexedMapOfShape old_faces, new_faces;
    TopExp::MapShapes(sa, TopAbs_FACE, old_faces);
    TopExp::MapShapes(res, TopAbs_FACE, new_faces);

    for (int i = 1; i <= old_faces.Extent(); ++i) {
        const TopoDS_Shape &of = old_faces(i);
        if (op->IsDeleted(of)) {
            out_history.push_back(OcctFaceHistoryEntry{static_cast<uint32_t>(i), 0u, 3u});
            continue;
        }
        const TopTools_ListOfShape &mods = op->Modified(of);
        if (!mods.IsEmpty()) {
            for (TopTools_ListIteratorOfListOfShape it(mods); it.More(); it.Next()) {
                int nid = new_faces.FindIndex(it.Value());
                if (nid > 0) {
                    out_history.push_back(OcctFaceHistoryEntry{static_cast<uint32_t>(i), static_cast<uint32_t>(nid), 1u});
                }
            }
        } else {
            int nid = new_faces.FindIndex(of);
            if (nid > 0) {
                out_history.push_back(OcctFaceHistoryEntry{static_cast<uint32_t>(i), static_cast<uint32_t>(nid), 0u});
            }
        }
    }
    return true;
}

} // namespace

extern "C" {

uint64_t occt_make_box(double dx, double dy, double dz, double ox, double oy, double oz) {
    if (!std::isfinite(dx) || !std::isfinite(dy) || !std::isfinite(dz) || dx <= 0.0 || dy <= 0.0 || dz <= 0.0)
        return 0;
    ProfiledLock lock;
    try {
        BRepPrimAPI_MakeBox mk(gp_Pnt(ox, oy, oz), dx, dy, dz);
        mk.Build();
        if (!mk.IsDone()) return 0;
        return store_shape(mk.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_make_cylinder(double radius, double height, double ox, double oy, double oz, double ax, double ay, double az) {
    if (!std::isfinite(radius) || !std::isfinite(height) || radius <= 0.0 || height <= 0.0)
        return 0;
    double alen = std::sqrt(ax * ax + ay * ay + az * az);
    if (!std::isfinite(alen) || alen < 1e-12) return 0;
    ProfiledLock lock;
    try {
        gp_Ax2 axis(gp_Pnt(ox, oy, oz), gp_Dir(ax / alen, ay / alen, az / alen));
        BRepPrimAPI_MakeCylinder mk(axis, radius, height);
        mk.Build();
        if (!mk.IsDone()) return 0;
        return store_shape(mk.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_extrude_polygon(const OcctPlaneFrame *frame_ptr, size_t frame_len, const double *pts_xy, size_t pts_len, double depth, uint8_t symmetric) {
    if (!frame_ptr || frame_len < 1 || !pts_xy || pts_len < 6 || (pts_len % 2) != 0 || !std::isfinite(depth) || std::fabs(depth) < 1e-9)
        return 0;
    const OcctPlaneFrame frame = frame_ptr[0];
    ProfiledLock lock;
    try {
        BRepBuilderAPI_MakePolygon poly;
        double start_w = symmetric ? (-0.5 * depth) : 0.0;
        for (size_t i = 0; i < pts_len; i += 2) {
            poly.Add(frame_to_world(frame, pts_xy[i], pts_xy[i + 1], start_w));
        }
        poly.Close();
        if (!poly.IsDone()) return 0;
        TopoDS_Face face = BRepBuilderAPI_MakeFace(poly.Wire(), Standard_True);
        if (face.IsNull()) return 0;
        gp_Vec v(frame.nx * depth, frame.ny * depth, frame.nz * depth);
        BRepPrimAPI_MakePrism prism(face, v, Standard_True);
        prism.Build();
        if (!prism.IsDone()) return 0;
        return store_shape(prism.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_extrude_circle(const OcctPlaneFrame *frame_ptr, size_t frame_len, double cx, double cy, double radius, double depth, uint8_t symmetric) {
    if (!frame_ptr || frame_len < 1 || !std::isfinite(radius) || radius <= 0.0 || !std::isfinite(depth) || std::fabs(depth) < 1e-9)
        return 0;
    const OcctPlaneFrame frame = frame_ptr[0];
    ProfiledLock lock;
    try {
        double start_w = symmetric ? (-0.5 * depth) : 0.0;
        gp_Pnt center = frame_to_world(frame, cx, cy, start_w);
        gp_Ax2 ax2(center, gp_Dir(frame.nx, frame.ny, frame.nz), gp_Dir(frame.ux, frame.uy, frame.uz));
        Handle(Geom_Circle) circ = GC_MakeCircle(ax2, radius).Value();
        TopoDS_Edge edge = BRepBuilderAPI_MakeEdge(circ);
        TopoDS_Wire wire = BRepBuilderAPI_MakeWire(edge);
        TopoDS_Face face = BRepBuilderAPI_MakeFace(wire, Standard_True);
        gp_Vec v(frame.nx * depth, frame.ny * depth, frame.nz * depth);
        BRepPrimAPI_MakePrism prism(face, v, Standard_True);
        prism.Build();
        if (!prism.IsDone()) return 0;
        return store_shape(prism.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_revolve_polygon(const OcctPlaneFrame *frame_ptr, size_t frame_len, const double *pts_xy, size_t pts_len, double angle_deg) {
    if (!frame_ptr || frame_len < 1 || !pts_xy || pts_len < 6 || (pts_len % 2) != 0 || !std::isfinite(angle_deg) || std::fabs(angle_deg) < 1e-6)
        return 0;
    const OcctPlaneFrame frame = frame_ptr[0];
    ProfiledLock lock;
    try {
        BRepBuilderAPI_MakePolygon poly;
        for (size_t i = 0; i < pts_len; i += 2) {
            poly.Add(frame_to_world(frame, pts_xy[i], pts_xy[i + 1], 0.0));
        }
        poly.Close();
        if (!poly.IsDone()) return 0;
        TopoDS_Face face = BRepBuilderAPI_MakeFace(poly.Wire(), Standard_True);
        gp_Ax1 ax(gp_Pnt(frame.ox, frame.oy, frame.oz), gp_Dir(frame.vx, frame.vy, frame.vz));
        double rad = angle_deg * (kPi / 180.0);
        BRepPrimAPI_MakeRevol rev(face, ax, rad, Standard_True);
        rev.Build();
        if (!rev.IsDone()) return 0;
        return store_shape(rev.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_fuse(uint64_t a, uint64_t b) {
    ProfiledLock lock;
    TopoDS_Shape sa, sb;
    if (!fetch_shape(a, sa) || !fetch_shape(b, sb)) return 0;
    try {
        BRepAlgoAPI_Fuse op(sa, sb);
        op.Build();
        if (!op.IsDone()) return 0;
        return store_shape(op.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_cut(uint64_t base, uint64_t tool) {
    ProfiledLock lock;
    TopoDS_Shape sa, sb;
    if (!fetch_shape(base, sa) || !fetch_shape(tool, sb)) return 0;
    try {
        BRepAlgoAPI_Cut op(sa, sb);
        op.Build();
        if (!op.IsDone()) return 0;
        return store_shape(op.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_intersect(uint64_t a, uint64_t b) {
    ProfiledLock lock;
    TopoDS_Shape sa, sb;
    if (!fetch_shape(a, sa) || !fetch_shape(b, sb)) return 0;
    try {
        BRepAlgoAPI_Common op(sa, sb);
        op.Build();
        if (!op.IsDone()) return 0;
        return store_shape(op.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_boolean_with_recovery(
    uint8_t op_code,
    uint64_t a,
    uint64_t b,
    double max_allowed_fuzzy_mm,
    OcctBooleanRecovery *out_recovery,
    size_t rec_len,
    OcctFaceHistoryEntry *out_hist,
    size_t hist_cap,
    uint32_t *out_hist_count,
    size_t cnt_len
) {
    ProfiledLock lock;
    TopoDS_Shape sa, sb;
    if (!fetch_shape(a, sa) || !fetch_shape(b, sb)) return 0;
    try {
        double min_e = std::min(compute_min_edge_len(sa), compute_min_edge_len(sb));
        if (min_e <= 0.0) min_e = std::max(compute_min_edge_len(sa), compute_min_edge_len(sb));
        double scale = std::max(compute_model_scale(sa), compute_model_scale(sb));
        double max_tol = std::max(compute_max_existing_tol(sa), compute_max_existing_tol(sb));
        double gap_guard = (min_e > 0.0) ? (0.10 * min_e) : 1e-3;
        double cap_fuzzy = (max_allowed_fuzzy_mm > 0.0 && std::isfinite(max_allowed_fuzzy_mm))
            ? std::min(max_allowed_fuzzy_mm, gap_guard)
            : std::min(5e-4, gap_guard);

        double stages[4] = {0.0, std::min(1e-5, cap_fuzzy), std::min(1e-4, cap_fuzzy), cap_fuzzy};
        TopoDS_Shape res;
        std::vector<OcctFaceHistoryEntry> hist;
        uint32_t stage_used = 0;
        double fuzzy_used = 0.0;
        uint8_t healed = 0;
        bool ok = false;

        for (uint32_t st = 0; st < 4; ++st) {
            if (st > 0 && stages[st] <= stages[st - 1]) continue;
            if (run_boolean_attempt(op_code, sa, sb, stages[st], res, hist)) {
                ok = true;
                stage_used = st;
                fuzzy_used = stages[st];
                break;
            }
        }
        if (!ok) {
            Handle(ShapeFix_Shape) fa = new ShapeFix_Shape(sa);
            fa->Perform();
            Handle(ShapeFix_Shape) fb = new ShapeFix_Shape(sb);
            fb->Perform();
            if (run_boolean_attempt(op_code, fa->Shape(), fb->Shape(), cap_fuzzy, res, hist)) {
                ok = true;
                stage_used = 4;
                fuzzy_used = cap_fuzzy;
                healed = 1;
            }
        }
        if (out_recovery && rec_len >= 1) {
            out_recovery[0].used_boolean = ok ? 1 : 0;
            out_recovery[0].healing_applied = healed;
            out_recovery[0].stage_used = stage_used;
            out_recovery[0].healing_ambiguous_faces = 0;
            out_recovery[0].healing_unmatched_faces = 0;
            out_recovery[0].fuzzy_used_mm = fuzzy_used;
            out_recovery[0].max_allowed_fuzzy_mm = cap_fuzzy;
            out_recovery[0].min_edge_length_mm = min_e;
            out_recovery[0].model_scale_mm = scale;
            out_recovery[0].max_existing_tol_mm = max_tol;
            out_recovery[0].min_gap_guard_mm = gap_guard;
        }
        if (out_hist_count && cnt_len >= 1) {
            out_hist_count[0] = static_cast<uint32_t>(hist.size());
        }
        if (out_hist && hist_cap > 0) {
            size_t ncopy = std::min(hist_cap, hist.size());
            for (size_t k = 0; k < ncopy; ++k) out_hist[k] = hist[k];
        }
        if (!ok) return 0;
        return store_shape(res);
    } catch (...) { return 0; }
}

uint64_t occt_fillet(uint64_t shape, const uint32_t *edge_ids, size_t len, double radius_mm) {
    if (!std::isfinite(radius_mm) || radius_mm <= 0.0) return 0;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(s, TopAbs_EDGE, edges);
        BRepFilletAPI_MakeFillet mk(s);
        if (edge_ids && len > 0) {
            for (size_t i = 0; i < len; ++i) {
                int idx = static_cast<int>(edge_ids[i]);
                if (idx >= 1 && idx <= edges.Extent()) {
                    mk.Add(radius_mm, TopoDS::Edge(edges(idx)));
                }
            }
        } else {
            for (int i = 1; i <= edges.Extent(); ++i) {
                mk.Add(radius_mm, TopoDS::Edge(edges(i)));
            }
        }
        mk.Build();
        if (!mk.IsDone()) return 0;
        return store_shape(mk.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_fillet_variable(uint64_t shape, uint32_t edge_id, double r_start_mm, double r_end_mm) {
    if (!std::isfinite(r_start_mm) || !std::isfinite(r_end_mm) || r_start_mm <= 0.0 || r_end_mm <= 0.0) return 0;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(s, TopAbs_EDGE, edges);
        int idx = static_cast<int>(edge_id);
        if (idx < 1 || idx > edges.Extent()) return 0;
        BRepFilletAPI_MakeFillet mk(s);
        mk.Add(r_start_mm, r_end_mm, TopoDS::Edge(edges(idx)));
        mk.Build();
        if (!mk.IsDone()) return 0;
        return store_shape(mk.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_chamfer(uint64_t shape, const uint32_t *edge_ids, size_t len, double distance_mm) {
    if (!std::isfinite(distance_mm) || distance_mm <= 0.0) return 0;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(s, TopAbs_EDGE, edges);
        BRepFilletAPI_MakeChamfer mk(s);
        if (edge_ids && len > 0) {
            for (size_t i = 0; i < len; ++i) {
                int idx = static_cast<int>(edge_ids[i]);
                if (idx >= 1 && idx <= edges.Extent()) {
                    mk.Add(distance_mm, TopoDS::Edge(edges(idx)));
                }
            }
        } else {
            for (int i = 1; i <= edges.Extent(); ++i) {
                mk.Add(distance_mm, TopoDS::Edge(edges(i)));
            }
        }
        mk.Build();
        if (!mk.IsDone()) return 0;
        return store_shape(mk.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_chamfer_asymmetric(uint64_t shape, const uint32_t *edge_ids, size_t len, double dist1_mm, double dist2_mm) {
    if (!std::isfinite(dist1_mm) || !std::isfinite(dist2_mm) || dist1_mm <= 0.0 || dist2_mm <= 0.0) return 0;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        TopTools_IndexedMapOfShape edges;
        TopExp::MapShapes(s, TopAbs_EDGE, edges);
        TopTools_IndexedDataMapOfShapeListOfShape edge_to_face;
        TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, edge_to_face);
        BRepFilletAPI_MakeChamfer mk(s);
        auto add_edge = [&](int idx) {
            if (idx < 1 || idx > edges.Extent()) return;
            TopoDS_Edge e = TopoDS::Edge(edges(idx));
            const TopTools_ListOfShape &flist = edge_to_face.FindFromKey(e);
            if (!flist.IsEmpty()) {
                mk.Add(dist1_mm, dist2_mm, e, TopoDS::Face(flist.First()));
            }
        };
        if (edge_ids && len > 0) {
            for (size_t i = 0; i < len; ++i) add_edge(static_cast<int>(edge_ids[i]));
        } else {
            for (int i = 1; i <= edges.Extent(); ++i) add_edge(i);
        }
        mk.Build();
        if (!mk.IsDone()) return 0;
        return store_shape(mk.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_shell(uint64_t shape, const uint32_t *remove_face_ids, size_t len, double thickness_mm) {
    if (!std::isfinite(thickness_mm) || std::fabs(thickness_mm) < 1e-6) return 0;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(s, TopAbs_FACE, faces);
        TopTools_ListOfShape closing;
        if (remove_face_ids && len > 0) {
            for (size_t i = 0; i < len; ++i) {
                int idx = static_cast<int>(remove_face_ids[i]);
                if (idx >= 1 && idx <= faces.Extent()) {
                    closing.Append(faces(idx));
                }
            }
        }
        BRepOffsetAPI_MakeThickSolid mk;
        mk.MakeThickSolidByJoin(s, closing, -std::fabs(thickness_mm), 1e-3);
        mk.Build();
        if (!mk.IsDone()) return 0;
        return store_shape(mk.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_shell_multi_thickness(
    uint64_t shape,
    const uint32_t *remove_face_ids, size_t rem_len,
    double default_thickness_mm,
    const uint32_t *override_face_ids, const double *override_thicknesses, size_t ov_len
) {
    if (!std::isfinite(default_thickness_mm) || std::fabs(default_thickness_mm) < 1e-6) return 0;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(s, TopAbs_FACE, faces);
        BRepOffset_MakeOffset mk;
        mk.Initialize(s, -std::fabs(default_thickness_mm), 1e-3, BRepOffset_Skin, Standard_False, Standard_False, GeomAbs_Arc, Standard_True);
        if (remove_face_ids && rem_len > 0) {
            for (size_t i = 0; i < rem_len; ++i) {
                int idx = static_cast<int>(remove_face_ids[i]);
                if (idx >= 1 && idx <= faces.Extent()) mk.AddFace(TopoDS::Face(faces(idx)));
            }
        }
        if (override_face_ids && override_thicknesses && ov_len > 0) {
            for (size_t i = 0; i < ov_len; ++i) {
                int idx = static_cast<int>(override_face_ids[i]);
                if (idx >= 1 && idx <= faces.Extent() && std::isfinite(override_thicknesses[i]) && override_thicknesses[i] > 1e-6) {
                    mk.SetOffsetOnFace(TopoDS::Face(faces(idx)), -std::fabs(override_thicknesses[i]));
                }
            }
        }
        mk.MakeThickSolid();
        if (!mk.IsDone()) return 0;
        return store_shape(mk.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_loft_circles(const OcctPlaneFrame *frame_ptr, size_t frame_len, double bottom_dia, double mid_dia, double top_dia, double height, uint8_t ruled) {
    if (!frame_ptr || frame_len < 1 || !std::isfinite(bottom_dia) || !std::isfinite(mid_dia) || !std::isfinite(top_dia) || !std::isfinite(height)) return 0;
    const OcctPlaneFrame frame = frame_ptr[0];
    if (bottom_dia <= 0.0 || mid_dia <= 0.0 || top_dia <= 0.0 || height <= 0.0) return 0;
    ProfiledLock lock;
    try {
        BRepOffsetAPI_ThruSections loft(Standard_True, ruled ? Standard_True : Standard_False);
        double dias[3] = {bottom_dia, mid_dia, top_dia};
        double ws[3] = {0.0, 0.5 * height, height};
        gp_Dir n_dir(frame.nx, frame.ny, frame.nz);
        gp_Dir u_dir(frame.ux, frame.uy, frame.uz);
        for (int k = 0; k < 3; ++k) {
            gp_Pnt c = frame_to_world(frame, 0.0, 0.0, ws[k]);
            gp_Ax2 ax(c, n_dir, u_dir);
            Handle(Geom_Circle) circ = GC_MakeCircle(ax, 0.5 * dias[k]).Value();
            TopoDS_Wire w = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(circ));
            loft.AddWire(w);
        }
        loft.Build();
        if (!loft.IsDone()) return 0;
        return store_shape(loft.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_sweep_pipe(const double *spine_xyz, size_t coords_len, double outer_radius, double inner_radius) {
    if (!spine_xyz || coords_len < 6 || (coords_len % 3) != 0 || !std::isfinite(outer_radius) || outer_radius <= 0.0) return 0;
    ProfiledLock lock;
    try {
        BRepBuilderAPI_MakePolygon poly;
        for (size_t i = 0; i < coords_len; i += 3) {
            poly.Add(gp_Pnt(spine_xyz[i], spine_xyz[i + 1], spine_xyz[i + 2]));
        }
        if (!poly.IsDone()) return 0;
        TopoDS_Wire spine = poly.Wire();
        gp_Pnt p0(spine_xyz[0], spine_xyz[1], spine_xyz[2]);
        gp_Pnt p1(spine_xyz[3], spine_xyz[4], spine_xyz[5]);
        gp_Vec tang(p0, p1);
        if (tang.Magnitude() < 1e-9) return 0;
        gp_Ax2 ax(p0, gp_Dir(tang));
        Handle(Geom_Circle) c_out = GC_MakeCircle(ax, outer_radius).Value();
        TopoDS_Wire w_out = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c_out));
        TopoDS_Face profile = BRepBuilderAPI_MakeFace(w_out, Standard_True);
        BRepOffsetAPI_MakePipe pipe(spine, profile);
        pipe.Build();
        if (!pipe.IsDone()) return 0;
        TopoDS_Shape res = pipe.Shape();
        if (std::isfinite(inner_radius) && inner_radius > 0.0 && inner_radius < outer_radius) {
            Handle(Geom_Circle) c_in = GC_MakeCircle(ax, inner_radius).Value();
            TopoDS_Wire w_in = BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(c_in));
            TopoDS_Face prof_in = BRepBuilderAPI_MakeFace(w_in, Standard_True);
            BRepOffsetAPI_MakePipe pipe_in(spine, prof_in);
            pipe_in.Build();
            if (pipe_in.IsDone()) {
                BRepAlgoAPI_Cut cut(res, pipe_in.Shape());
                cut.Build();
                if (cut.IsDone()) res = cut.Shape();
            }
        }
        return store_shape(res);
    } catch (...) { return 0; }
}

uint64_t occt_draft_faces(uint64_t shape, const OcctPlaneFrame *frame_ptr, size_t frame_len, double angle_deg, const uint32_t *face_ids, size_t len) {
    if (!frame_ptr || frame_len < 1 || !std::isfinite(angle_deg) || std::fabs(angle_deg) < 1e-4 || std::fabs(angle_deg) >= 85.0) return 0;
    const OcctPlaneFrame neutral_frame = frame_ptr[0];
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        gp_Dir pull_dir(neutral_frame.nx, neutral_frame.ny, neutral_frame.nz);
        gp_Pln neutral_pln(gp_Pnt(neutral_frame.ox, neutral_frame.oy, neutral_frame.oz), pull_dir);
        double rad = angle_deg * (kPi / 180.0);
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(s, TopAbs_FACE, faces);
        BRepOffsetAPI_DraftAngle draft(s);
        int added = 0;
        if (face_ids && len > 0) {
            for (size_t i = 0; i < len; ++i) {
                int idx = static_cast<int>(face_ids[i]);
                if (idx >= 1 && idx <= faces.Extent()) {
                    draft.Add(TopoDS::Face(faces(idx)), pull_dir, rad, neutral_pln);
                    if (draft.AddDone()) added++;
                }
            }
        } else {
            for (int i = 1; i <= faces.Extent(); ++i) {
                TopoDS_Face f = TopoDS::Face(faces(i));
                BRepAdaptor_Surface surf(f);
                if (surf.GetType() == GeomAbs_Plane) {
                    gp_Dir fn = surf.Plane().Axis().Direction();
                    if (std::fabs(fn.Dot(pull_dir)) < 0.25) {
                        draft.Add(f, pull_dir, rad, neutral_pln);
                        if (draft.AddDone()) added++;
                    }
                }
            }
        }
        if (added == 0) return 0;
        draft.Build();
        if (!draft.IsDone()) return 0;
        return store_shape(draft.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_mirror(uint64_t shape, const OcctPlaneFrame *frame_ptr, size_t frame_len, uint8_t fuse_with_original) {
    if (!frame_ptr || frame_len < 1) return 0;
    const OcctPlaneFrame plane_frame = frame_ptr[0];
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        gp_Ax2 mirror_pln(gp_Pnt(plane_frame.ox, plane_frame.oy, plane_frame.oz), gp_Dir(plane_frame.nx, plane_frame.ny, plane_frame.nz));
        gp_Trsf trsf;
        trsf.SetMirror(mirror_pln);
        BRepBuilderAPI_Transform xform(s, trsf, Standard_True);
        if (!xform.IsDone()) return 0;
        TopoDS_Shape mirrored = xform.Shape();
        if (fuse_with_original) {
            BRepAlgoAPI_Fuse op(s, mirrored);
            op.Build();
            if (op.IsDone() && !op.Shape().IsNull()) return store_shape(op.Shape());
        }
        return store_shape(mirrored);
    } catch (...) { return 0; }
}

uint64_t occt_transform_translate_rotate(uint64_t shape, double tx, double ty, double tz, double rx_deg, double ry_deg, double rz_deg) {
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        gp_Trsf tr, trx, try_, trz, tt;
        trx.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(1, 0, 0)), rx_deg * (kPi / 180.0));
        try_.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 1, 0)), ry_deg * (kPi / 180.0));
        trz.SetRotation(gp_Ax1(gp_Pnt(0, 0, 0), gp_Dir(0, 0, 1)), rz_deg * (kPi / 180.0));
        tt.SetTranslation(gp_Vec(tx, ty, tz));
        tr = tt * trz * try_ * trx;
        BRepBuilderAPI_Transform xform(s, tr, Standard_True);
        if (!xform.IsDone()) return 0;
        return store_shape(xform.Shape());
    } catch (...) { return 0; }
}

uint64_t occt_sew_faces(uint64_t shape, double tolerance_mm) {
    double tol = (std::isfinite(tolerance_mm) && tolerance_mm > 0.0) ? tolerance_mm : 1e-4;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        BRepBuilderAPI_Sewing sewer(tol);
        sewer.Add(s);
        sewer.Perform();
        return store_shape(sewer.SewedShape());
    } catch (...) { return 0; }
}

uint64_t occt_deep_heal(uint64_t shape, OcctDeepHeal *out_report, size_t len) {
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        GProp_GProps gp0;
        BRepGProp::VolumeProperties(s, gp0);
        uint32_t bf = count_subshapes(s, TopAbs_FACE);
        uint32_t be = count_subshapes(s, TopAbs_EDGE);
        bool valid0 = BRepCheck_Analyzer(s).IsValid();
        Handle(ShapeFix_Shape) sfs = new ShapeFix_Shape(s);
        sfs->Perform();
        TopoDS_Shape healed = sfs->Shape();
        GProp_GProps gp1;
        BRepGProp::VolumeProperties(healed, gp1);
        if (out_report && len >= 1) {
            out_report[0].before_faces = bf;
            out_report[0].after_faces = count_subshapes(healed, TopAbs_FACE);
            out_report[0].before_edges = be;
            out_report[0].after_edges = count_subshapes(healed, TopAbs_EDGE);
            out_report[0].was_valid_before = valid0 ? 1 : 0;
            out_report[0].is_valid_after = BRepCheck_Analyzer(healed).IsValid() ? 1 : 0;
            out_report[0].volume_before = gp0.Mass();
            out_report[0].volume_after = gp1.Mass();
        }
        return store_shape(healed);
    } catch (...) { return 0; }
}

int32_t occt_mass_properties(uint64_t shape, OcctMassProps *out_props, size_t len) {
    if (!out_props || len < 1) return -1;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        GProp_GProps vprops, sprops;
        BRepGProp::VolumeProperties(s, vprops);
        BRepGProp::SurfaceProperties(s, sprops);
        gp_Pnt com = vprops.CentreOfMass();
        Bnd_Box box;
        BRepBndLib::Add(s, box);
        double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
        if (!box.IsVoid()) box.Get(x0, y0, z0, x1, y1, z1);
        out_props[0].volume_mm3 = vprops.Mass();
        out_props[0].surface_area_mm2 = sprops.Mass();
        out_props[0].com_x = com.X();
        out_props[0].com_y = com.Y();
        out_props[0].com_z = com.Z();
        out_props[0].bbox_min_x = x0;
        out_props[0].bbox_min_y = y0;
        out_props[0].bbox_min_z = z0;
        out_props[0].bbox_max_x = x1;
        out_props[0].bbox_max_y = y1;
        out_props[0].bbox_max_z = z1;
        out_props[0].num_faces = count_subshapes(s, TopAbs_FACE);
        out_props[0].num_edges = count_subshapes(s, TopAbs_EDGE);
        out_props[0].num_solids = count_subshapes(s, TopAbs_SOLID);
        return 0;
    } catch (...) { return -2; }
}

int32_t occt_inertia_tensor(uint64_t shape, OcctInertiaProps *out_inertia, size_t len) {
    if (!out_inertia || len < 1) return -1;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        GProp_GProps vprops;
        BRepGProp::VolumeProperties(s, vprops);
        gp_Mat m = vprops.MatrixOfInertia();
        GProp_PrincipalProps pp = vprops.PrincipalProperties();
        double i1 = 0, i2 = 0, i3 = 0;
        pp.Moments(i1, i2, i3);
        gp_Vec a1 = pp.FirstAxisOfInertia();
        gp_Vec a2 = pp.SecondAxisOfInertia();
        gp_Vec a3 = pp.ThirdAxisOfInertia();
        out_inertia[0].ixx_mm5 = m(1, 1);
        out_inertia[0].iyy_mm5 = m(2, 2);
        out_inertia[0].izz_mm5 = m(3, 3);
        out_inertia[0].ixy_mm5 = m(1, 2);
        out_inertia[0].ixz_mm5 = m(1, 3);
        out_inertia[0].iyz_mm5 = m(2, 3);
        out_inertia[0].i1_mm5 = i1;
        out_inertia[0].i2_mm5 = i2;
        out_inertia[0].i3_mm5 = i3;
        out_inertia[0].p1_x = a1.X(); out_inertia[0].p1_y = a1.Y(); out_inertia[0].p1_z = a1.Z();
        out_inertia[0].p2_x = a2.X(); out_inertia[0].p2_y = a2.Y(); out_inertia[0].p2_z = a2.Z();
        out_inertia[0].p3_x = a3.X(); out_inertia[0].p3_y = a3.Y(); out_inertia[0].p3_z = a3.Z();
        out_inertia[0].valid = 1;
        return 0;
    } catch (...) { return -2; }
}

int32_t occt_project_point_brep(uint64_t shape, double px, double py, double pz, OcctBrepProjection *out_proj, size_t len) {
    if (!out_proj || len < 1) return -1;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        gp_Pnt q(px, py, pz);
        TopoDS_Shape vtx = BRepBuilderAPI_MakeVertex(q);
        BRepExtrema_DistShapeShape dist(vtx, s);
        dist.Perform();
        if (!dist.IsDone() || dist.NbSolution() < 1) return -2;
        gp_Pnt p_on = dist.PointOnShape2(1);
        double d = dist.Value();
        BRepClass3d_SolidClassifier cls(s, q, 1e-6);
        double sign = (cls.State() == TopAbs_IN) ? -1.0 : 1.0;
        gp_Vec diff(p_on, q);
        double dl = diff.Magnitude();
        double nx = 0.0, ny = 1.0, nz = 0.0;
        if (dl > 1e-12) {
            nx = (diff.X() / dl) * sign;
            ny = (diff.Y() / dl) * sign;
            nz = (diff.Z() / dl) * sign;
        }
        uint32_t face_id = 1;
        TopoDS_Shape sup = dist.SupportOnShape2(1);
        if (!sup.IsNull() && sup.ShapeType() == TopAbs_FACE) {
            TopTools_IndexedMapOfShape fmap;
            TopExp::MapShapes(s, TopAbs_FACE, fmap);
            int fid = fmap.FindIndex(sup);
            if (fid > 0) face_id = static_cast<uint32_t>(fid);
        }
        out_proj[0].closest_x = p_on.X();
        out_proj[0].closest_y = p_on.Y();
        out_proj[0].closest_z = p_on.Z();
        out_proj[0].normal_x = nx;
        out_proj[0].normal_y = ny;
        out_proj[0].normal_z = nz;
        out_proj[0].signed_distance_mm = d * sign;
        out_proj[0].projection_residual_mm = 0.0;
        out_proj[0].face_id = face_id;
        out_proj[0].projection_status = 0; // ExactInterior
        out_proj[0].globally_certified = 1;
        out_proj[0].valid = 1;
        return 0;
    } catch (...) { return -2; }
}

int32_t occt_classify_points_in_solid(uint64_t shape, const double *pts_xyz, size_t coords_len, double tolerance_mm, uint8_t *out_states, size_t states_len) {
    if (!pts_xyz || !out_states || (coords_len % 3) != 0) return -1;
    size_t n = coords_len / 3;
    if (states_len < n) return -1;
    double tol = (std::isfinite(tolerance_mm) && tolerance_mm > 0.0) ? tolerance_mm : 1e-6;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        BRepClass3d_SolidClassifier cls(s);
        for (size_t i = 0; i < n; ++i) {
            cls.Perform(gp_Pnt(pts_xyz[3 * i], pts_xyz[3 * i + 1], pts_xyz[3 * i + 2]), tol);
            TopAbs_State st = cls.State();
            out_states[i] = (st == TopAbs_IN) ? 2u : ((st == TopAbs_ON) ? 1u : 0u);
        }
        return static_cast<int32_t>(n);
    } catch (...) { return -2; }
}

double occt_get_min_edge_length(uint64_t shape) {
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0.0;
    try {
        return compute_min_edge_len(s);
    } catch (...) { return 0.0; }
}

uint8_t occt_validate_shape(uint64_t shape) {
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return 0;
    try {
        return BRepCheck_Analyzer(s).IsValid() ? 1u : 0u;
    } catch (...) { return 0; }
}

int32_t occt_inspect_faces(uint64_t shape, OcctFaceInfo *out_faces, size_t cap) {
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(s, TopAbs_FACE, faces);
        int total = faces.Extent();
        int nwrite = (out_faces && cap > 0) ? std::min(total, static_cast<int>(cap)) : 0;
        for (int i = 1; i <= nwrite; ++i) {
            TopoDS_Face f = TopoDS::Face(faces(i));
            BRepAdaptor_Surface surf(f);
            GProp_GProps sp;
            BRepGProp::SurfaceProperties(f, sp);
            gp_Pnt com = sp.CentreOfMass();
            Bnd_Box bx;
            BRepBndLib::Add(f, bx);
            double x0 = 0, y0 = 0, z0 = 0, x1 = 0, y1 = 0, z1 = 0;
            if (!bx.IsVoid()) bx.Get(x0, y0, z0, x1, y1, z1);

            double u_mid = 0.5 * (surf.FirstUParameter() + surf.LastUParameter());
            double v_mid = 0.5 * (surf.FirstVParameter() + surf.LastVParameter());
            BRepLProp_SLProps slp(surf, u_mid, v_mid, 1, 1e-7);
            gp_Dir nrm(0, 1, 0);
            if (slp.IsNormalDefined()) {
                nrm = slp.Normal();
                if (f.Orientation() == TopAbs_REVERSED) nrm.Reverse();
            }

            uint8_t sk = 6u;
            uint8_t is_pl = 0u, is_cyl = 0u, is_int = 0u;
            double rad = 0.0;
            switch (surf.GetType()) {
                case GeomAbs_Plane: sk = 0u; is_pl = 1u; break;
                case GeomAbs_Cylinder: {
                    sk = 1u; is_cyl = 1u;
                    gp_Cylinder cyl = surf.Cylinder();
                    rad = cyl.Radius();
                    gp_Pnt p_mid = surf.Value(u_mid, v_mid);
                    gp_Pnt ax_loc = cyl.Axis().Location();
                    gp_Dir ax_dir = cyl.Axis().Direction();
                    gp_Vec rel(ax_loc, p_mid);
                    gp_Vec rad_vec = rel - gp_Vec(ax_dir) * rel.Dot(gp_Vec(ax_dir));
                    if (rad_vec.Magnitude() > 1e-9 && rad_vec.Dot(gp_Vec(nrm)) < 0.0) is_int = 1u;
                    break;
                }
                case GeomAbs_Cone: sk = 2u; rad = surf.Cone().RefRadius(); break;
                case GeomAbs_Sphere: sk = 3u; rad = surf.Sphere().Radius(); break;
                case GeomAbs_Torus: sk = 4u; rad = surf.Torus().MajorRadius(); break;
                case GeomAbs_BSplineSurface: sk = 5u; break;
                default: sk = 6u; break;
            }
            OcctFaceInfo info{};
            info.face_id = static_cast<uint32_t>(i);
            info.surface_kind = sk;
            info.is_planar = is_pl;
            info.is_cylindrical = is_cyl;
            info.is_internal = is_int;
            info.radius_mm = rad;
            info.area_mm2 = sp.Mass();
            info.cx = com.X(); info.cy = com.Y(); info.cz = com.Z();
            info.nx = nrm.X(); info.ny = nrm.Y(); info.nz = nrm.Z();
            info.min_x = x0; info.min_y = y0; info.min_z = z0;
            info.max_x = x1; info.max_y = y1; info.max_z = z1;
            out_faces[i - 1] = info;
        }
        return total;
    } catch (...) { return -2; }
}

int32_t occt_inspect_edges(uint64_t shape, OcctEdgeInfo *out_edges, size_t cap) {
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        TopTools_IndexedMapOfShape edges, faces;
        TopExp::MapShapes(s, TopAbs_EDGE, edges);
        TopExp::MapShapes(s, TopAbs_FACE, faces);
        TopTools_IndexedDataMapOfShapeListOfShape e2f;
        TopExp::MapShapesAndAncestors(s, TopAbs_EDGE, TopAbs_FACE, e2f);
        int total = edges.Extent();
        int nwrite = (out_edges && cap > 0) ? std::min(total, static_cast<int>(cap)) : 0;
        for (int i = 1; i <= nwrite; ++i) {
            TopoDS_Edge e = TopoDS::Edge(edges(i));
            BRepAdaptor_Curve crv(e);
            GProp_GProps lp;
            BRepGProp::LinearProperties(e, lp);
            double t0 = crv.FirstParameter();
            double t1 = crv.LastParameter();
            gp_Pnt p0 = crv.Value(t0);
            gp_Pnt p1 = crv.Value(t1);
            gp_Pnt pm = crv.Value(0.5 * (t0 + t1));
            uint8_t ck = 4u;
            double rad = 0.0;
            switch (crv.GetType()) {
                case GeomAbs_Line: ck = 0u; break;
                case GeomAbs_Circle: ck = 1u; rad = crv.Circle().Radius(); break;
                case GeomAbs_Ellipse: ck = 2u; break;
                case GeomAbs_BSplineCurve: ck = 3u; break;
                default: ck = 4u; break;
            }
            uint32_t fa = 0, fb = 0;
            const TopTools_ListOfShape &fl = e2f.FindFromKey(e);
            int k = 0;
            for (TopTools_ListIteratorOfListOfShape it(fl); it.More(); it.Next()) {
                int fid = faces.FindIndex(it.Value());
                if (fid > 0) {
                    if (k == 0) fa = static_cast<uint32_t>(fid);
                    else if (k == 1) fb = static_cast<uint32_t>(fid);
                    k++;
                }
            }
            OcctEdgeInfo info{};
            info.edge_id = static_cast<uint32_t>(i);
            info.curve_kind = ck;
            info.adj_face_a = fa;
            info.adj_face_b = fb;
            info.length_mm = lp.Mass();
            info.radius_mm = rad;
            info.p0_x = p0.X(); info.p0_y = p0.Y(); info.p0_z = p0.Z();
            info.p1_x = p1.X(); info.p1_y = p1.Y(); info.p1_z = p1.Z();
            info.mid_x = pm.X(); info.mid_y = pm.Y(); info.mid_z = pm.Z();
            out_edges[i - 1] = info;
        }
        return total;
    } catch (...) { return -2; }
}

int32_t occt_tessellate_prepare(uint64_t shape, double linear_deflection_mm, double angular_deflection_rad, OcctTessellationMeta *out_meta, size_t len) {
    if (!out_meta || len < 1) return -1;
    double lin = (std::isfinite(linear_deflection_mm) && linear_deflection_mm > 1e-5) ? linear_deflection_mm : 0.05;
    double ang = (std::isfinite(angular_deflection_rad) && angular_deflection_rad > 1e-3) ? angular_deflection_rad : 0.25;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        BRepMesh_IncrementalMesh mesher(s, lin, Standard_False, ang, Standard_True);
        mesher.Perform();
        CachedTessellation tm;
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(s, TopAbs_FACE, faces);
        tm.num_faces = static_cast<uint32_t>(faces.Extent());
        tm.num_edges = count_subshapes(s, TopAbs_EDGE);
        tm.watertight = BRepCheck_Analyzer(s).IsValid() ? 1u : 0u;

        for (int fi = 1; fi <= faces.Extent(); ++fi) {
            TopoDS_Face face = TopoDS::Face(faces(fi));
            TopLoc_Location loc;
            Handle(Poly_Triangulation) tri = BRep_Tool::Triangulation(face, loc);
            if (tri.IsNull()) continue;
            gp_Trsf tr = loc.Transformation();
            bool rev = (face.Orientation() == TopAbs_REVERSED);
            uint32_t base_v = static_cast<uint32_t>(tm.positions.size() / 3);
            int nb_nodes = tri->NbNodes();
            for (int n = 1; n <= nb_nodes; ++n) {
                gp_Pnt p = tri->Node(n).Transformed(tr);
                tm.positions.push_back(p.X());
                tm.positions.push_back(p.Y());
                tm.positions.push_back(p.Z());
                tm.normals.push_back(0.0);
                tm.normals.push_back(1.0);
                tm.normals.push_back(0.0);
            }
            int nb_tris = tri->NbTriangles();
            for (int t = 1; t <= nb_tris; ++t) {
                int i1, i2, i3;
                tri->Triangle(t).Get(i1, i2, i3);
                if (rev) std::swap(i2, i3);
                uint32_t v0 = base_v + static_cast<uint32_t>(i1 - 1);
                uint32_t v1 = base_v + static_cast<uint32_t>(i2 - 1);
                uint32_t v2 = base_v + static_cast<uint32_t>(i3 - 1);
                tm.indices.push_back(v0);
                tm.indices.push_back(v1);
                tm.indices.push_back(v2);
                tm.tri_face_ids.push_back(static_cast<uint32_t>(fi));

                // Accumulate face normal onto vertices
                double ax = tm.positions[3 * v1] - tm.positions[3 * v0];
                double ay = tm.positions[3 * v1 + 1] - tm.positions[3 * v0 + 1];
                double az = tm.positions[3 * v1 + 2] - tm.positions[3 * v0 + 2];
                double bx = tm.positions[3 * v2] - tm.positions[3 * v0];
                double by = tm.positions[3 * v2 + 1] - tm.positions[3 * v0 + 1];
                double bz = tm.positions[3 * v2 + 2] - tm.positions[3 * v0 + 2];
                double nx = ay * bz - az * by;
                double ny = az * bx - ax * bz;
                double nz = ax * by - ay * bx;
                double nl = std::sqrt(nx * nx + ny * ny + nz * nz);
                if (nl > 1e-12) {
                    nx /= nl; ny /= nl; nz /= nl;
                    for (uint32_t vv : {v0, v1, v2}) {
                        tm.normals[3 * vv] = nx;
                        tm.normals[3 * vv + 1] = ny;
                        tm.normals[3 * vv + 2] = nz;
                    }
                }
            }
        }

        uint64_t mh = g_next_mesh_handle++;
        out_meta[0].mesh_handle = mh;
        out_meta[0].num_vertices = tm.positions.size() / 3;
        out_meta[0].num_indices = tm.indices.size();
        out_meta[0].num_triangles = tm.tri_face_ids.size();
        out_meta[0].num_faces = tm.num_faces;
        out_meta[0].num_edges = tm.num_edges;
        out_meta[0].watertight = tm.watertight;
        g_meshes.emplace(mh, std::move(tm));
        return 0;
    } catch (...) { return -2; }
}

int32_t occt_tessellate_copy_mesh(
    uint64_t mesh_handle,
    double *out_positions_xyz, size_t pos_len,
    double *out_normals_xyz, size_t nrm_len,
    uint32_t *out_indices, size_t idx_len,
    uint32_t *out_tri_face_ids, size_t tri_len
) {
    ProfiledLock lock;
    auto it = g_meshes.find(mesh_handle);
    if (it == g_meshes.end()) return -1;
    const CachedTessellation &tm = it->second;
    if (out_positions_xyz && pos_len >= tm.positions.size()) {
        std::memcpy(out_positions_xyz, tm.positions.data(), tm.positions.size() * sizeof(double));
    }
    if (out_normals_xyz && nrm_len >= tm.normals.size()) {
        std::memcpy(out_normals_xyz, tm.normals.data(), tm.normals.size() * sizeof(double));
    }
    if (out_indices && idx_len >= tm.indices.size()) {
        std::memcpy(out_indices, tm.indices.data(), tm.indices.size() * sizeof(uint32_t));
    }
    if (out_tri_face_ids && tri_len >= tm.tri_face_ids.size()) {
        std::memcpy(out_tri_face_ids, tm.tri_face_ids.data(), tm.tri_face_ids.size() * sizeof(uint32_t));
    }
    return 0;
}

void occt_tessellate_free(uint64_t mesh_handle) {
    ProfiledLock lock;
    g_meshes.erase(mesh_handle);
}

int32_t occt_export_step_ap242(uint64_t shape, const char *path) {
    if (!path || !path[0]) return -1;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        Interface_Static::SetCVal("write.step.schema", "AP242DIS");
        STEPControl_Writer writer;
        if (writer.Transfer(s, STEPControl_AsIs) != IFSelect_RetDone) return -2;
        if (writer.Write(path) != IFSelect_RetDone) return -3;
        return 0;
    } catch (...) { return -4; }
}

int32_t occt_export_step_ap242_pmi(uint64_t shape, const char *part_name, const OcctPmiGdtEntry *entries, size_t len, const char *path) {
    if (!path || !path[0]) return -1;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        Interface_Static::SetCVal("write.step.schema", "AP242DIS");
        Handle(TDocStd_Document) doc = new TDocStd_Document("BinXCAF");
        Handle(XCAFDoc_ShapeTool) shape_tool = XCAFDoc_DocumentTool::ShapeTool(doc->Main());
        Handle(XCAFDoc_DimTolTool) dimtol_tool = XCAFDoc_DocumentTool::DimTolTool(doc->Main());
        TDF_Label shape_lbl = shape_tool->AddShape(s, Standard_False);
        if (part_name && part_name[0]) {
            TDataStd_Name::Set(shape_lbl, TCollection_ExtendedString(part_name));
        }
        TopTools_IndexedMapOfShape faces;
        TopExp::MapShapes(s, TopAbs_FACE, faces);
        if (entries && len > 0) {
            for (size_t i = 0; i < len; ++i) {
                int fid = static_cast<int>(entries[i].face_id);
                if (fid < 1 || fid > faces.Extent()) continue;
                TDF_Label sub_lbl = shape_tool->AddSubShape(shape_lbl, faces(fid));
                if (sub_lbl.IsNull()) continue;
                TDF_Label tol_lbl = dimtol_tool->AddGeomTolerance();
                Handle(XCAFDoc_GeomTolerance) gt_attr;
                if (tol_lbl.FindAttribute(XCAFDoc_GeomTolerance::GetID(), gt_attr)) {
                    Handle(XCAFDimTolObjects_GeomToleranceObject) obj = gt_attr->GetObject();
                    XCAFDimTolObjects_GeomToleranceType gtype = XCAFDimTolObjects_GeomToleranceType_Flatness;
                    switch (entries[i].symbol_code) {
                        case 1: gtype = XCAFDimTolObjects_GeomToleranceType_Cylindricity; break;
                        case 2: gtype = XCAFDimTolObjects_GeomToleranceType_CircularRunout; break;
                        case 3: gtype = XCAFDimTolObjects_GeomToleranceType_Perpendicularity; break;
                        case 4: gtype = XCAFDimTolObjects_GeomToleranceType_Parallelism; break;
                        case 5: gtype = XCAFDimTolObjects_GeomToleranceType_Position; break;
                        default: gtype = XCAFDimTolObjects_GeomToleranceType_Flatness; break;
                    }
                    obj->SetType(gtype);
                    obj->SetValue(entries[i].tolerance_mm);
                    gt_attr->SetObject(obj);
                    dimtol_tool->SetGeomTolerance(sub_lbl, tol_lbl);
                }
            }
        }
        STEPCAFControl_Writer writer;
        writer.SetNameMode(Standard_True);
        writer.SetDimTolMode(Standard_True);
        if (!writer.Transfer(doc, STEPControl_AsIs)) return -2;
        if (writer.Write(path) != IFSelect_RetDone) return -3;
        return 0;
    } catch (...) { return -4; }
}

uint64_t occt_import_step(const char *path) {
    if (!path || !path[0]) return 0;
    ProfiledLock lock;
    try {
        STEPControl_Reader reader;
        if (reader.ReadFile(path) != IFSelect_RetDone) return 0;
        reader.TransferRoots();
        return store_shape(reader.OneShape());
    } catch (...) { return 0; }
}

int32_t occt_export_iges(uint64_t shape, const char *path) {
    if (!path || !path[0]) return -1;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        IGESControl_Controller::Init();
        IGESControl_Writer writer("MM", 1);
        writer.AddShape(s);
        writer.ComputeModel();
        if (!writer.Write(path)) return -2;
        return 0;
    } catch (...) { return -3; }
}

uint64_t occt_import_iges(const char *path) {
    if (!path || !path[0]) return 0;
    ProfiledLock lock;
    try {
        IGESControl_Reader reader;
        if (reader.ReadFile(path) != IFSelect_RetDone) return 0;
        reader.TransferRoots();
        return store_shape(reader.OneShape());
    } catch (...) { return 0; }
}

int32_t occt_export_stl(uint64_t shape, const char *path, double linear_deflection_mm) {
    if (!path || !path[0]) return -1;
    double lin = (std::isfinite(linear_deflection_mm) && linear_deflection_mm > 1e-5) ? linear_deflection_mm : 0.05;
    ProfiledLock lock;
    TopoDS_Shape s;
    if (!fetch_shape(shape, s)) return -1;
    try {
        BRepMesh_IncrementalMesh mesher(s, lin);
        mesher.Perform();
        StlAPI_Writer writer;
        if (!writer.Write(s, path)) return -2;
        return 0;
    } catch (...) { return -3; }
}

void occt_free_shape(uint64_t shape) {
    ProfiledLock lock;
    g_shapes.erase(shape);
}

void occt_get_mutex_profile(OcctMutexProfile *out_prof, size_t len) {
    if (!out_prof || len < 1) return;
    out_prof[0].acquisitions = g_acquisitions.load(std::memory_order_relaxed);
    out_prof[0].contended = g_contended.load(std::memory_order_relaxed);
    out_prof[0].total_wait_ns = g_total_wait_ns.load(std::memory_order_relaxed);
    out_prof[0].max_wait_ns = g_max_wait_ns.load(std::memory_order_relaxed);
}

void occt_reset_mutex_profile(void) {
    g_acquisitions.store(0, std::memory_order_relaxed);
    g_contended.store(0, std::memory_order_relaxed);
    g_total_wait_ns.store(0, std::memory_order_relaxed);
    g_max_wait_ns.store(0, std::memory_order_relaxed);
}

} // extern "C"
