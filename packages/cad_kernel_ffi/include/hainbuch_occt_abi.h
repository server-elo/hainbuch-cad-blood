#ifndef HAINBUCH_OCCT_ABI_H
#define HAINBUCH_OCCT_ABI_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { double x; double y; double z; } OcctVec3;

typedef struct {
    double ox, oy, oz;
    double ux, uy, uz;
    double vx, vy, vz;
    double nx, ny, nz;
} OcctPlaneFrame;

typedef struct {
    double volume_mm3, surface_area_mm2;
    double com_x, com_y, com_z;
    double bbox_min_x, bbox_min_y, bbox_min_z;
    double bbox_max_x, bbox_max_y, bbox_max_z;
    uint32_t num_faces, num_edges, num_solids;
} OcctMassProps;

typedef struct {
    double ixx_mm5, iyy_mm5, izz_mm5;
    double ixy_mm5, ixz_mm5, iyz_mm5;
    double i1_mm5, i2_mm5, i3_mm5;
    double p1_x, p1_y, p1_z;
    double p2_x, p2_y, p2_z;
    double p3_x, p3_y, p3_z;
    uint8_t valid;
} OcctInertiaProps;

typedef struct {
    double closest_x, closest_y, closest_z;
    double normal_x, normal_y, normal_z;
    double signed_distance_mm, projection_residual_mm;
    uint32_t face_id;
    uint8_t projection_status, globally_certified, valid;
} OcctBrepProjection;

typedef struct {
    uint8_t used_boolean, healing_applied;
    uint32_t stage_used, healing_ambiguous_faces, healing_unmatched_faces;
    double fuzzy_used_mm, max_allowed_fuzzy_mm, min_edge_length_mm;
    double model_scale_mm, max_existing_tol_mm, min_gap_guard_mm;
} OcctBooleanRecovery;

typedef struct {
    uint32_t before_faces, after_faces, before_edges, after_edges;
    uint8_t was_valid_before, is_valid_after;
    double volume_before, volume_after;
} OcctDeepHeal;

typedef struct {
    uint64_t acquisitions, contended, total_wait_ns, max_wait_ns;
} OcctMutexProfile;

typedef struct {
    uint32_t face_id;
    uint8_t surface_kind; // 0=Plane,1=Cylinder,2=Cone,3=Sphere,4=Torus,5=BSpline,6=Other
    uint8_t is_planar;
    uint8_t is_cylindrical;
    uint8_t is_internal;
    double radius_mm;
    double area_mm2;
    double cx, cy, cz;
    double nx, ny, nz;
    double min_x, min_y, min_z;
    double max_x, max_y, max_z;
} OcctFaceInfo;

typedef struct {
    uint32_t edge_id;
    uint8_t curve_kind; // 0=Line,1=Circle,2=Ellipse,3=BSpline,4=Other
    uint32_t adj_face_a;
    uint32_t adj_face_b;
    double length_mm;
    double radius_mm;
    double p0_x, p0_y, p0_z;
    double p1_x, p1_y, p1_z;
    double mid_x, mid_y, mid_z;
} OcctEdgeInfo;

typedef struct {
    uint64_t mesh_handle;
    uint64_t num_vertices;
    uint64_t num_indices;
    uint64_t num_triangles;
    uint32_t num_faces;
    uint32_t num_edges;
    uint8_t watertight;
} OcctTessellationMeta;

typedef struct {
    uint32_t old_face_id;
    uint32_t new_face_id;
    uint8_t status; // 0=Unchanged,1=Modified,2=Generated,3=Deleted
} OcctFaceHistoryEntry;

typedef struct {
    uint32_t face_id;
    uint8_t symbol_code; // 0=Flatness,1=Cylindricity,2=Runout,3=Perpendicularity,4=Parallelism,5=Position
    uint8_t datum_letter; // ASCII e.g. 'A' or 0 for none
    double tolerance_mm;
} OcctPmiGdtEntry;

/* Core Solid Primitives & Sketch Extrusion/Revolution (1..5) */
uint64_t occt_make_box(double dx, double dy, double dz, double ox, double oy, double oz);
uint64_t occt_make_cylinder(double radius, double height, double ox, double oy, double oz, double ax, double ay, double az);
uint64_t occt_extrude_polygon(const OcctPlaneFrame *frame, size_t frame_len, const double *pts_xy, size_t pts_len, double depth, uint8_t symmetric);
uint64_t occt_extrude_circle(const OcctPlaneFrame *frame, size_t frame_len, double cx, double cy, double radius, double depth, uint8_t symmetric);
uint64_t occt_revolve_polygon(const OcctPlaneFrame *frame, size_t frame_len, const double *pts_xy, size_t pts_len, double angle_deg);

/* Booleans & Progressive Recovery + ShapeHistory (6..9) */
uint64_t occt_fuse(uint64_t a, uint64_t b);
uint64_t occt_cut(uint64_t base, uint64_t tool);
uint64_t occt_intersect(uint64_t a, uint64_t b);
uint64_t occt_boolean_with_recovery(
    uint8_t op_code, /* 0=Fuse, 1=Cut, 2=Common */
    uint64_t a,
    uint64_t b,
    double max_allowed_fuzzy_mm,
    OcctBooleanRecovery *out_recovery,
    size_t rec_len,
    OcctFaceHistoryEntry *out_hist,
    size_t hist_cap,
    uint32_t *out_hist_count,
    size_t cnt_len
);

/* Dress-up, Loft, Sweep, Draft, Mirror, Transform, Sewing, Healing (10..21) */
uint64_t occt_fillet(uint64_t shape, const uint32_t *edge_ids, size_t len, double radius_mm);
uint64_t occt_fillet_variable(uint64_t shape, uint32_t edge_id, double r_start_mm, double r_end_mm);
uint64_t occt_chamfer(uint64_t shape, const uint32_t *edge_ids, size_t len, double distance_mm);
uint64_t occt_chamfer_asymmetric(uint64_t shape, const uint32_t *edge_ids, size_t len, double dist1_mm, double dist2_mm);
uint64_t occt_shell(uint64_t shape, const uint32_t *remove_face_ids, size_t len, double thickness_mm);
uint64_t occt_shell_multi_thickness(
    uint64_t shape,
    const uint32_t *remove_face_ids, size_t rem_len,
    double default_thickness_mm,
    const uint32_t *override_face_ids, const double *override_thicknesses, size_t ov_len
);
uint64_t occt_loft_circles(const OcctPlaneFrame *frame, size_t frame_len, double bottom_dia, double mid_dia, double top_dia, double height, uint8_t ruled);
uint64_t occt_sweep_pipe(const double *spine_xyz, size_t coords_len, double outer_radius, double inner_radius);
uint64_t occt_draft_faces(uint64_t shape, const OcctPlaneFrame *neutral_frame, size_t frame_len, double angle_deg, const uint32_t *face_ids, size_t len);
uint64_t occt_mirror(uint64_t shape, const OcctPlaneFrame *plane_frame, size_t frame_len, uint8_t fuse_with_original);
uint64_t occt_transform_translate_rotate(uint64_t shape, double tx, double ty, double tz, double rx_deg, double ry_deg, double rz_deg);
uint64_t occt_sew_faces(uint64_t shape, double tolerance_mm);
uint64_t occt_deep_heal(uint64_t shape, OcctDeepHeal *out_report, size_t len);

/* Exact B-Rep Mass, Inertia, Projection, Classification, Topology & Tessellation (22..33) */
int32_t occt_mass_properties(uint64_t shape, OcctMassProps *out_props, size_t len);
int32_t occt_inertia_tensor(uint64_t shape, OcctInertiaProps *out_inertia, size_t len);
int32_t occt_project_point_brep(uint64_t shape, double px, double py, double pz, OcctBrepProjection *out_proj, size_t len);
int32_t occt_classify_points_in_solid(uint64_t shape, const double *pts_xyz, size_t coords_len, double tolerance_mm, uint8_t *out_states, size_t states_len);
double occt_get_min_edge_length(uint64_t shape);
uint8_t occt_validate_shape(uint64_t shape);
int32_t occt_inspect_faces(uint64_t shape, OcctFaceInfo *out_faces, size_t cap);
int32_t occt_inspect_edges(uint64_t shape, OcctEdgeInfo *out_edges, size_t cap);
int32_t occt_tessellate_prepare(uint64_t shape, double linear_deflection_mm, double angular_deflection_rad, OcctTessellationMeta *out_meta, size_t len);
int32_t occt_tessellate_copy_mesh(
    uint64_t mesh_handle,
    double *out_positions_xyz, size_t pos_len,
    double *out_normals_xyz, size_t nrm_len,
    uint32_t *out_indices, size_t idx_len,
    uint32_t *out_tri_face_ids, size_t tri_len
);
void occt_tessellate_free(uint64_t mesh_handle);

/* Industrial Multi-Format Exporters & Importers: STEP AP242 (+XCAF PMI), IGES, STL (34..39) */
int32_t occt_export_step_ap242(uint64_t shape, const char *path);
int32_t occt_export_step_ap242_pmi(uint64_t shape, const char *part_name, const OcctPmiGdtEntry *entries, size_t len, const char *path);
uint64_t occt_import_step(const char *path);
int32_t occt_export_iges(uint64_t shape, const char *path);
uint64_t occt_import_iges(const char *path);
int32_t occt_export_stl(uint64_t shape, const char *path, double linear_deflection_mm);

/* Handle & Mutex Lifecycle (40..42) */
void occt_free_shape(uint64_t shape);
void occt_get_mutex_profile(OcctMutexProfile *out_prof, size_t len);
void occt_reset_mutex_profile(void);

#ifdef __cplusplus
}
#endif
#endif /* HAINBUCH_OCCT_ABI_H */
