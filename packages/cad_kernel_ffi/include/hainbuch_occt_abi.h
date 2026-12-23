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

uint64_t occt_make_box(double dx, double dy, double dz, double ox, double oy, double oz);
uint64_t occt_make_cylinder(double radius, double height, double ox, double oy, double oz, double ax, double ay, double az);
uint64_t occt_extrude_polygon(OcctPlaneFrame frame, const double *pts_xy, size_t pts_len, double depth, uint8_t symmetric);
uint64_t occt_extrude_circle(OcctPlaneFrame frame, double cx, double cy, double radius, double depth, uint8_t symmetric);
uint64_t occt_revolve_polygon(OcctPlaneFrame frame, const double *pts_xy, size_t pts_len, double angle_deg);
uint64_t occt_fuse(uint64_t a, uint64_t b);
uint64_t occt_cut(uint64_t base, uint64_t tool);
uint64_t occt_intersect(uint64_t a, uint64_t b);
uint64_t occt_fillet(uint64_t shape, const uint32_t *edge_ids, size_t len, double radius_mm);
uint64_t occt_chamfer(uint64_t shape, const uint32_t *edge_ids, size_t len, double distance_mm);
uint64_t occt_shell(uint64_t shape, const uint32_t *remove_face_ids, size_t len, double thickness_mm);
uint64_t occt_deep_heal(uint64_t shape, OcctDeepHeal *out_report, size_t len);
int32_t occt_mass_properties(uint64_t shape, OcctMassProps *out_props, size_t len);
int32_t occt_inertia_tensor(uint64_t shape, OcctInertiaProps *out_inertia, size_t len);
int32_t occt_project_point_brep(uint64_t shape, OcctVec3 pt, OcctBrepProjection *out_proj, size_t len);
int32_t occt_export_step_ap242(uint64_t shape, const char *path);
uint64_t occt_import_step(const char *path);
void occt_free_shape(uint64_t shape);
void occt_get_mutex_profile(OcctMutexProfile *out_prof, size_t len);
void occt_reset_mutex_profile(void);

#ifdef __cplusplus
}
#endif
#endif /* HAINBUCH_OCCT_ABI_H */
