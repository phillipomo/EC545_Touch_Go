// See tagcore.h. Detection: AprilRobotics apriltag 3.4.5 (the library inside pupil-apriltags),
// with its hot loops in single precision (apriltag-esp32.patch).
#include "tagcore.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "apriltag.h"
#include "tag36h11.h"

#define RAD2DEG 57.29577951308232
// Only ids 0..9 are decoded. The full 587-tag lookup table would need ~18 MB of RAM.
#define NUM_IDS 10
// Tags with edges at least this long are searched at half resolution (corners are always
// refined at full resolution).
#define DECIMATE_FROM_PX 28

static apriltag_detector_t *s_td;
static apriltag_family_t *s_tf;
static int s_target;
static double s_size_mm, s_k[4], s_d[5];
static uint8_t *s_roi;
static size_t s_roi_cap;
static bool s_track;        // s_last is valid
static float s_last[8];     // last corners
static float s_vel[2];      // centre motion per frame, px

const char *tagcore_profile(int i, int *us) {
    if (!s_td || i < 0 || i >= zarray_size(s_td->tp->stamps)) return NULL;
    struct timeprofile_entry *e, *p = NULL;
    zarray_get_volatile(s_td->tp->stamps, i, &e);
    if (i) zarray_get_volatile(s_td->tp->stamps, i - 1, &p);
    *us = (int)(e->utime - (p ? p->utime : s_td->tp->utime));
    return e->name;
}

void tagcore_reset(void) { s_track = false; }

void tagcore_deinit(void) {
    if (s_td) apriltag_detector_destroy(s_td);
    if (s_tf) tag36h11_destroy(s_tf);
    free(s_roi);
    s_td = NULL; s_tf = NULL; s_roi = NULL; s_roi_cap = 0; s_track = false;
}

int tagcore_init(int target_id, float tag_size_mm, const float K[4], const float dist[5]) {
    if (target_id < 0 || target_id >= NUM_IDS || !(tag_size_mm > 0) || !(K[0] > 0) || !(K[1] > 0)) return -1;
    s_target = target_id;
    s_size_mm = tag_size_mm;
    for (int i = 0; i < 4; i++) s_k[i] = K[i];
    for (int i = 0; i < 5; i++) s_d[i] = dist ? dist[i] : 0;
    s_track = false;
    if (s_td) return 0;
    s_tf = tag36h11_create();
    if (!s_tf) return -2;
    s_tf->ncodes = NUM_IDS;
    s_td = apriltag_detector_create();
    apriltag_detector_add_family_bits(s_td, s_tf, 2);
    if (!s_tf->impl) { tagcore_deinit(); return -2; }
    s_td->nthreads = 1;
    s_td->refine_edges = true;
    s_td->decode_sharpening = 0.25;
    s_td->qtp.min_white_black_diff = 30;  // ignore faint texture: far fewer candidates
    return 0;
}

// ------------------------------------------------------------------ pose
static void undistort(double u, double v, double *xo, double *yo) {
    double x0 = (u - s_k[2]) / s_k[0], y0 = (v - s_k[3]) / s_k[1], x = x0, y = y0;
    for (int i = 0; i < 8; i++) {
        double r2 = x * x + y * y;
        double rad = 1 + r2 * (s_d[0] + r2 * (s_d[1] + r2 * s_d[4]));
        double dx = 2 * s_d[2] * x * y + s_d[3] * (r2 + 2 * x * x);
        double dy = s_d[2] * (r2 + 2 * y * y) + 2 * s_d[3] * x * y;
        x = (x0 - dx) / rad;
        y = (y0 - dy) / rad;
    }
    *xo = x; *yo = y;
}

// Translation that best fits plane points obj (z = 0) to normalized image points q, given R.
static bool solve_t(const double R[3][3], double obj[4][2], double q[4][2], double t[3]) {
    double a02 = 0, a12 = 0, a22 = 0, b0 = 0, b1 = 0, b2 = 0;
    for (int i = 0; i < 4; i++) {
        double X = R[0][0] * obj[i][0] + R[0][1] * obj[i][1];
        double Y = R[1][0] * obj[i][0] + R[1][1] * obj[i][1];
        double Z = R[2][0] * obj[i][0] + R[2][1] * obj[i][1];
        double ex = q[i][0] * Z - X, ey = q[i][1] * Z - Y;  // tx - qx tz = ex, ty - qy tz = ey
        a02 -= q[i][0]; a12 -= q[i][1];
        a22 += q[i][0] * q[i][0] + q[i][1] * q[i][1];
        b0 += ex; b1 += ey; b2 -= q[i][0] * ex + q[i][1] * ey;
    }
    // normal matrix [4 0 a02; 0 4 a12; a02 a12 a22]
    double den = a22 - (a02 * a02 + a12 * a12) / 4;
    if (den < 1e-12) return false;
    t[2] = (b2 - (a02 * b0 + a12 * b1) / 4) / den;
    t[0] = (b0 - a02 * t[2]) / 4;
    t[1] = (b1 - a12 * t[2]) / 4;
    return t[2] > 0;
}

static double reproj2(const double R[3][3], const double t[3], double obj[4][2], double q[4][2]) {
    double e = 0;
    for (int i = 0; i < 4; i++) {
        double X = R[0][0] * obj[i][0] + R[0][1] * obj[i][1] + t[0];
        double Y = R[1][0] * obj[i][0] + R[1][1] * obj[i][1] + t[1];
        double Z = R[2][0] * obj[i][0] + R[2][1] * obj[i][1] + t[2];
        if (Z <= 0) return 1e30;
        double dx = (X / Z - q[i][0]) * s_k[0], dy = (Y / Z - q[i][1]) * s_k[1];
        e += dx * dx + dy * dy;
    }
    return e / 4;
}

// IPPE (Collins & Bartoli 2014), the method behind OpenCV's SOLVEPNP_IPPE_SQUARE.
// Corner order: bottom-left, bottom-right, top-right, top-left. R, t: tag -> camera.
static bool solve_pose(const float c[8], double R[3][3], double t[3], double *err2) {
    double q[4][2], s = s_size_mm / 2;
    double obj[4][2] = {{-s, -s}, {s, -s}, {s, s}, {-s, s}};
    for (int i = 0; i < 4; i++) undistort(c[2 * i], c[2 * i + 1], &q[i][0], &q[i][1]);

    // unit square (u,v) -> quad (Heckbert), then u = (x/s + 1)/2
    double dx1 = q[1][0] - q[2][0], dx2 = q[3][0] - q[2][0], sx = q[0][0] - q[1][0] + q[2][0] - q[3][0];
    double dy1 = q[1][1] - q[2][1], dy2 = q[3][1] - q[2][1], sy = q[0][1] - q[1][1] + q[2][1] - q[3][1];
    double den = dx1 * dy2 - dx2 * dy1;
    if (fabs(den) < 1e-12) return false;
    double g = (sx * dy2 - dx2 * sy) / den, h = (dx1 * sy - sx * dy1) / den;
    double a = q[1][0] - q[0][0] + g * q[1][0], b = q[3][0] - q[0][0] + h * q[3][0], cc = q[0][0];
    double d = q[1][1] - q[0][1] + g * q[1][1], e = q[3][1] - q[0][1] + h * q[3][1], f = q[0][1];
    double k = 1 / (2 * s);
    double H[3][3] = {{a * k, b * k, cc + (a + b) / 2}, {d * k, e * k, f + (d + e) / 2},
                      {g * k, h * k, 1 + (g + h) / 2}};
    if (fabs(H[2][2]) < 1e-12) return false;
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) if (i != 2 || j != 2) H[i][j] /= H[2][2];
    double p = H[0][2], r = H[1][2];
    double J[2][2] = {{H[0][0] - H[2][0] * p, H[0][1] - H[2][1] * p},
                      {H[1][0] - H[2][0] * r, H[1][1] - H[2][1] * r}};

    // Rv rotates the z axis onto the line of sight (p, r, 1)
    double n = sqrt(p * p + r * r + 1), vx = p / n, vy = r / n, vz = 1 / n, w = 1 / (1 + vz);
    double V[3][3] = {{1 - vx * vx * w, -vx * vy * w, vx}, {-vx * vy * w, 1 - vy * vy * w, vy}, {-vx, -vy, vz}};
    double B[2][2] = {{V[0][0] - p * V[2][0], V[0][1] - p * V[2][1]}, {V[1][0] - r * V[2][0], V[1][1] - r * V[2][1]}};
    double bd = B[0][0] * B[1][1] - B[0][1] * B[1][0];
    if (fabs(bd) < 1e-12) return false;
    double A[2][2] = {{(B[1][1] * J[0][0] - B[0][1] * J[1][0]) / bd, (B[1][1] * J[0][1] - B[0][1] * J[1][1]) / bd},
                      {(-B[1][0] * J[0][0] + B[0][0] * J[1][0]) / bd, (-B[1][0] * J[0][1] + B[0][0] * J[1][1]) / bd}};
    double m00 = A[0][0] * A[0][0] + A[0][1] * A[0][1], m01 = A[0][0] * A[1][0] + A[0][1] * A[1][1];
    double m11 = A[1][0] * A[1][0] + A[1][1] * A[1][1];
    double gam = sqrt(0.5 * (m00 + m11 + sqrt((m00 - m11) * (m00 - m11) + 4 * m01 * m01)));
    if (gam < 1e-12) return false;
    double r00 = A[0][0] / gam, r01 = A[0][1] / gam, r10 = A[1][0] / gam, r11 = A[1][1] / gam;
    double b0 = sqrt(fmax(0, 1 - r00 * r00 - r10 * r10)), b1 = sqrt(fmax(0, 1 - r01 * r01 - r11 * r11));
    if (-r00 * r01 - r10 * r11 < 0) b1 = -b1;

    double best = 1e30;
    for (int sol = 0; sol < 2; sol++) {
        double sg = sol ? -1 : 1, c0[3] = {r00, r10, sg * b0}, c1[3] = {r01, r11, sg * b1};
        double M[3][3] = {{c0[0], c1[0], c0[1] * c1[2] - c0[2] * c1[1]},
                          {c0[1], c1[1], c0[2] * c1[0] - c0[0] * c1[2]},
                          {c0[2], c1[2], c0[0] * c1[1] - c0[1] * c1[0]}};
        double Rs[3][3], ts[3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++)
            Rs[i][j] = V[i][0] * M[0][j] + V[i][1] * M[1][j] + V[i][2] * M[2][j];
        if (!solve_t(Rs, obj, q, ts)) continue;
        // Both solutions can fit a small tag almost equally well. Then prefer the flatter one:
        // the tag lies on the floor and the drone stays near level. A clear difference in fit still wins.
        double er = reproj2(Rs, ts, obj, q);
        double tilt = RAD2DEG * acos(fmax(-1, fmin(1, -Rs[2][2])));
        double score = 4 * er / (0.15 * 0.15) + tilt * tilt / (10 * 10);
        if (er < 1e29 && score < best) { best = score; *err2 = er; memcpy(R, Rs, sizeof Rs); memcpy(t, ts, sizeof ts); }
    }
    return best < 1e29;
}

static bool fill_pose(tagcore_result_t *o) {
    double R[3][3], t[3], e2;
    if (!solve_pose(o->corners, R, t, &e2)) return false;
    // p = -R^T t; rows of R = camera axes (right, down, forward) in the tag frame
    o->x_mm = -(R[0][0] * t[0] + R[1][0] * t[1] + R[2][0] * t[2]);
    o->y_mm = -(R[0][1] * t[0] + R[1][1] * t[1] + R[2][1] * t[2]);
    o->z_mm = -(R[0][2] * t[0] + R[1][2] * t[1] + R[2][2] * t[2]);
    if (o->z_mm <= 0) return false;  // seen from behind: impossible
    o->yaw_deg = RAD2DEG * atan2(R[1][0], -R[1][1]);  // image up = -row 1
    // straight down (0,0,-1) in camera coordinates = -column 2 of R
    o->about_right_deg = RAD2DEG * atan2(R[1][2], -R[2][2]);
    o->about_up_deg = RAD2DEG * atan2(-R[0][2], -R[2][2]);
    for (int i = 0; i < 3; i++) o->t_mm[i] = t[i];
    o->err_px = sqrt(e2);
    return true;
}

// ------------------------------------------------------------------ detection
static float side_px(const float c[8]) {
    float s = 0;
    for (int i = 0; i < 4; i++) {
        int j = (i + 1) & 3;
        s += hypotf(c[2 * i] - c[2 * j], c[2 * i + 1] - c[2 * j + 1]);
    }
    return s / 4;
}

static bool search(const uint8_t *gray, int stride, int x0, int y0, int w, int h, int dec,
                   float expect_px, tagcore_result_t *o) {
    size_t need = (size_t)w * h;
    if (need > s_roi_cap) {
        free(s_roi);
        s_roi = malloc(need);
        s_roi_cap = s_roi ? need : 0;
        if (!s_roi) return false;
    }
    for (int y = 0; y < h; y++) memcpy(s_roi + (size_t)y * w, gray + (size_t)(y0 + y) * stride + x0, w);
    image_u8_t im = {.width = w, .height = h, .stride = w, .buf = s_roi};
    s_td->quad_decimate = dec;
    // Outline points a candidate needs. While tracking, the tag's size is known (a square with
    // edge s has at least ~4 s of them), which skips most floor texture.
    s_td->qtp.min_cluster_pixels = (int)fmaxf(24, 2.6f * expect_px / dec);
    o->decimate = dec;
    zarray_t *dets = apriltag_detector_detect(s_td, &im);
    o->ntags = zarray_size(dets);
    bool ok = false;
    for (int i = 0; i < zarray_size(dets); i++) {
        apriltag_detection_t *d;
        zarray_get(dets, i, &d);
        if (d->id != s_target || (ok && d->decision_margin <= o->margin)) continue;
        ok = true;
        o->tag_id = d->id;
        o->hamming = d->hamming;
        o->margin = d->decision_margin;
        for (int j = 0; j < 4; j++) {  // apriltag puts pixel centres at .5, OpenCV at integers
            o->corners[2 * j] = d->p[j][0] + x0 - 0.5f;
            o->corners[2 * j + 1] = d->p[j][1] + y0 - 0.5f;
        }
    }
    apriltag_detections_destroy(dets);
    return ok;
}

int tagcore_process(const uint8_t *gray, int w, int h, int stride, tagcore_result_t *o) {
    memset(o, 0, sizeof *o);
    if (!s_td || w < 16 || h < 16 || w * h >= 65535) return -1;  // union-find ids are 16 bit
    bool ok = false, had = s_track;
    if (s_track) {
        // Window = last tag, moved by its last motion, plus the white border and room to move.
        float x0 = 1e9f, y0 = 1e9f, x1 = -1e9f, y1 = -1e9f, s = side_px(s_last);
        for (int i = 0; i < 4; i++) {
            x0 = fminf(x0, s_last[2 * i]); x1 = fmaxf(x1, s_last[2 * i]);
            y0 = fminf(y0, s_last[2 * i + 1]); y1 = fmaxf(y1, s_last[2 * i + 1]);
        }
        float mar = 10 + s * 0.3f, mx = mar + fabsf(s_vel[0]) * 0.5f, my = mar + fabsf(s_vel[1]) * 0.5f;
        int ix0 = (int)fmaxf(0, x0 + s_vel[0] - mx), iy0 = (int)fmaxf(0, y0 + s_vel[1] - my);
        int ix1 = (int)fminf(w, x1 + s_vel[0] + mx + 1), iy1 = (int)fminf(h, y1 + s_vel[1] + my + 1);
        if (ix1 - ix0 >= 16 && iy1 - iy0 >= 16)
            ok = search(gray, stride, ix0, iy0, ix1 - ix0, iy1 - iy0, s >= DECIMATE_FROM_PX ? 2 : 1, s, o);
    }
    if (!ok) {
        o->mode = 1;
        s_track = false;
        ok = search(gray, stride, 0, 0, w, h, 2, 0, o);
    }
    if (!ok) return 0;
    o->side_px = side_px(o->corners);
    if (!fill_pose(o)) { s_track = false; return 0; }
    float v[2] = {0, 0};
    if (had) for (int i = 0; i < 4; i++) {
        v[0] += (o->corners[2 * i] - s_last[2 * i]) / 4;
        v[1] += (o->corners[2 * i + 1] - s_last[2 * i + 1]) / 4;
    }
    memcpy(s_vel, v, sizeof v);
    memcpy(s_last, o->corners, sizeof s_last);
    s_track = true;
    o->found = 1;
    return 0;
}
