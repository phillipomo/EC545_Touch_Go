// tagcore: AprilTag tracking + camera pose for the downward drone camera.
// Plain C (no MicroPython, no ESP-IDF), so the same code is tested on the PC.
#pragma once
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    int32_t found;       // 1 = target tag seen and pose solved
    int32_t tag_id;
    int32_t hamming;     // corrected bits
    int32_t ntags;       // tags decoded in the searched area
    int32_t mode;        // 0 = tracking window, 1 = full-frame search
    int32_t decimate;    // of the last search
    float margin;        // decision margin
    float side_px;       // mean edge length in the image
    float corners[8];    // x,y * (bottom-left, bottom-right, top-right, top-left of the tag),
                         // OpenCV pixel convention (pixel centres at integers)
    float x_mm, y_mm, z_mm;  // camera position in the tag frame (X right, Y top, Z up)
    float yaw_deg;       // tag +Y -> image up, CCW from above positive
    float about_right_deg;   // tilt about the image-right axis: + = nose (image top) down
    float about_up_deg;      // tilt about the image-up axis:    + = right side down
    float t_mm[3];       // tag centre in camera coordinates (x right, y down, z forward)
    float err_px;        // rms reprojection error of the chosen pose
} tagcore_result_t;

// Returns 0 on success. Can be called again to change settings.
int tagcore_init(int target_id, float tag_size_mm, const float K[4] /* fx fy cx cy */,
                 const float dist[5] /* k1 k2 p1 p2 k3 */);
void tagcore_deinit(void);
void tagcore_reset(void);  // forget the track, search the full frame next
// Stage i of the last search: name and microseconds since the previous stage. NULL at the end.
const char *tagcore_profile(int i, int *us);
int tagcore_process(const uint8_t *gray, int w, int h, int stride, tagcore_result_t *out);

#ifdef __cplusplus
}
#endif
