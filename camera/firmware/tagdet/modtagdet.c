// MicroPython module "tagdet": AprilTag tracking on the ESP32-S3 camera board.
//
//   tagdet.init(size_mm, fx, fy, cx, cy, (k1, k2, p1, p2, k3), target_id)
//   tagdet.frame()             newest camera frame (the camera must be initialised, GRAYSCALE)
//   tagdet.process(buf, w, h)  any 8-bit gray buffer
//   tagdet.reset()             forget the track
//   tagdet.exposure()          exposure time / frame time
//   tagdet.profile()           [(stage, us), ...] of the last search
//
// frame()/process() return None if no frame arrived, else a tuple:
//   (found, tag_id, quality, ntags, x_mm, y_mm, z_mm, yaw_deg, about_right_deg, about_up_deg,
//    capture_ms, proc_us, mode, side_px, corners(8), t_mm(3))
// capture_ms is on the time.ticks_ms() clock (start of the frame), for age_ms.
#include <string.h>

#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "py/mphal.h"
#include "py/runtime.h"
#include "py/smallint.h"
#include "tagcore.h"

#define KEEP_INTERNAL (24 * 1024)  // leave at least this much internal RAM to the system

void *at_malloc(size_t n) {
    void *p = NULL;
    if (n < 1024 || heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT) > n + KEEP_INTERNAL)
        p = heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    return p ? p : heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

void *at_calloc(size_t n, size_t s) {
    void *p = at_malloc(n * s);
    if (p) memset(p, 0, n * s);
    return p;
}

void *at_realloc(void *p, size_t n) {
    void *q = NULL;
    if (n < 4096) q = heap_caps_realloc(p, n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    return q ? q : heap_caps_realloc(p, n, MALLOC_CAP_8BIT);
}
void at_free(void *p) { heap_caps_free(p); }

static mp_obj_t tagdet_init(size_t n, const mp_obj_t *a) {
    float K[4], d[5] = {0};
    for (int i = 0; i < 4; i++) K[i] = mp_obj_get_float(a[1 + i]);
    if (n > 5 && a[5] != mp_const_none) {
        mp_obj_t *it;
        mp_obj_get_array_fixed_n(a[5], 5, &it);
        for (int i = 0; i < 5; i++) d[i] = mp_obj_get_float(it[i]);
    }
    int r = tagcore_init(n > 6 ? mp_obj_get_int(a[6]) : 0, mp_obj_get_float(a[0]), K, d);
    if (r == -1) mp_raise_ValueError(MP_ERROR_TEXT("bad tag id (0-9), size or fx/fy"));
    if (r) mp_raise_msg(&mp_type_MemoryError, MP_ERROR_TEXT("tagdet"));
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_VAR_BETWEEN(tagdet_init_obj, 5, 7, tagdet_init);

static mp_obj_t result_tuple(const tagcore_result_t *r, int64_t capture_us, int64_t proc_us) {
    mp_obj_t c[8];
    for (int i = 0; i < 8; i++) c[i] = mp_obj_new_float(r->corners[i]);
    mp_obj_t tc[3];
    for (int i = 0; i < 3; i++) tc[i] = mp_obj_new_float(r->t_mm[i]);
    mp_obj_t t[16] = {
        mp_obj_new_bool(r->found), mp_obj_new_int(r->tag_id), mp_obj_new_int((int)r->margin),
        mp_obj_new_int(r->ntags), mp_obj_new_float(r->x_mm), mp_obj_new_float(r->y_mm),
        mp_obj_new_float(r->z_mm), mp_obj_new_float(r->yaw_deg), mp_obj_new_float(r->about_right_deg),
        mp_obj_new_float(r->about_up_deg),
        MP_OBJ_NEW_SMALL_INT((capture_us / 1000) & (MICROPY_PY_TIME_TICKS_PERIOD - 1)),
        mp_obj_new_int((int)proc_us), mp_obj_new_int(r->mode), mp_obj_new_float(r->side_px),
        mp_obj_new_tuple(8, c), mp_obj_new_tuple(3, tc)};
    return mp_obj_new_tuple(16, t);
}

static mp_obj_t tagdet_process(mp_obj_t buf, mp_obj_t w_in, mp_obj_t h_in) {
    mp_buffer_info_t b;
    mp_get_buffer_raise(buf, &b, MP_BUFFER_READ);
    int w = mp_obj_get_int(w_in), h = mp_obj_get_int(h_in);
    if (w < 16 || h < 16 || (size_t)w * h > b.len) mp_raise_ValueError(MP_ERROR_TEXT("size"));
    tagcore_result_t r;
    int64_t t0 = esp_timer_get_time();
    if (tagcore_process(b.buf, w, h, w, &r)) mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("call init first"));
    return result_tuple(&r, t0, esp_timer_get_time() - t0);
}
static MP_DEFINE_CONST_FUN_OBJ_3(tagdet_process_obj, tagdet_process);

static mp_obj_t tagdet_frame(void) {
    MP_THREAD_GIL_EXIT();
    camera_fb_t *fb = esp_camera_fb_get();
    MP_THREAD_GIL_ENTER();
    if (!fb) return mp_const_none;
    tagcore_result_t r;
    int64_t t0 = esp_timer_get_time();
    int64_t cap = (int64_t)fb->timestamp.tv_sec * 1000000 + fb->timestamp.tv_usec;
    int bad = fb->format != PIXFORMAT_GRAYSCALE ? -2 : tagcore_process(fb->buf, fb->width, fb->height, fb->width, &r);
    esp_camera_fb_return(fb);
    if (bad == -2) mp_raise_ValueError(MP_ERROR_TEXT("camera must be GRAYSCALE"));
    if (bad) mp_raise_msg(&mp_type_RuntimeError, MP_ERROR_TEXT("call init first"));
    return result_tuple(&r, cap, esp_timer_get_time() - t0);
}
static MP_DEFINE_CONST_FUN_OBJ_0(tagdet_frame_obj, tagdet_frame);

static mp_obj_t tagdet_reset(void) {
    tagcore_reset();
    return mp_const_none;
}
static MP_DEFINE_CONST_FUN_OBJ_0(tagdet_reset_obj, tagdet_reset);

static mp_obj_t tagdet_profile(void) {
    mp_obj_t l = mp_obj_new_list(0, NULL);
    const char *name;
    for (int i = 0, us; (name = tagcore_profile(i, &us)); i++) {
        mp_obj_t t[2] = {mp_obj_new_str_from_cstr(name), mp_obj_new_int(us)};
        mp_obj_list_append(l, mp_obj_new_tuple(2, t));
    }
    return l;
}
static MP_DEFINE_CONST_FUN_OBJ_0(tagdet_profile_obj, tagdet_profile);

// Exposure time as a fraction of the frame time (OV3660 registers). A few ms of I2C: call ~1/s.
static mp_obj_t tagdet_exposure(void) {
    sensor_t *s = esp_camera_sensor_get();
    if (!s || !s->get_reg || s->id.PID != OV3660_PID) return mp_const_none;
    int a = s->get_reg(s, 0x3500, 0x0f), b = s->get_reg(s, 0x3501, 0xff), c = s->get_reg(s, 0x3502, 0xff);
    int vh = s->get_reg(s, 0x380e, 0xff), vl = s->get_reg(s, 0x380f, 0xff);
    if (a < 0 || b < 0 || c < 0 || vh < 0 || vl < 0 || !(vh | vl)) return mp_const_none;
    return mp_obj_new_float((float)(a << 12 | b << 4 | c >> 4) / (vh << 8 | vl));
}
static MP_DEFINE_CONST_FUN_OBJ_0(tagdet_exposure_obj, tagdet_exposure);

static const mp_rom_map_elem_t tagdet_globals_table[] = {
    {MP_ROM_QSTR(MP_QSTR___name__), MP_ROM_QSTR(MP_QSTR_tagdet)},
    {MP_ROM_QSTR(MP_QSTR_init), MP_ROM_PTR(&tagdet_init_obj)},
    {MP_ROM_QSTR(MP_QSTR_process), MP_ROM_PTR(&tagdet_process_obj)},
    {MP_ROM_QSTR(MP_QSTR_frame), MP_ROM_PTR(&tagdet_frame_obj)},
    {MP_ROM_QSTR(MP_QSTR_profile), MP_ROM_PTR(&tagdet_profile_obj)},
    {MP_ROM_QSTR(MP_QSTR_exposure), MP_ROM_PTR(&tagdet_exposure_obj)},
    {MP_ROM_QSTR(MP_QSTR_reset), MP_ROM_PTR(&tagdet_reset_obj)},
};
static MP_DEFINE_CONST_DICT(tagdet_globals, tagdet_globals_table);
const mp_obj_module_t tagdet_module = {.base = {&mp_type_module}, .globals = (mp_obj_dict_t *)&tagdet_globals};
MP_REGISTER_MODULE(MP_QSTR_tagdet, tagdet_module);
