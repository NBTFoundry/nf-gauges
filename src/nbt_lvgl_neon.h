// SPDX-License-Identifier: MPL-2.0
/* LVGL's NEON blending for the car (lv_conf.h, LV_DRAW_SW_NEON_CUSTOM_INCLUDE),
 * made to leave XRGB8888 pixels opaque, as NBT Manager's menu does
 * (manager config/lvgl/nbt_lvgl_neon.h). Its mixing rebuilds each pixel from
 * red, green and blue alone and leaves 0 in the fourth byte, where the scalar
 * code keeps 0xFF: the frame would differ from the desktop's, and anything
 * that reads that byte as transparency shows through. Each blender but the
 * plain fill, which writes 0xFF itself, is followed by setting that byte over
 * the area it drew; only the blenders LVGL itself enables on 32-bit ARM (not
 * L8, arm64 only, nor ARGB8888, which it leaves off). LVGL includes this
 * before its own NEON macros, which give way to these. */
#ifndef NBT_LVGL_NEON_H
#define NBT_LVGL_NEON_H

#include <arm_neon.h>
#include <stdint.h>

/* `result` of a blender that drew `w` x `h` pixels of `size` bytes at `buf`
 * (rows `stride` bytes apart): the fourth byte of each set to 0xFF. */
static inline lv_result_t nbt_lvgl_opaque(lv_result_t result, void* buf, int32_t w, int32_t h,
                                          int32_t stride, uint32_t size) {
  if (result != LV_RESULT_OK || size != 4 || !buf) {
    return result;
  }
  const uint32x4_t alpha = vdupq_n_u32(0xFF000000u);
  uint8_t* row = (uint8_t*)buf;
  for (int32_t y = 0; y < h; y++, row += stride) {
    uint32_t* px = (uint32_t*)row;  // 4-byte aligned rows: 32-bit elements only
    int32_t x = 0;
    for (; x < w - 3; x += 4) {
      vst1q_u32(&px[x], vorrq_u32(vld1q_u32(&px[x]), alpha));
    }
    for (; x < w; x++) {
      px[x] |= 0xFF000000u;
    }
  }
  return result;
}

#define NBT_LVGL_OPAQUE(dsc, size, call) \
  nbt_lvgl_opaque((call), (dsc)->dest_buf, (dsc)->dest_w, (dsc)->dest_h, (dsc)->dest_stride, (size))

#define LV_DRAW_SW_COLOR_BLEND_TO_RGB888_WITH_OPA(dsc, px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_color_to_rgb888_with_opa(dsc, px))
#define LV_DRAW_SW_COLOR_BLEND_TO_RGB888_WITH_MASK(dsc, px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_color_to_rgb888_with_mask(dsc, px))
#define LV_DRAW_SW_COLOR_BLEND_TO_RGB888_MIX_MASK_OPA(dsc, px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_color_to_rgb888_with_opa_mask(dsc, px))
#define LV_DRAW_SW_RGB565_BLEND_NORMAL_TO_RGB888(dsc, px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_rgb565_to_rgb888(dsc, px))
#define LV_DRAW_SW_RGB565_BLEND_NORMAL_TO_RGB888_WITH_OPA(dsc, px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_rgb565_to_rgb888_with_opa(dsc, px))
#define LV_DRAW_SW_RGB565_BLEND_NORMAL_TO_RGB888_WITH_MASK(dsc, px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_rgb565_to_rgb888_with_mask(dsc, px))
#define LV_DRAW_SW_RGB565_BLEND_NORMAL_TO_RGB888_MIX_MASK_OPA(dsc, px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_rgb565_to_rgb888_with_opa_mask(dsc, px))
#define LV_DRAW_SW_RGB888_BLEND_NORMAL_TO_RGB888(dsc, px, src_px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_rgb888_to_rgb888(dsc, px, src_px))
#define LV_DRAW_SW_RGB888_BLEND_NORMAL_TO_RGB888_WITH_OPA(dsc, px, src_px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_rgb888_to_rgb888_with_opa(dsc, px, src_px))
#define LV_DRAW_SW_RGB888_BLEND_NORMAL_TO_RGB888_WITH_MASK(dsc, px, src_px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_rgb888_to_rgb888_with_mask(dsc, px, src_px))
#define LV_DRAW_SW_RGB888_BLEND_NORMAL_TO_RGB888_MIX_MASK_OPA(dsc, px, src_px) \
  NBT_LVGL_OPAQUE(dsc, px, lv_draw_sw_blend_neon_rgb888_to_rgb888_with_opa_mask(dsc, px, src_px))

#endif
