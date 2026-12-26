/*
 * Emulated ATI Radeon R100 (ati-vga,model=r100): RetroBoot 2.0.1
 * (432a43d4ba8502a7afeaa5dd25ecf959c23aed1c) as imported by amcchord/ClassicMac
 * (bcee0a7d400312d3f37fb82d5abf19452416f3bb, ati/), rebased by hand from
 * QEMU 11.0.2 onto QEMU 10.0 (UTM).  GPL-2.0-or-later.  See
 * ATI-R100-PROVENANCE.md in this directory.
 */
/*
 * QEMU ATI SVGA emulation
 *
 * Copyright (c) 2019 BALATON Zoltan
 *
 * This work is licensed under the GNU GPL license version 2 or later.
 */

/*
 * WARNING:
 * This is very incomplete and only enough for Linux console and some
 * unaccelerated X output at the moment.
 * Currently it's little more than a frame buffer with minimal functions,
 * other more advanced features of the hardware are yet to be implemented.
 * We only aim for Rage 128 Pro (and some RV100) and 2D only at first,
 * No 3D at all yet (maybe after 2D works, but feel free to improve it)
 */

#include "qemu/osdep.h"
#include "system/system.h"
#include "hw/nvram/fw_cfg.h"
#include "ati_int.h"
#include "ati_regs.h"
#include "vga-access.h"
#include "hw/core/qdev-properties.h"
#include "vga_regs.h"
#include "qemu/bswap.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qemu/error-report.h"
#include "qapi/error.h"
#include "ui/console.h"
#include "trace.h"

#define ATI_DEBUG_HW_CURSOR 0

#ifdef CONFIG_PIXMAN
#define DEFAULT_X_PIXMAN 3
#else
#define DEFAULT_X_PIXMAN 0
#endif

static const struct {
    const char *name;
    uint16_t dev_id;
} ati_model_aliases[] = {
    { "rage128p", PCI_DEVICE_ID_ATI_RAGE128_PF },
    { "rv100", PCI_DEVICE_ID_ATI_RADEON_QY },
    { "r100", PCI_DEVICE_ID_ATI_RADEON_QD },
};

enum { VGA_MODE, EXT_MODE };

static void ati_vga_set_offset(VGACommonState *vga, uint32_t offs)
{
    int bypp = DIV_ROUND_UP(vga->vbe_regs[VBE_DISPI_INDEX_BPP], BITS_PER_BYTE);

    if (!bypp ||
        vga->vbe_regs[VBE_DISPI_INDEX_YRES] *
        vga->vbe_regs[VBE_DISPI_INDEX_VIRT_WIDTH] * bypp + offs >
        vga->vbe_size) {
        return;
    }
    vga->vbe_start_addr = offs / 4;
}

#ifndef SURFACE_CNTL
#define SURFACE_CNTL            0x0b00
#endif
/* SURFACE_CNTL non-surface aperture swap bits: aperture 0 and 1 */
#define ATI_SURF_AP_SWAP_MASK   0x00f00000

/*
 * RetroBoot: everything the scanout format depends on.  The guest programs
 * these registers in any order, and some (CNFG_CNTL, SURFACE_CNTL, the
 * display size while the CRTC is off) used to be missed, leaving the old
 * mode's format in use; the display update compares this and re-applies.
 */
static uint64_t ati_mode_signature(ATIVGAState *s)
{
    uint64_t sig;

    sig = s->regs.crtc_gen_cntl & (CRTC2_EXT_DISP_EN | CRTC2_EN |
                                   CRTC_PIX_WIDTH_MASK);
    sig = sig * 0x100000001b3ULL + (s->regs.crtc_h_total_disp >> 16);
    sig = sig * 0x100000001b3ULL + (s->regs.crtc_v_total_disp >> 16);
    sig = sig * 0x100000001b3ULL + (s->regs.crtc_pitch & 0x7ff);
    sig = sig * 0x100000001b3ULL + (s->regs.config_cntl &
                                    (APER_0_ENDIAN | APER_1_ENDIAN));
    sig = sig * 0x100000001b3ULL + (s->regfile[SURFACE_CNTL / 4] &
                                    ATI_SURF_AP_SWAP_MASK);
    return sig;
}

static void ati_vga_switch_mode(ATIVGAState *s)
{
    s->mode_sig = ati_mode_signature(s);
    s->flip_pending = false;     /* RetroBoot: a new mode shows its own start */
    DPRINTF("%d -> %d\n",
            s->mode, !!(s->regs.crtc_gen_cntl & CRTC2_EXT_DISP_EN));
    if (s->regs.crtc_gen_cntl & CRTC2_EXT_DISP_EN) {
        /* Extended mode enabled */
        s->mode = EXT_MODE;
        if (s->regs.crtc_gen_cntl & CRTC2_EN) {
            /* CRT controller enabled, use CRTC values */
            /* FIXME Should these be the same as VGA CRTC regs? */
            uint32_t offs = s->regs.crtc_offset & 0x07ffffff;
            int stride = (s->regs.crtc_pitch & 0x7ff) * 8;
            int bpp = 0;
            int h, v;

            if (s->regs.crtc_h_total_disp == 0) {
                s->regs.crtc_h_total_disp = ((640 / 8) - 1) << 16;
            }
            if (s->regs.crtc_v_total_disp == 0) {
                s->regs.crtc_v_total_disp = (480 - 1) << 16;
            }
            h = ((s->regs.crtc_h_total_disp >> 16) + 1) * 8;
            v = (s->regs.crtc_v_total_disp >> 16) + 1;
            switch (s->regs.crtc_gen_cntl & CRTC_PIX_WIDTH_MASK) {
            case CRTC_PIX_WIDTH_4BPP:
                bpp = 4;
                break;
            case CRTC_PIX_WIDTH_8BPP:
                bpp = 8;
                break;
            case CRTC_PIX_WIDTH_15BPP:
                bpp = 15;
                break;
            case CRTC_PIX_WIDTH_16BPP:
                bpp = 16;
                break;
            case CRTC_PIX_WIDTH_24BPP:
                bpp = 24;
                break;
            case CRTC_PIX_WIDTH_32BPP:
                bpp = 32;
                break;
            default:
                qemu_log_mask(LOG_UNIMP, "Unsupported bpp value\n");
                return;
            }
            DPRINTF("Switching to %dx%d %d %d @ %x\n", h, v, stride, bpp, offs);
            s->vga.big_endian_fb =
                (s->regs.config_cntl & (APER_0_ENDIAN | APER_1_ENDIAN)) ||
                (s->regfile[SURFACE_CNTL / 4] & ATI_SURF_AP_SWAP_MASK);
            if (bpp <= 8) {
                s->lut_loaded = false;
            }
            if (s->scan_bpp != bpp || s->scan_stride != stride ||
                s->scan_w != h || s->scan_h != v) {
                /* in-flight/tracked 3D targets belong to the old mode */
                s->scan_bpp = bpp;
                s->scan_stride = stride;
                s->scan_w = h;
                s->scan_h = v;
                if (ati_is_radeon(s)) {
                    ati_3d_mode_changed(s);
                }
            }
            trace_ati_scanout_mode(h, v, bpp, stride, offs,
                                   s->vga.big_endian_fb,
                                   s->regs.crtc_gen_cntl, s->regs.crtc_pitch,
                                   s->regs.config_cntl,
                                   s->regfile[SURFACE_CNTL / 4]);
            vbe_ioport_write_index(&s->vga, 0, VBE_DISPI_INDEX_ENABLE);
            vbe_ioport_write_data(&s->vga, 0, VBE_DISPI_DISABLED);
            /* reset VBE regs then set up mode */
            s->vga.vbe_regs[VBE_DISPI_INDEX_XRES] = h;
            s->vga.vbe_regs[VBE_DISPI_INDEX_YRES] = v;
            s->vga.vbe_regs[VBE_DISPI_INDEX_BPP] = bpp;
            /* enable mode via ioport so it updates vga regs */
            vbe_ioport_write_index(&s->vga, 0, VBE_DISPI_INDEX_ENABLE);
            vbe_ioport_write_data(&s->vga, 0, VBE_DISPI_ENABLED |
                VBE_DISPI_LFB_ENABLED | VBE_DISPI_NOCLEARMEM |
                (s->regs.dac_cntl & DAC_8BIT_EN ? VBE_DISPI_8BIT_DAC : 0));
            /* now set offset and stride because enable resets these */
            if (stride) {
                vbe_ioport_write_index(&s->vga, 0, VBE_DISPI_INDEX_VIRT_WIDTH);
                vbe_ioport_write_data(&s->vga, 0, stride);
            }
            ati_vga_set_offset(&s->vga, offs);
        }
    } else {
        /* VGA mode enabled */
        s->mode = VGA_MODE;
        vbe_ioport_write_index(&s->vga, 0, VBE_DISPI_INDEX_ENABLE);
        vbe_ioport_write_data(&s->vga, 0, VBE_DISPI_DISABLED);
    }
}

/*
 * Display update: re-apply the mode when a register it depends on changed
 * without ati_vga_switch_mode noticing (see ati_mode_signature).
 */
static const GraphicHwOps *ati_base_ops;
static GraphicHwOps ati_vga_hw_ops;

/* DAC palette entry as an 8-bit component (the VGA palette keeps raw bytes) */
static inline uint8_t ati_lut_c(VGACommonState *vga, int i, int c)
{
    uint8_t v = vga->palette[i * 3 + c];

    return vga->dac_8bit ? v : (v << 2) | (v >> 4);
}

/*
 * Direct-colour scanout: the DAC palette is the gamma ramp (DrawSprocket
 * gamma fades).  Plain VGA ignores it for >8 bpp, so apply it to the
 * converted shadow surface.  15/16 bpp components index the LUT at spaced
 * entries (5 bit: c<<3, 6 bit: c<<2).  Only after the guest loaded a LUT in
 * a direct-colour mode, so the VGA default palette never darkens a desktop.
 */
static void ati_apply_gamma_lut(ATIVGAState *s)
{
    VGACommonState *vga = &s->vga;
    DisplaySurface *ds = qemu_console_surface(vga->con);
    uint8_t lut[3][256];
    uint32_t sig_lo = 0, sig_hi = 0;
    bool identity = true, applied = false;
    int bpp = s->scan_bpp;

    for (int i = 0; i < 256; i++) {
        for (int c = 0; c < 3; c++) {
            lut[c][i] = ati_lut_c(vga, i, c);
            if (lut[c][i] != i) {
                identity = false;
            }
        }
    }
    if (s->lut_loaded && !identity && surface_is_allocated(ds) &&
        surface_bits_per_pixel(ds) == 32) {
        PixelFormat pf = qemu_pixelformat_from_pixman(pixman_image_get_format(ds->image));
        int w = surface_width(ds), h = surface_height(ds);
        uint8_t *row = surface_data(ds);

        for (int y = 0; y < h; y++, row += surface_stride(ds)) {
            uint32_t *p = (uint32_t *)row;

            for (int x = 0; x < w; x++) {
                uint32_t px = p[x];
                unsigned r = (px >> pf.rshift) & 0xff;
                unsigned g = (px >> pf.gshift) & 0xff;
                unsigned b = (px >> pf.bshift) & 0xff;

                if (bpp == 15) {
                    r &= 0xf8; g &= 0xf8; b &= 0xf8;
                } else if (bpp == 16) {
                    r &= 0xf8; g &= 0xfc; b &= 0xf8;
                }
                px &= ~((0xffu << pf.rshift) | (0xffu << pf.gshift) |
                        (0xffu << pf.bshift));
                p[x] = px | ((uint32_t)lut[0][r] << pf.rshift) |
                       ((uint32_t)lut[1][g] << pf.gshift) |
                       ((uint32_t)lut[2][b] << pf.bshift);
            }
        }
        qemu_console_update_full(vga->con);
        applied = true;
    }
    s->lut_applied = applied;
    for (int i = 0; i < 256; i++) {
        for (int c = 0; c < 3; c++) {
            sig_lo = sig_lo * 31 + lut[c][i];
        }
    }
    sig_lo ^= s->regs.dac_cntl;
    sig_hi = (s->lut_loaded ? 1 : 0) | (applied ? 2 : 0) | (bpp << 4);
    if (((uint64_t)sig_hi << 32 | sig_lo) != s->lut_sig) {
        s->lut_sig = (uint64_t)sig_hi << 32 | sig_lo;
        trace_ati_dac_lut(s->regs.dac_cntl, bpp, s->lut_loaded, applied,
                          lut[0][0] << 16 | lut[1][0] << 8 | lut[2][0],
                          lut[0][1] << 16 | lut[1][1] << 8 | lut[2][1],
                          lut[0][128] << 16 | lut[1][128] << 8 | lut[2][128],
                          lut[0][255] << 16 | lut[1][255] << 8 | lut[2][255]);
    }
}

static bool ati_vga_gfx_update(void *opaque)
{
    VGACommonState *vga = opaque;
    ATIVGAState *s = container_of(vga, ATIVGAState, vga);
    bool done;

    if (s->mode == EXT_MODE && s->mode_sig != ati_mode_signature(s)) {
        ati_vga_switch_mode(s);
    }
    if (ati_is_radeon(s) && s->mode == EXT_MODE && s->scan_bpp &&
        s->scan_bpp < 32) {
        /*
         * 8/15/16 bpp is converted into a shadow surface, which redraws only
         * the pages the VGA dirty log reports.  Render-target readbacks and
         * 2D/3D writes do not reach it reliably (the shared 32 bpp surface
         * never needed it), and the display stayed frozen.  The frame is
         * small at these depths: redraw all of it.
         */
        s->vga.last_width = -1;
    }
    if (s->lut_applied) {
        /*
         * The gamma ramp is applied to the converted surface after it is
         * drawn, so every pixel must be fresh from VRAM each frame: lines
         * the dirty log did not redraw would take the ramp again on top of
         * the last frame's, and a 32 bpp frame the display cannot share
         * (big-endian on QEMU's Cocoa display) washed out to white.
         */
        s->vga.last_width = -1;
    }
    done = ati_base_ops->gfx_update(opaque);
    if (ati_is_radeon(s) && s->mode == EXT_MODE && s->scan_bpp > 8) {
        ati_apply_gamma_lut(s);
    }
    if (trace_event_get_state_backends(TRACE_ATI_DISPLAY_SURFACE) &&
        s->mode == EXT_MODE) {
        /* what the display actually presented, once a second */
        int64_t now = qemu_clock_get_ns(QEMU_CLOCK_REALTIME);

        if (now - s->dbg_surface_ns >= NANOSECONDS_PER_SECOND) {
            DisplaySurface *ds = qemu_console_surface(vga->con);
            uint64_t base = (uint64_t)vga->params.start_addr * 4;
            uint64_t l240 = base + (uint64_t)vga->params.line_offset * 240;
            uint64_t v0 = 0, v1 = 0;

            s->dbg_surface_ns = now;
            if (l240 + 8 <= vga->vram_size) {
                v0 = ldq_be_p(vga->vram_ptr + base);
                v1 = ldq_be_p(vga->vram_ptr + l240);
            }
            trace_ati_display_surface(surface_width(ds), surface_height(ds),
                                      surface_stride(ds),
                                      pixman_image_get_format(ds->image),
                                      surface_is_allocated(ds));
            trace_ati_display_vga(vga->get_bpp(vga), vga->params.line_offset,
                                  vga->params.start_addr, vga->big_endian_fb,
                                  vga->last_depth,
                                  vga->vbe_regs[VBE_DISPI_INDEX_ENABLE]);
            trace_ati_display_vram(v0, v1);
        }
    }
    return done;
}

/*
 * The card's own view of a 32-bit word of VRAM.  VRAM holds the bytes as the
 * guest CPU wrote them, and a Radeon's CPU apertures swap bytes on the way
 * (CONFIG_CNTL.APER_n_ENDIAN, SURFACE_CNTL.NONSURF_APn_SWP: 1 = within 16
 * bits, 2 = 32 bits, 3 = 16-bit halves).  Mac OS 9's ATI driver writes its
 * frame buffer and cursor through aperture 1 with the swap of the current
 * depth (16 bits in thousands of colours, 32 in millions) and pre-swaps the
 * cursor's ARGB words to match, so read them back through that swap.
 */
static uint32_t ati_card_word(ATIVGAState *s, const uint8_t *p)
{
    uint32_t surf = s->regfile[SURFACE_CNTL / 4];
    unsigned m = (surf >> 22) & 3;

    if (!m) {
        m = (s->regs.config_cntl >> 2) & 3;
    }
    if (!m) {
        m = (surf >> 20) & 3;
    }
    if (!m) {
        m = s->regs.config_cntl & 3;
    }
    switch (m) {
    case 1:
        return p[1] | p[0] << 8 | p[3] << 16 | (uint32_t)p[2] << 24;
    case 2:
        return ldl_be_p(p);
    case 3:
        return p[2] | p[3] << 8 | p[0] << 16 | (uint32_t)p[1] << 24;
    default:
        return ldl_le_p(p);
    }
}

/* Used by host side hardware cursor */
/*
 * Whether the hardware cursor shows on screen. Drivers also hide it by
 * moving it past the visible area with the enable bit still set (the Mac OS
 * ATI driver does this whenever Mac OS draws a software cursor, e.g. the
 * text I-beam). A host-drawn cursor follows the host pointer, not the guest
 * position, so it has to be told it is hidden.
 */
static bool ati_cursor_on_screen(ATIVGAState *s)
{
    uint32_t h = ((s->regs.crtc_h_total_disp >> 16) + 1) * 8;
    uint32_t v = ((s->regs.crtc_v_total_disp >> 16) & 0xfff) + 1;

    return (s->regs.crtc_gen_cntl & CRTC2_CUR_EN) &&
           (s->regs.cur_hv_pos >> 16) < h &&
           (s->regs.cur_hv_pos & 0xffff) < v;
}

/*
 * Tell the display where the unlocked cursor is and whether it shows.
 * Drivers update the position under CUR_LOCK and may release the lock
 * through any of the three cursor registers, so every unlock publishes.
 */
static void ati_cursor_publish(ATIVGAState *s)
{
    if (s->cursor_guest_mode || (s->regs.cur_offset & BIT(31)) ||
        !(s->regs.crtc_gen_cntl & CRTC2_CUR_EN)) {
        return;
    }
    qemu_console_set_mouse(s->vga.con, s->regs.cur_hv_pos >> 16,
                  s->regs.cur_hv_pos & 0xffff, ati_cursor_on_screen(s));
}

static void ati_cursor_define(ATIVGAState *s)
{
    uint64_t data[128];
    uint32_t srcoff;

    if (s->regs.cur_offset & BIT(31)) {
        return;
    }
    if (s->cursor_guest_mode) {
        /* Cursor pixels can change at the same address on an unlock. */
        vga_invalidate_scanlines(&s->vga, s->vga.hw_cursor_y,
                                 s->vga.hw_cursor_y + 63);
        return;
    }
    if (!s->cursor) {
        s->cursor = cursor_alloc(64, 64);
    }
    if (ati_is_radeon(s) && ((s->regs.crtc_gen_cntl >> 20) & 7) >= 2 &&
        ((s->regs.crtc_gen_cntl >> 20) & 7) <= 3) {
        /*
         * Radeon 32-bit ARGB cursor (CUR_MODE 2/3, what ATI's driver uses
         * in millions of colours): 64 pixels of 4 bytes per row. CUR_OFFSET
         * already skips the rows clipped at the top, so step back to the
         * image's first row; the clipped origin becomes the hot spot so the
         * host draws the whole image at the right place.
         */
        unsigned xorigin = (s->regs.cur_hv_offs >> 16) & 63;
        unsigned yorigin = s->regs.cur_hv_offs & 63;
        uint64_t base = (uint64_t)(s->regs.cur_offset & 0x07ffffff);

        if (base < yorigin * 256) {
            return;
        }
        base -= yorigin * 256;
        if (base + 64 * 256 > s->vga.vram_size) {
            return;
        }
        for (int i = 0; i < 64 * 64; i++) {
            const uint8_t *p = s->vga.vram_ptr + base + i * 4;
            uint32_t v = ati_card_word(s, p);
            uint32_t a = v >> 24, out = v & 0xff000000;

            /*
             * ATI's driver writes straight (non-premultiplied) ARGB: its
             * transparent pixels are 0x00ffffff.  Display backends composite
             * cursors as premultiplied (SPICE/UTM showed them as a solid
             * magenta square), so premultiply here.
             */
            for (unsigned sh = 0; sh < 24; sh += 8) {
                out |= ((((v >> sh) & 255) * a + 127) / 255) << sh;
            }
            s->cursor->data[i] = out;
        }
        s->cursor->hot_x = xorigin;
        s->cursor->hot_y = yorigin;
        qemu_console_set_cursor(s->vga.con, s->cursor);
        return;
    }
    s->cursor->hot_x = 0;
    s->cursor->hot_y = 0;
    /* FIXME handle cur_hv_offs correctly */
    srcoff = (s->regs.cur_offset & 0x07fffff0) - (s->regs.cur_hv_offs >> 16) -
             (s->regs.cur_hv_offs & 0xffff) * 16;
    if (srcoff > s->vga.vram_size - 64 * 16) {
        return;
    }
    for (int i = 0; i < 64; i++, srcoff += 16) {
        data[i] = ldq_le_p(&s->vga.vram_ptr[srcoff]);
        data[i + 64] = ldq_le_p(&s->vga.vram_ptr[srcoff + 8]);
    }
    cursor_set_mono(s->cursor, s->regs.cur_color1, s->regs.cur_color0,
                    (uint8_t *)&data[64], 1, (uint8_t *)&data[0]);
    qemu_console_set_cursor(s->vga.con, s->cursor);
}

/* Alternatively support guest rendered hardware cursor */
static void ati_cursor_invalidate(VGACommonState *vga)
{
    ATIVGAState *s = container_of(vga, ATIVGAState, vga);
    int size = (s->regs.crtc_gen_cntl & CRTC2_CUR_EN) ? 64 : 0;
    unsigned mode = (s->regs.crtc_gen_cntl >> 20) & 7;
    /* CUR_OFFSET already includes the clipped top rows. Horizontal
     * clipping selects pixels within each row, never preceding VRAM. */
    uint32_t offset = s->regs.cur_offset & 0x07ffffff;

    if (s->regs.cur_offset & BIT(31)) {
        return; /* Do not update cursor if locked */
    }
    if (s->cursor_size != size || s->cursor_mode != mode ||
        s->cursor_hv_offs != s->regs.cur_hv_offs ||
        vga->hw_cursor_x != s->regs.cur_hv_pos >> 16 ||
        vga->hw_cursor_y != (s->regs.cur_hv_pos & 0xffff) ||
        s->cursor_offset != offset) {
        /* Remove old cursor then update and show new one if needed */
        vga_invalidate_scanlines(vga, vga->hw_cursor_y, vga->hw_cursor_y + 63);
        vga->hw_cursor_x = s->regs.cur_hv_pos >> 16;
        vga->hw_cursor_y = s->regs.cur_hv_pos & 0xffff;
        s->cursor_offset = offset;
        s->cursor_size = size;
        s->cursor_mode = mode;
        s->cursor_hv_offs = s->regs.cur_hv_offs;
        if (size) {
            vga_invalidate_scanlines(vga,
                                     vga->hw_cursor_y, vga->hw_cursor_y + 63);
        }
    }
}

static void ati_cursor_draw_line(VGACommonState *vga, uint8_t *d, int scr_y)
{
    ATIVGAState *s = container_of(vga, ATIVGAState, vga);
    uint32_t h, srcoff, color;
    uint64_t abits, xbits, mask;
    uint32_t *dp = (uint32_t *)d;

    if (!(s->regs.crtc_gen_cntl & CRTC2_CUR_EN) ||
        scr_y < vga->hw_cursor_y || scr_y >= vga->hw_cursor_y + 64 ||
        scr_y > s->regs.crtc_v_total_disp >> 16) {
        return;
    }
    h = ((s->regs.crtc_h_total_disp >> 16) + 1) * 8;
    if (vga->hw_cursor_x >= h) {
        return;
    }
    if (ati_is_radeon(s) && (s->cursor_mode == 2 || s->cursor_mode == 3)) {
        unsigned xorigin = (s->cursor_hv_offs >> 16) & 63;
        unsigned yorigin = s->cursor_hv_offs & 63;
        unsigned row = scr_y - vga->hw_cursor_y;
        uint64_t source = (uint64_t)s->cursor_offset + row * 256;

        if (row >= 64 - yorigin || source + 256 > vga->vram_size) {
            return;
        }
        dp += vga->hw_cursor_x;
        for (unsigned i = 0; i < 64 - xorigin && vga->hw_cursor_x + i < h; i++) {
            const uint8_t *pixel = vga->vram_ptr + source + (i + xorigin) * 4;
            uint32_t src = ati_card_word(s, pixel);
            unsigned alpha = src >> 24;
            uint32_t out = 0xff000000;

            for (unsigned shift = 0; shift < 24; shift += 8) {
                unsigned value = ((src >> shift) & 255) * alpha +
                                 ((dp[i] >> shift) & 255) * (255 - alpha);
                out |= ((value + 127) / 255) << shift;
            }
            dp[i] = out;
        }
        return;
    }
    /* Legacy two-plane monochrome cursor. CUR_OFFSET points to its
     * first visible row; each plane skips the clipped left pixels. */
    unsigned xorigin = (s->cursor_hv_offs >> 16) & 63;
    unsigned yorigin = s->cursor_hv_offs & 63;
    unsigned row = scr_y - vga->hw_cursor_y;

    if (row >= 64 - yorigin) {
        return;
    }
    srcoff = s->cursor_offset + row * 16;
    if (srcoff > s->vga.vram_size - 16) {
        return;
    }
    dp = &dp[vga->hw_cursor_x];
    h = ((s->regs.crtc_h_total_disp >> 16) + 1) * 8;
    abits = ldq_be_p(&vga->vram_ptr[srcoff]);
    xbits = ldq_be_p(&vga->vram_ptr[srcoff + 8]);
    mask = BIT_ULL(63) >> xorigin;
    for (unsigned i = 0; i < 64 - xorigin; i++, mask >>= 1) {
        if (vga->hw_cursor_x + i >= h) {
            return; /* end of screen, don't span to next line */
        }
        if (abits & mask) {
            if (xbits & mask) {
                color = dp[i] ^ 0xffffffff; /* complement */
            } else {
                continue; /* transparent, no change */
            }
        } else {
            color = (xbits & mask ? s->regs.cur_color1 :
                                    s->regs.cur_color0) | 0xff000000;
        }
        dp[i] = color;
    }
}

static uint64_t ati_i2c(bitbang_i2c_interface *i2c, uint64_t data, int base)
{
    bool c = (data & BIT(base + 17) ? !!(data & BIT(base + 1)) : 1);
    bool d = (data & BIT(base + 16) ? !!(data & BIT(base)) : 1);

    bitbang_i2c_set(i2c, BITBANG_I2C_SCL, c);
    d = bitbang_i2c_set(i2c, BITBANG_I2C_SDA, d);

    data &= ~0xf00ULL;
    if (c) {
        data |= BIT(base + 9);
    }
    if (d) {
        data |= BIT(base + 8);
    }
    return data;
}

static void ati_vga_update_irq(ATIVGAState *s)
{
    pci_set_irq(&s->dev, !!(s->regs.gen_int_status & s->regs.gen_int_cntl));
}

/* RetroBoot: the CRTC runs an extended (non-VGA) mode */
bool ati_ext_mode(ATIVGAState *s)
{
    return s->mode == EXT_MODE;
}

/*
 * RetroBoot: the MC address range the CRTC scans out, or will once a pending
 * flip settles (CRTC_OFFSET as written)
 */
void ati_scanout_range(ATIVGAState *s, uint64_t *mc, uint64_t *len)
{
    *mc = (uint64_t)(s->regfile[MC_FB_LOCATION / 4] & 0xffff) << 16 |
          (s->regs.crtc_offset & 0x07ffffff);
    *len = (uint64_t)s->vga.vbe_line_offset * s->vga.vbe_regs[VBE_DISPI_INDEX_YRES];
}

/*
 * RetroBoot: a page flip waiting for its frame takes effect once the frame is
 * in VRAM.  The vblank checks, and so does every synchronous readback (a 2D
 * operation or a status read): the guest goes on as soon as it has written
 * CRTC_OFFSET, and Mac OS's ATI OpenGL clears the next back buffer -- the
 * front buffer being left -- with a 2D fill before it draws.  That fill first
 * lands the new frame (ati_3d_sync), so showing it at once keeps the display
 * off the buffer being cleared; waiting for the vblank showed it black for a
 * frame at most flips (Cro-Mag Rally: about ten black frames a second).
 */
void ati_flip_settle(ATIVGAState *s)
{
    uint64_t mc, len;

    if (!s->flip_pending || s->mode != EXT_MODE) {
        return;
    }
    ati_scanout_range(s, &mc, &len);
    if (ati_3d_range_ready(s, mc, len)) {
        s->flip_pending = false;
        ati_vga_set_offset(&s->vga, s->regs.crtc_offset & 0x07ffffff);
    }
}

void ati_front_touch(ATIVGAState *s, unsigned kind, uint64_t off, uint64_t len)
{
    uint64_t fs = (uint64_t)s->vga.vbe_start_addr * 4;
    uint64_t fl = (uint64_t)s->vga.vbe_line_offset *
                  s->vga.vbe_regs[VBE_DISPI_INDEX_YRES];

    if (s->mode == EXT_MODE && off < fs + fl && fs < off + len) {
        s->fw_mask |= kind;
    }
}

/* front-buffer watch: every 4th vblank, log a change with who wrote it */
static void ati_front_watch(ATIVGAState *s)
{
    uint64_t fs = (uint64_t)s->vga.vbe_start_addr * 4;
    uint64_t fl = (uint64_t)s->vga.vbe_line_offset *
                  s->vga.vbe_regs[VBE_DISPI_INDEX_YRES];
    uint64_t h = 0xcbf29ce484222325ULL;

    if (!trace_event_get_state_backends(TRACE_ATI_FRONT_CHANGE) ||
        s->mode != EXT_MODE || fs + fl > s->vga.vram_size ||
        ++s->fw_tick < 4) {
        return;
    }
    for (uint64_t i = 0; i + 8 <= fl; i += 8) {
        h = (h ^ ldq_le_p(s->vga.vram_ptr + fs + i)) * 0x100000001b3ULL;
    }
    if (h != s->fw_hash) {
        trace_ati_front_change(fs, fl, h, s->fw_mask, s->fw_tick);
        s->fw_hash = h;
        s->fw_mask = 0;
    }
    s->fw_tick = 0;
}

static void ati_vga_vblank_irq(void *opaque)
{
    ATIVGAState *s = opaque;
    int64_t now = qemu_clock_get_ns(QEMU_CLOCK_VIRTUAL);
    int64_t period = NANOSECONDS_PER_SECOND / MAX(s->vblank_hz, 1);

    /*
     * Scanout of a 3D render target.  Skipped while the vCPU waits for the
     * render thread with the BQL released (ati_3d_busy): its readback is
     * mid-operation, and it lands frames and settles flips itself on return.
     */
    if (ati_is_radeon(s) && s->mode == EXT_MODE && !ati_3d_busy(s)) {
        uint64_t mc, len;
        ati_3d_land(s);                 /* finished readbacks into VRAM */
        ati_flip_settle(s);
        ati_scanout_range(s, &mc, &len);
        ati_3d_sync_range(s, mc, len);  /* and start the next ones */
    }
    ati_front_watch(s);

    /*
     * RetroBoot: a steady rate.  The next vblank is due a period after this
     * one's deadline, not after the moment the timer ran: a main loop held up
     * for a few milliseconds per frame made every period that much longer
     * (Cro-Mag Rally's menu, which flips once per vblank, ran at 52 Hz
     * instead of 60).  More than a period late starts a new phase.  Enabling
     * the interrupt (GEN_INT_CNTL) while the timer runs keeps its phase.
     */
    if (!timer_pending(&s->vblank_timer)) {
        int64_t next = s->vblank_next + period;
        if (!s->vblank_next || next <= now) {
            next = now + period;
        }
        s->vblank_next = next;
        timer_mod(&s->vblank_timer, next);
    }
    s->regs.gen_int_status |= CRTC_VBLANK_INT;
    s->accel.vblanks++;
    ati_vga_update_irq(s);
}

static uint64_t ati_mm_read(void *opaque, hwaddr addr, unsigned int size);
static void ati_mm_write(void *opaque, hwaddr addr, uint64_t data,
                         unsigned int size);

static inline uint32_t ati_reg_read_offs(uint32_t reg, int offs,
                                         unsigned int size)
{
    if (offs == 0 && size == 4) {
        return reg;
    } else {
        return extract32(reg, offs * BITS_PER_BYTE, size * BITS_PER_BYTE);
    }
}

static uint64_t ati_mm_read_reg(void *opaque, hwaddr addr, unsigned int size)
{
    ATIVGAState *s = opaque;
    uint32_t val = 0;

    switch (addr) {
    case MM_INDEX:
        val = s->regs.mm_index;
        break;
    case MM_DATA ... MM_DATA + 3:
        /* indexed access to regs or memory */
        if (s->regs.mm_index & BIT(31)) {
            uint32_t idx = s->regs.mm_index & ~BIT(31);
            if (idx <= s->vga.vram_size - size) {
                val = ldn_le_p(s->vga.vram_ptr + idx, size);
            }
        } else if (s->regs.mm_index > MM_DATA + 3) {
            val = ati_mm_read(s, s->regs.mm_index + addr - MM_DATA, size);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                "ati_mm_read: mm_index too small: %u\n", s->regs.mm_index);
        }
        break;
    case BIOS_0_SCRATCH ... BUS_CNTL - 1:
    {
        int i = (addr - BIOS_0_SCRATCH) / 4;
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF && i > 3) {
            break;
        }
        val = ati_reg_read_offs(s->regs.bios_scratch[i],
                                addr - (BIOS_0_SCRATCH + i * 4), size);
        break;
    }
    case GEN_INT_CNTL:
        val = s->regs.gen_int_cntl;
        break;
    case GEN_INT_STATUS:
        val = s->regs.gen_int_status;
        break;
    case CRTC_GEN_CNTL ... CRTC_GEN_CNTL + 3:
        val = ati_reg_read_offs(s->regs.crtc_gen_cntl,
                                addr - CRTC_GEN_CNTL, size);
        break;
    case CRTC_EXT_CNTL ... CRTC_EXT_CNTL + 3:
        val = ati_reg_read_offs(s->regs.crtc_ext_cntl,
                                addr - CRTC_EXT_CNTL, size);
        break;
    case DAC_CNTL:
        val = s->regs.dac_cntl;
        break;
    case GPIO_VGA_DDC ... GPIO_VGA_DDC + 3:
        val = ati_reg_read_offs(s->regs.gpio_vga_ddc,
                                addr - GPIO_VGA_DDC, size);
        break;
    case GPIO_DVI_DDC ... GPIO_DVI_DDC + 3:
        val = ati_reg_read_offs(s->regs.gpio_dvi_ddc,
                                addr - GPIO_DVI_DDC, size);
        break;
    case GPIO_MONID ... GPIO_MONID + 3:
        val = ati_reg_read_offs(s->regs.gpio_monid,
                                addr - GPIO_MONID, size);
        break;
    case PALETTE_INDEX:
        /* FIXME unaligned access */
        val = vga_ioport_read(&s->vga, VGA_PEL_IR) << 16;
        val |= vga_ioport_read(&s->vga, VGA_PEL_IW) & 0xff;
        break;
    case PALETTE_DATA:
        val = vga_ioport_read(&s->vga, VGA_PEL_D);
        break;
    case PALETTE_30_DATA:
        val = s->regs.palette[vga_ioport_read(&s->vga, VGA_PEL_IR)];
        break;
    case CNFG_CNTL:
        val = s->regs.config_cntl;
        break;
    case CNFG_MEMSIZE:
        val = s->vga.vram_size;
        break;
    case CONFIG_APER_0_BASE:
    case CONFIG_APER_1_BASE:
        val = pci_default_read_config(&s->dev,
                                      PCI_BASE_ADDRESS_0, size) & 0xfffffff0;
        if (ati_is_radeon(s) && addr == CONFIG_APER_1_BASE) {
            /* Radeon: aperture 1 follows aperture 0 in the same BAR */
            val += memory_region_size(&s->linear_aper) / 2;
        }
        break;
    case CONFIG_APER_SIZE:
        val = memory_region_size(&s->linear_aper) / 2;
        break;
    case CONFIG_REG_1_BASE:
        val = pci_default_read_config(&s->dev,
                                      PCI_BASE_ADDRESS_2, size) & 0xfffffff0;
        break;
    case CONFIG_REG_APER_SIZE:
        val = memory_region_size(&s->mm) / 2;
        break;
    case HOST_PATH_CNTL:
        val = BIT(23); /* Radeon HDP_APER_CNTL */
        break;
    case MC_STATUS:
        /* Radeon: MEM_PWRUP_COMPL_A|B and MC_IDLE; Rage 128: idle */
        val = ati_is_radeon(s) ? 7 : 5;
        break;
    case MEM_SDRAM_MODE_REG:
        if (s->dev_id != PCI_DEVICE_ID_ATI_RAGE128_PF) {
            val = BIT(28) | BIT(20);
        }
        break;
    case RBBM_STATUS:
    case GUI_STAT:
        if (ati_is_radeon(s)) {
            /* the guest waits for idle: make 3D output visible in memory */
            ati_3d_sync(s, ATI_SYNC_STATUS);
        }
        val = 64; /* free CMDFIFO entries */
        break;
    case WAIT_UNTIL:
        /*
         * RetroBoot: Mac OS 9's ATI driver (ARMQSSynchronize) polls
         * RBBM_STATUS and WAIT_UNTIL up to 100 times, 1 ms apart, and with
         * the engine idle it stops early only when WAIT_UNTIL bits 16 and 17
         * (2D and 3D idle-clean) read back set.  Its 3D code writes those
         * bits through the CP on some paths only; RAVE (UT's default
         * renderer) never does, so with the stored value every sync waited
         * the full 100 ms and UT ran at a seventh of a real G4's frame rate,
         * the vCPU napping half the time.  Here the engine is idle and its
         * caches clean once the 3D output is in memory, as for RBBM_STATUS.
         * The bit meaning comes from the driver's code; no R100 datasheet
         * describes the read.
         */
        if (ati_is_radeon(s)) {
            val = s->regfile[WAIT_UNTIL / 4];
            if (s->wait_until_idle) {
                ati_3d_sync(s, ATI_SYNC_STATUS);
                val |= WAIT_2D_IDLECLEAN | WAIT_3D_IDLECLEAN;
            }
        }
        break;
    case CRTC_H_TOTAL_DISP:
        val = s->regs.crtc_h_total_disp;
        break;
    case CRTC_H_SYNC_STRT_WID:
        val = s->regs.crtc_h_sync_strt_wid;
        break;
    case CRTC_V_TOTAL_DISP:
        val = s->regs.crtc_v_total_disp;
        break;
    case CRTC_V_SYNC_STRT_WID:
        val = s->regs.crtc_v_sync_strt_wid;
        break;
    case CRTC_OFFSET:
        val = s->regs.crtc_offset;
        break;
    case CRTC_OFFSET_CNTL:
        val = s->regs.crtc_offset_cntl;
        break;
    case CRTC_PITCH:
        val = s->regs.crtc_pitch;
        break;
    case 0xf00 ... 0xfff:
        val = pci_default_read_config(&s->dev, addr - 0xf00, size);
        break;
    case CUR_OFFSET ... CUR_OFFSET + 3:
        val = ati_reg_read_offs(s->regs.cur_offset, addr - CUR_OFFSET, size);
        break;
    case CUR_HORZ_VERT_POSN ... CUR_HORZ_VERT_POSN + 3:
        val = ati_reg_read_offs(s->regs.cur_hv_pos,
                                addr - CUR_HORZ_VERT_POSN, size);
        if (addr + size > CUR_HORZ_VERT_POSN + 3) {
            val |= (s->regs.cur_offset & BIT(31)) >> (4 - size);
        }
        break;
    case CUR_HORZ_VERT_OFF ... CUR_HORZ_VERT_OFF + 3:
        val = ati_reg_read_offs(s->regs.cur_hv_offs,
                                addr - CUR_HORZ_VERT_OFF, size);
        if (addr + size > CUR_HORZ_VERT_OFF + 3) {
            val |= (s->regs.cur_offset & BIT(31)) >> (4 - size);
        }
        break;
    case CUR_CLR0 ... CUR_CLR0 + 3:
        val = ati_reg_read_offs(s->regs.cur_color0, addr - CUR_CLR0, size);
        break;
    case CUR_CLR1 ... CUR_CLR1 + 3:
        val = ati_reg_read_offs(s->regs.cur_color1, addr - CUR_CLR1, size);
        break;
    case DST_OFFSET:
        val = s->regs.dst_offset;
        break;
    case DST_PITCH:
        val = s->regs.dst_pitch;
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            val |= s->regs.dst_tile << 16;
        }
        break;
    case DST_WIDTH:
        val = s->regs.dst_width;
        break;
    case DST_HEIGHT:
        val = s->regs.dst_height;
        break;
    case SRC_X:
        val = s->regs.src_x;
        break;
    case SRC_Y:
        val = s->regs.src_y;
        break;
    case DST_X:
        val = s->regs.dst_x;
        break;
    case DST_Y:
        val = s->regs.dst_y;
        break;
    case DP_GUI_MASTER_CNTL:
        /* DP_GUI_MASTER_CNTL aliases fields from DP_MIX and DP_DATATYPE */
        val = s->regs.dp_gui_master_cntl |
              ((s->regs.dp_datatype & DP_BRUSH_DATATYPE) >> 4) |
              ((s->regs.dp_datatype & DP_DST_DATATYPE) << 8) |
              ((s->regs.dp_datatype & DP_SRC_DATATYPE) >> 4) |
              (s->regs.dp_mix & DP_ROP3) |
              ((s->regs.dp_mix & DP_SRC_SOURCE) << 16);
        break;
    case SRC_OFFSET:
        val = s->regs.src_offset;
        break;
    case SRC_PITCH:
        val = s->regs.src_pitch;
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            val |= s->regs.src_tile << 16;
        }
        break;
    case DP_BRUSH_BKGD_CLR:
        val = s->regs.dp_brush_bkgd_clr;
        break;
    case DP_BRUSH_FRGD_CLR:
        val = s->regs.dp_brush_frgd_clr;
        break;
    case DP_SRC_FRGD_CLR:
        val = s->regs.dp_src_frgd_clr;
        break;
    case DP_SRC_BKGD_CLR:
        val = s->regs.dp_src_bkgd_clr;
        break;
    case DP_CNTL:
        val = s->regs.dp_cntl;
        break;
    case DP_DATATYPE:
        val = s->regs.dp_datatype;
        break;
    case DP_MIX:
        val = s->regs.dp_mix;
        break;
    case DP_WRITE_MASK:
        val = s->regs.dp_write_mask;
        break;
    case DEFAULT_OFFSET:
        val = s->regs.default_offset;
        if (s->dev_id != PCI_DEVICE_ID_ATI_RAGE128_PF) {
            val >>= 10;
            val |= s->regs.default_pitch << 16;
            val |= s->regs.default_tile << 30;
        }
        break;
    case DEFAULT_PITCH:
        val = s->regs.default_pitch;
        val |= s->regs.default_tile << 16;
        break;
    case DEFAULT_SC_BOTTOM_RIGHT:
        val = s->regs.default_sc_right;
        val |= s->regs.default_sc_bottom << 16;
        break;
    case SC_TOP:
        val = s->regs.sc_top;
        break;
    case SC_LEFT:
        val = s->regs.sc_left;
        break;
    case SC_BOTTOM:
        val = s->regs.sc_bottom;
        break;
    case SC_RIGHT:
        val = s->regs.sc_right;
        break;
    case SRC_SC_BOTTOM:
        val = s->regs.src_sc_bottom;
        break;
    case SRC_SC_RIGHT:
        val = s->regs.src_sc_right;
        break;
    case SC_TOP_LEFT:
    case SC_BOTTOM_RIGHT:
    case SRC_SC_BOTTOM_RIGHT:
        qemu_log_mask(LOG_GUEST_ERROR,
                      "Read from write-only register 0x%x\n", (unsigned)addr);
        break;
    case CLOCK_CNTL_INDEX:
        val = s->regfile[CLOCK_CNTL_INDEX / 4];
        break;
    case CLOCK_CNTL_DATA ... CLOCK_CNTL_DATA + 3:
    {
        int idx = s->regfile[CLOCK_CNTL_INDEX / 4] & 0x3f;
        uint32_t pv = s->pll[idx];
        if (idx == PPLL_REF_DIV) {
            pv &= ~PPLL_ATOMIC_UPDATE_R;   /* atomic update always done */
        }
        val = ati_reg_read_offs(pv, addr - CLOCK_CNTL_DATA, size);
        trace_ati_pll_read(idx, pv);
        break;
    }
    default:
        if (ati_is_radeon(s) && addr < sizeof(s->regfile)) {
            uint32_t v;
            if (size == 4 && ati_cp_read(s, addr, &v)) {
                val = v;
            } else {
                val = ati_reg_read_offs(s->regfile[addr / 4], addr & 3, size);
            }
        }
        break;
    }
    if (addr < CUR_OFFSET || addr > CUR_CLR1 || ATI_DEBUG_HW_CURSOR) {
        trace_ati_mm_read(size, addr, ati_reg_name(addr & ~3ULL), val);
    }
    return val;
}

static inline void ati_reg_write_offs(uint32_t *reg, int offs,
                                      uint64_t data, unsigned int size)
{
    if (offs == 0 && size == 4) {
        *reg = data;
    } else {
        *reg = deposit32(*reg, offs * BITS_PER_BYTE, size * BITS_PER_BYTE,
                         data);
    }
}

/* RetroBoot: HOST_DATA0..7/LAST stream into the row buffer; whole bands of
 * rows are drawn as they complete */
static void ati_host_data_write(ATIVGAState *s, hwaddr addr, uint32_t data)
{
    if (!s->host_data.active) {
        return;
    }
    if (s->host_data.nbytes + 4 <= sizeof(s->host_data.buf)) {
        stl_le_p(s->host_data.buf + s->host_data.nbytes, data);
        s->host_data.nbytes += 4;
    }
    s->host_data.recv_bits += 32;
    s->accel.hd_dw++;
    /* the blit completes with its last data, HOST_DATA_LAST or not */
    if (addr == HOST_DATA_LAST ||
        s->host_data.recv_bits >= s->host_data.total_bits) {
        ati_host_data_finish(s);
    } else if (s->host_data.nbytes >= s->host_data.flush_at) {
        ati_host_data_flush(s);
    }
}

static void ati_mm_write_reg(void *opaque, hwaddr addr,
                             uint64_t data, unsigned int size)
{
    ATIVGAState *s = opaque;

    if (addr < CUR_OFFSET || addr > CUR_CLR1 || ATI_DEBUG_HW_CURSOR) {
        trace_ati_mm_write(size, addr, ati_reg_name(addr & ~3ULL), data);
    }
    if (size == 4 && trace_event_get_state_backends(TRACE_ATI_TILE_REG) &&
        ((addr >= 0xb00 && addr < 0xb80) || addr == CRTC_OFFSET ||
         addr == CRTC_OFFSET_CNTL || addr == SRC_PITCH_OFFSET ||
         addr == DST_PITCH_OFFSET || addr == DEFAULT_OFFSET ||
         addr == DEFAULT_PITCH || addr == DST_TILE || addr == 0x1c24 ||
         addr == 0x1c28 || addr == 0x1c48 || addr == DST_PITCH_OFFSET_C)) {
        /* surface/tiling related registers, when the value changes */
        static uint32_t last[0x1d00 / 4];
        static bool seen[0x1d00 / 4];
        unsigned i = addr / 4;

        if (i < ARRAY_SIZE(last) && (!seen[i] || last[i] != (uint32_t)data)) {
            seen[i] = true;
            last[i] = data;
            trace_ati_tile_reg((uint32_t)addr, (uint32_t)data);
        }
    }
    if (addr >= MM_DATA + 4 && addr < sizeof(s->regfile)) {
        ati_reg_write_offs(&s->regfile[addr / 4], addr & 3, data, size);
    }
    if (ati_is_radeon(s) && size == 4) {
        if (ati_cp_write(s, addr, data)) {
            return;
        }
        if (addr >= 0x1c00 && addr < 0x2300) {
            /* 3D state, and the TCL vector/scalar ports at 0x2200 */
            ati_3d_reg_write(s, addr, data);
        }
    }
    switch (addr) {
    case CLOCK_CNTL_DATA ... CLOCK_CNTL_DATA + 3:
    {
        int idx = s->regfile[CLOCK_CNTL_INDEX / 4] & 0x3f;
        if (s->regfile[CLOCK_CNTL_INDEX / 4] & PLL_WR_EN) {
            ati_reg_write_offs(&s->pll[idx], addr - CLOCK_CNTL_DATA,
                               data, size);
            trace_ati_pll_write(idx, s->pll[idx]);
        }
        break;
    }
    case MM_INDEX:
        s->regs.mm_index = data & ~3;
        break;
    case MM_DATA ... MM_DATA + 3:
        /* indexed access to regs or memory */
        if (s->regs.mm_index & BIT(31)) {
            uint32_t idx = s->regs.mm_index & ~BIT(31);
            if (idx <= s->vga.vram_size - size) {
                stn_le_p(s->vga.vram_ptr + idx, size, data);
            }
        } else if (s->regs.mm_index > MM_DATA + 3) {
            ati_mm_write(s, s->regs.mm_index + addr - MM_DATA, data, size);
        } else {
            qemu_log_mask(LOG_GUEST_ERROR,
                "ati_mm_write: mm_index too small: %u\n", s->regs.mm_index);
        }
        break;
    case BIOS_0_SCRATCH ... BUS_CNTL - 1:
    {
        int i = (addr - BIOS_0_SCRATCH) / 4;
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF && i > 3) {
            break;
        }
        ati_reg_write_offs(&s->regs.bios_scratch[i],
                           addr - (BIOS_0_SCRATCH + i * 4), data, size);
        break;
    }
    case GEN_INT_CNTL:
        s->regs.gen_int_cntl = data;
        if (data & CRTC_VBLANK_INT) {
            ati_vga_vblank_irq(s);
        } else {
            timer_del(&s->vblank_timer);
            ati_vga_update_irq(s);
        }
        break;
    case GEN_INT_STATUS:
        if (ati_is_radeon(s) && (data & RADEON_SW_INT_FIRE)) {
            /* software interrupt, usually fired from the command stream */
            s->regs.gen_int_status |= RADEON_SW_INT_TEST;
            data &= ~RADEON_SW_INT_FIRE;
            ati_vga_update_irq(s);
            break;
        }
        data &= (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF ?
                 0x000f040fUL : 0xfc080effUL);
        s->regs.gen_int_status &= ~data;
        ati_vga_update_irq(s);
        break;
    case CRTC_GEN_CNTL ... CRTC_GEN_CNTL + 3:
    {
        uint32_t val = s->regs.crtc_gen_cntl;
        ati_reg_write_offs(&s->regs.crtc_gen_cntl,
                           addr - CRTC_GEN_CNTL, data, size);
        if ((val & CRTC2_CUR_EN) != (s->regs.crtc_gen_cntl & CRTC2_CUR_EN)) {
            ati_vga_switch_mode(s);
            if (s->cursor_guest_mode) {
                s->vga.force_shadow = !!(s->regs.crtc_gen_cntl & CRTC2_CUR_EN);
            } else {
                if (s->regs.crtc_gen_cntl & CRTC2_CUR_EN) {
                    ati_cursor_define(s);
                }
                qemu_console_set_mouse(s->vga.con, s->regs.cur_hv_pos >> 16,
                              s->regs.cur_hv_pos & 0xffff,
                              ati_cursor_on_screen(s));
            }
        } else if (!s->cursor_guest_mode &&
                   (s->regs.crtc_gen_cntl & CRTC2_CUR_EN) &&
                   ((val ^ s->regs.crtc_gen_cntl) & (7 << 20))) {
            /* Cursor format changed (mono <-> ARGB) while it is shown. */
            ati_cursor_define(s);
        }
        if ((val & (CRTC2_EXT_DISP_EN | CRTC2_EN | CRTC_PIX_WIDTH_MASK)) !=
            (s->regs.crtc_gen_cntl &
             (CRTC2_EXT_DISP_EN | CRTC2_EN | CRTC_PIX_WIDTH_MASK))) {
            ati_vga_switch_mode(s);
        }
        break;
    }
    case CRTC_EXT_CNTL ... CRTC_EXT_CNTL + 3:
    {
        uint32_t val = s->regs.crtc_ext_cntl;
        ati_reg_write_offs(&s->regs.crtc_ext_cntl,
                           addr - CRTC_EXT_CNTL, data, size);
        if (s->regs.crtc_ext_cntl & CRT_CRTC_DISPLAY_DIS) {
            DPRINTF("Display disabled\n");
            s->vga.ar_index &= ~BIT(5);
        } else {
            DPRINTF("Display enabled\n");
            s->vga.ar_index |= BIT(5);
            ati_vga_switch_mode(s);
        }
        if ((val & CRT_CRTC_DISPLAY_DIS) !=
            (s->regs.crtc_ext_cntl & CRT_CRTC_DISPLAY_DIS)) {
            ati_vga_switch_mode(s);
        }
        break;
    }
    case DAC_CNTL:
        s->regs.dac_cntl = data & 0xffffe3ff;
        s->vga.dac_8bit = !!(data & DAC_8BIT_EN);
        break;
    /*
     * GPIO regs for DDC access. Because some drivers access these via
     * multiple byte writes we have to be careful when we send bits to
     * avoid spurious changes in bitbang_i2c state. Only do it when either
     * the enable bits are changed or output bits changed while enabled.
     */
    case GPIO_VGA_DDC ... GPIO_VGA_DDC + 3:
        if (ati_is_radeon(s)) {
            /*
             * The Radeon's monitor is a CRT on the VGA port, the output this
             * model emulates (CRTC1 + DAC; no TMDS/flat-panel path), so its
             * EDID is on the VGA DDC.
             */
            ati_reg_write_offs(&s->regs.gpio_vga_ddc,
                               addr - GPIO_VGA_DDC, data, size);
            if ((addr <= GPIO_VGA_DDC + 2 && addr + size > GPIO_VGA_DDC + 2) ||
                (addr == GPIO_VGA_DDC && (s->regs.gpio_vga_ddc & 0x30000))) {
                s->regs.gpio_vga_ddc = ati_i2c(&s->bbi2c,
                                               s->regs.gpio_vga_ddc, 0);
            }
        }
        break;
    case GPIO_DVI_DDC ... GPIO_DVI_DDC + 3:
        if (ati_is_radeon(s)) {
            /*
             * Nothing on the DVI port: its DDC lines read back high unless
             * the card itself drives them low (output enabled, value 0).
             */
            uint32_t v;

            ati_reg_write_offs(&s->regs.gpio_dvi_ddc,
                               addr - GPIO_DVI_DDC, data, size);
            v = s->regs.gpio_dvi_ddc & ~0x300u;
            if (!((v & 0x10000) && !(v & 1))) {
                v |= 0x100;
            }
            if (!((v & 0x20000) && !(v & 2))) {
                v |= 0x200;
            }
            s->regs.gpio_dvi_ddc = v;
        } else if (s->dev_id != PCI_DEVICE_ID_ATI_RAGE128_PF) {
            ati_reg_write_offs(&s->regs.gpio_dvi_ddc,
                               addr - GPIO_DVI_DDC, data, size);
            if ((addr <= GPIO_DVI_DDC + 2 && addr + size > GPIO_DVI_DDC + 2) ||
                (addr == GPIO_DVI_DDC && (s->regs.gpio_dvi_ddc & 0x30000))) {
                s->regs.gpio_dvi_ddc = ati_i2c(&s->bbi2c,
                                               s->regs.gpio_dvi_ddc, 0);
            }
        }
        break;
    case GPIO_MONID ... GPIO_MONID + 3:
        /* FIXME What does Radeon have here? */
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            /* Rage128p accesses DDC via MONID(1-2) with additional mask bit */
            ati_reg_write_offs(&s->regs.gpio_monid,
                               addr - GPIO_MONID, data, size);
            if ((s->regs.gpio_monid & BIT(25)) &&
                ((addr <= GPIO_MONID + 2 && addr + size > GPIO_MONID + 2) ||
                 (addr == GPIO_MONID && (s->regs.gpio_monid & 0x60000)))) {
                s->regs.gpio_monid = ati_i2c(&s->bbi2c, s->regs.gpio_monid, 1);
            }
        }
        break;
    case PALETTE_INDEX ... PALETTE_INDEX + 3:
        if (size == 4) {
            vga_ioport_write(&s->vga, VGA_PEL_IR, (data >> 16) & 0xff);
            vga_ioport_write(&s->vga, VGA_PEL_IW, data & 0xff);
        } else {
            if (addr == PALETTE_INDEX) {
                vga_ioport_write(&s->vga, VGA_PEL_IW, data & 0xff);
            } else {
                vga_ioport_write(&s->vga, VGA_PEL_IR, data & 0xff);
            }
        }
        break;
    case PALETTE_DATA ... PALETTE_DATA + 3:
        s->lut_loaded = s->mode == EXT_MODE && s->scan_bpp > 8;
        data <<= addr - PALETTE_DATA;
        data = bswap32(data) >> 8;
        vga_ioport_write(&s->vga, VGA_PEL_D, data & 0xff);
        data >>= 8;
        vga_ioport_write(&s->vga, VGA_PEL_D, data & 0xff);
        data >>= 8;
        vga_ioport_write(&s->vga, VGA_PEL_D, data & 0xff);
        break;
    case PALETTE_30_DATA:
        s->lut_loaded = s->mode == EXT_MODE && s->scan_bpp > 8;
        s->regs.palette[vga_ioport_read(&s->vga, VGA_PEL_IW)] = data;
        vga_ioport_write(&s->vga, VGA_PEL_D, (data >> 22) & 0xff);
        vga_ioport_write(&s->vga, VGA_PEL_D, (data >> 12) & 0xff);
        vga_ioport_write(&s->vga, VGA_PEL_D, (data >> 2) & 0xff);
        break;
    case CNFG_CNTL:
        s->regs.config_cntl = data;
        break;
    case CRTC_H_TOTAL_DISP:
    {
        uint32_t old_disp = s->regs.crtc_h_total_disp & 0x07ff0000;
        s->regs.crtc_h_total_disp = data & 0x07ff07ff;
        if (old_disp != (s->regs.crtc_h_total_disp & 0x07ff0000) &&
            s->mode == EXT_MODE) {
            ati_vga_switch_mode(s);
        }
        break;
    }
    case CRTC_H_SYNC_STRT_WID:
        s->regs.crtc_h_sync_strt_wid = data & 0x17bf1fff;
        break;
    case CRTC_V_TOTAL_DISP:
    {
        uint32_t old_disp = s->regs.crtc_v_total_disp & 0x0fff0000;
        s->regs.crtc_v_total_disp = data & 0x0fff0fff;
        if (old_disp != (s->regs.crtc_v_total_disp & 0x0fff0000) &&
            s->mode == EXT_MODE) {
            ati_vga_switch_mode(s);
        }
        break;
    }
    case CRTC_V_SYNC_STRT_WID:
        s->regs.crtc_v_sync_strt_wid = data & 0x9f0fff;
        break;
    case CRTC_OFFSET:
        s->regs.crtc_offset = data & 0x87fffff8;
        if (ati_is_radeon(s) && s->mode == EXT_MODE) {
            /* a page flip onto a 3D render target: its frame is read back
             * asynchronously; the display keeps the old buffer until the
             * frame has landed in VRAM (a later vblank) */
            uint64_t mc, len;
            ati_scanout_range(s, &mc, &len);
            if (ati_3d_flip(s, mc, len)) {
                s->flip_pending = true;
                trace_ati_crtc_offset(s->regs.crtc_offset,
                                      s->regs.crtc_offset_cntl,
                                      s->vga.vbe_start_addr * 4, true,
                                      s->mode);
                break;
            }
        }
        s->flip_pending = false;
        ati_vga_set_offset(&s->vga, s->regs.crtc_offset & 0x07ffffff);
        trace_ati_crtc_offset(s->regs.crtc_offset, s->regs.crtc_offset_cntl,
                              s->vga.vbe_start_addr * 4, s->flip_pending,
                              s->mode);
        break;
    case CRTC_OFFSET_CNTL:
        trace_ati_crtc_offset(s->regs.crtc_offset, data,
                              s->vga.vbe_start_addr * 4, s->flip_pending,
                              s->mode);
        s->regs.crtc_offset_cntl = data; /* FIXME */
        break;
    case CRTC_PITCH:
        data &= 0x07ff07ff;
        if (s->regs.crtc_pitch != data) {
            s->regs.crtc_pitch = data;
            ati_vga_switch_mode(s);
        }
        break;
    case 0xf00 ... 0xfff:
        /* read-only copy of PCI config space so ignore writes */
        break;
    case CUR_OFFSET ... CUR_OFFSET + 3:
    {
        uint32_t t = s->regs.cur_offset;

        ati_reg_write_offs(&t, addr - CUR_OFFSET, data, size);
        t &= 0x87fffff0;
        if (s->regs.cur_offset != t) {
            bool unlock = (s->regs.cur_offset & ~t) & BIT(31);

            s->regs.cur_offset = t;
            ati_cursor_define(s);
            if (unlock) {
                ati_cursor_publish(s);
            }
        }
        break;
    }
    case CUR_HORZ_VERT_POSN ... CUR_HORZ_VERT_POSN + 3:
    {
        uint32_t t = s->regs.cur_hv_pos | (s->regs.cur_offset & BIT(31));

        ati_reg_write_offs(&t, addr - CUR_HORZ_VERT_POSN, data, size);
        s->regs.cur_hv_pos = t & 0x3fff0fff;
        if (t & BIT(31)) {
            s->regs.cur_offset |= t & BIT(31);
        } else if (s->regs.cur_offset & BIT(31)) {
            s->regs.cur_offset &= ~BIT(31);
            ati_cursor_define(s);
        }
        ati_cursor_publish(s);
        break;
    }
    case CUR_HORZ_VERT_OFF:
    {
        uint32_t t = s->regs.cur_hv_offs | (s->regs.cur_offset & BIT(31));

        ati_reg_write_offs(&t, addr - CUR_HORZ_VERT_OFF, data, size);
        s->regs.cur_hv_offs = t & 0x3f003f;
        if (t & BIT(31)) {
            s->regs.cur_offset |= t & BIT(31);
        } else if (s->regs.cur_offset & BIT(31)) {
            s->regs.cur_offset &= ~BIT(31);
            ati_cursor_define(s);
            ati_cursor_publish(s);
        }
        break;
    }
    case CUR_CLR0 ... CUR_CLR0 + 3:
    {
        uint32_t t = s->regs.cur_color0;

        ati_reg_write_offs(&t, addr - CUR_CLR0, data, size);
        t &= 0xffffff;
        if (s->regs.cur_color0 != t) {
            s->regs.cur_color0 = t;
            ati_cursor_define(s);
        }
        break;
    }
    case CUR_CLR1 ... CUR_CLR1 + 3:
        /*
         * Update cursor unconditionally here because some clients set up
         * other registers before actually writing cursor data to memory at
         * offset so we would miss cursor change unless always updating here
         */
        ati_reg_write_offs(&s->regs.cur_color1, addr - CUR_CLR1, data, size);
        s->regs.cur_color1 &= 0xffffff;
        ati_cursor_define(s);
        break;
    case DST_OFFSET:
        s->regs.dst_saved = false;
            s->regs.dst_offset = data & 0xfffffff0;
        break;
    case DST_PITCH:
        s->regs.dst_saved = false;
            s->regs.dst_pitch = data & 0x3fff;
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            s->regs.dst_tile = (data >> 16) & 1;
        }
        break;
    case DST_TILE:
        if (ati_is_radeon(s)) {
            s->regs.dst_tile = data & 3;
        }
        break;
    case DST_WIDTH:
        s->regs.dst_width = data & 0x3fff;
        ati_2d_blt(s);
        break;
    case DST_HEIGHT:
        s->regs.dst_height = data & 0x3fff;
        break;
    case SRC_X:
        s->regs.src_x = data & 0x3fff;
        break;
    case SRC_Y:
        s->regs.src_y = data & 0x3fff;
        break;
    case DST_X:
        s->regs.dst_x = data & 0x3fff;
        break;
    case DST_Y:
        s->regs.dst_y = data & 0x3fff;
        break;
    case SRC_PITCH_OFFSET:
        s->regs.src_saved = false;
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            s->regs.src_offset = (data & 0x1fffff) << 5;
            s->regs.src_pitch = (data & 0x7fe00000) >> 21;
            s->regs.src_tile = data >> 31;
        } else {
            s->regs.src_offset = (data & 0x3fffff) << 10;
            s->regs.src_pitch = (data & 0x3fc00000) >> 16;
            s->regs.src_tile = (data >> 30) & 1;
        }
        break;
    case DST_PITCH_OFFSET:
        s->regs.dst_saved = false;
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            s->regs.dst_offset = (data & 0x1fffff) << 5;
            s->regs.dst_pitch = (data & 0x7fe00000) >> 21;
            s->regs.dst_tile = data >> 31;
        } else {
            s->regs.dst_offset = (data & 0x3fffff) << 10;
            s->regs.dst_pitch = (data & 0x3fc00000) >> 16;
            s->regs.dst_tile = data >> 30;
        }
        break;
    case SRC_Y_X:
        s->regs.src_x = data & 0x3fff;
        s->regs.src_y = (data >> 16) & 0x3fff;
        break;
    case DST_Y_X:
        s->regs.dst_x = data & 0x3fff;
        s->regs.dst_y = (data >> 16) & 0x3fff;
        break;
    case DST_HEIGHT_WIDTH:
        s->regs.dst_width = data & 0x3fff;
        s->regs.dst_height = (data >> 16) & 0x3fff;
        ati_2d_blt(s);
        break;
    case DP_GUI_MASTER_CNTL:
        s->regs.dp_gui_master_cntl = data & 0xf800000f;
        s->regs.dp_datatype = (data & 0x0f00) >> 8 | (data & 0x30f0) << 4 |
                              (data & 0x4000) << 16;
        s->regs.dp_mix = (data & GMC_ROP3_MASK) | (data & 0x7000000) >> 16;

        /*
         * The engine picks the default or SRC/DST_PITCH_OFFSET by these bits.
         * The registers are overwritten with the default here, but the
         * guest's own values are kept and restored when a later operation
         * selects them again without rewriting them: the Mac driver writes
         * the blit source once, and a fill with the bit clear in between made
         * the next blit read from the default (the front buffer itself).
         */
        if (!(data & GMC_SRC_PITCH_OFFSET_CNTL)) {
            if (ati_is_radeon(s) && !s->regs.src_saved) {
                s->regs.saved_src_offset = s->regs.src_offset;
                s->regs.saved_src_pitch = s->regs.src_pitch;
                s->regs.saved_src_tile = s->regs.src_tile;
                s->regs.src_saved = true;
            }
            s->regs.src_offset = s->regs.default_offset;
            s->regs.src_pitch = s->regs.default_pitch;
        } else if (s->regs.src_saved) {
            s->regs.src_offset = s->regs.saved_src_offset;
            s->regs.src_pitch = s->regs.saved_src_pitch;
            s->regs.src_tile = s->regs.saved_src_tile;
            s->regs.src_saved = false;
        }
        if (!(data & GMC_DST_PITCH_OFFSET_CNTL)) {
            if (ati_is_radeon(s) && !s->regs.dst_saved) {
                s->regs.saved_dst_offset = s->regs.dst_offset;
                s->regs.saved_dst_pitch = s->regs.dst_pitch;
                s->regs.saved_dst_tile = s->regs.dst_tile;
                s->regs.dst_saved = true;
            }
            s->regs.dst_offset = s->regs.default_offset;
            s->regs.dst_pitch = s->regs.default_pitch;
        } else if (s->regs.dst_saved) {
            s->regs.dst_offset = s->regs.saved_dst_offset;
            s->regs.dst_pitch = s->regs.saved_dst_pitch;
            s->regs.dst_tile = s->regs.saved_dst_tile;
            s->regs.dst_saved = false;
        }
        if (!(data & GMC_SRC_CLIPPING)) {
            s->regs.src_sc_right = s->regs.default_sc_right;
            s->regs.src_sc_bottom = s->regs.default_sc_bottom;
        }
        if (!(data & GMC_DST_CLIPPING)) {
            s->regs.sc_top = 0;
            s->regs.sc_left = 0;
            s->regs.sc_right = s->regs.default_sc_right;
            s->regs.sc_bottom = s->regs.default_sc_bottom;
        }
        break;
    case DST_WIDTH_X:
        s->regs.dst_x = data & 0x3fff;
        s->regs.dst_width = (data >> 16) & 0x3fff;
        ati_2d_blt(s);
        break;
    case SRC_X_Y:
        s->regs.src_y = data & 0x3fff;
        s->regs.src_x = (data >> 16) & 0x3fff;
        break;
    case DST_X_Y:
        s->regs.dst_y = data & 0x3fff;
        s->regs.dst_x = (data >> 16) & 0x3fff;
        break;
    case DST_WIDTH_HEIGHT:
        s->regs.dst_height = data & 0x3fff;
        s->regs.dst_width = (data >> 16) & 0x3fff;
        ati_2d_blt(s);
        break;
    case DST_HEIGHT_Y:
        s->regs.dst_y = data & 0x3fff;
        s->regs.dst_height = (data >> 16) & 0x3fff;
        break;
    case SRC_OFFSET:
        s->regs.src_saved = false;
            s->regs.src_offset = data & 0xfffffff0;
        break;
    case SRC_PITCH:
        s->regs.src_saved = false;
            s->regs.src_pitch = data & 0x3fff;
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            s->regs.src_tile = (data >> 16) & 1;
        }
        break;
    case DP_BRUSH_BKGD_CLR:
        s->regs.dp_brush_bkgd_clr = data;
        break;
    case DP_BRUSH_FRGD_CLR:
        s->regs.dp_brush_frgd_clr = data;
        break;
    case DP_CNTL:
        s->regs.dp_cntl = data;
        break;
    case DP_SRC_FRGD_CLR:
        s->regs.dp_src_frgd_clr = data;
        break;
    case DP_SRC_BKGD_CLR:
        s->regs.dp_src_bkgd_clr = data;
        break;
    case DP_DATATYPE:
        s->regs.dp_datatype = data & 0xe0070f0f;
        break;
    case DP_MIX:
        s->regs.dp_mix = data & 0x00ff0700;
        break;
    case DP_WRITE_MASK:
        s->regs.dp_write_mask = data;
        break;
    case DEFAULT_OFFSET:
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            s->regs.default_offset = data & 0xfffffff0;
        } else {
            /* Radeon has DEFAULT_PITCH_OFFSET here like DST_PITCH_OFFSET */
            s->regs.default_offset = (data & 0x3fffff) << 10;
            s->regs.default_pitch = (data & 0x3fc00000) >> 16;
            s->regs.default_tile = data >> 30;
        }
        break;
    case DEFAULT_PITCH:
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            s->regs.default_pitch = data & 0x3fff;
            s->regs.default_tile = (data >> 16) & 1;
        }
        break;
    case DEFAULT_SC_BOTTOM_RIGHT:
        s->regs.default_sc_right = data & 0x3fff;
        s->regs.default_sc_bottom = (data >> 16) & 0x3fff;
        break;
    case SC_TOP_LEFT:
        s->regs.sc_left = data & 0x3fff;
        s->regs.sc_top = (data >> 16) & 0x3fff;
        break;
    case SC_LEFT:
        s->regs.sc_left = data & 0x3fff;
        break;
    case SC_TOP:
        s->regs.sc_top = data & 0x3fff;
        break;
    case SC_BOTTOM_RIGHT:
        s->regs.sc_right = data & 0x3fff;
        s->regs.sc_bottom = (data >> 16) & 0x3fff;
        break;
    case SC_RIGHT:
        s->regs.sc_right = data & 0x3fff;
        break;
    case SC_BOTTOM:
        s->regs.sc_bottom = data & 0x3fff;
        break;
    case SRC_SC_BOTTOM_RIGHT:
        s->regs.src_sc_right = data & 0x3fff;
        s->regs.src_sc_bottom = (data >> 16) & 0x3fff;
        break;
    case SRC_SC_RIGHT:
        s->regs.src_sc_right = data & 0x3fff;
        break;
    case SRC_SC_BOTTOM:
        s->regs.src_sc_bottom = data & 0x3fff;
        break;
    case HOST_DATA0:
    case HOST_DATA1:
    case HOST_DATA2:
    case HOST_DATA3:
    case HOST_DATA4:
    case HOST_DATA5:
    case HOST_DATA6:
    case HOST_DATA7:
    case HOST_DATA_LAST:
        ati_host_data_write(s, addr, data);
        break;
    default:
        break;
    }
}

void ati_reg_write(ATIVGAState *s, hwaddr addr, uint32_t data)
{
    if (addr < sizeof(s->regfile)) {
        ati_mm_write_reg(s, addr, data, 4);
    }
}

/*
 * RetroBoot: registers whose handlers take byte/word accesses themselves;
 * every other sub-word access is merged into a full register access, as the
 * hardware does (the Mac OS Radeon driver writes bytes and halves of many
 * registers: MEM_CNTL, SURFACE_CNTL, CRTC_PITCH, MC_FB_LOCATION...).
 */
static bool ati_reg_takes_bytes(hwaddr addr)
{
    switch (addr & ~3ULL) {
    case MM_DATA:
    case BIOS_0_SCRATCH ... BUS_CNTL - 4:
    case CRTC_GEN_CNTL:
    case CRTC_EXT_CNTL:
    case GPIO_VGA_DDC:
    case GPIO_DVI_DDC:
    case GPIO_MONID:
    case PALETTE_INDEX:
    case PALETTE_DATA:
    case CUR_OFFSET:
    case CUR_HORZ_VERT_POSN:
    case CUR_HORZ_VERT_OFF:
    case CUR_CLR0:
    case CUR_CLR1:
    case CLOCK_CNTL_INDEX:
    case CLOCK_CNTL_DATA:
        return true;
    default:
        return false;
    }
}

static hwaddr ati_radeon_alias(hwaddr addr);

static uint64_t ati_mm_read(void *opaque, hwaddr addr, unsigned int size)
{
    ATIVGAState *s = opaque;

    if (ati_is_radeon(s)) {
        addr = ati_radeon_alias(addr);
    }

    if (size < 4 && ati_is_radeon(s) && !ati_reg_takes_bytes(addr)) {
        uint32_t v = ati_mm_read_reg(opaque, addr & ~3ULL, 4);
        return extract32(v, (addr & 3) * BITS_PER_BYTE, size * BITS_PER_BYTE);
    }
    return ati_mm_read_reg(opaque, addr, size);
}

/*
 * Radeon aliases seen from Mac OS's ATI 2D accelerator: the command
 * processor's primary PIO queue port and the HOST_DATA registers also
 * answer 0x2000 higher (0x3000-0x31fc, 0x37c0-0x37e3).
 */
static hwaddr ati_radeon_alias(hwaddr addr)
{
    if ((addr >= 0x3000 && addr < 0x3200) || (addr >= 0x37c0 && addr < 0x37e4)) {
        return addr - 0x2000;
    }
    return addr;
}

static void ati_mm_write(void *opaque, hwaddr addr, uint64_t data,
                         unsigned int size)
{
    ATIVGAState *s = opaque;

    s->accel.mmio_w++;
    if (ati_is_radeon(s)) {
        addr = ati_radeon_alias(addr);
        /* fast path for host data streams (one MMIO write per dword) */
        if (size == 4 && addr >= HOST_DATA0 && addr <= HOST_DATA_LAST &&
            s->host_data.active) {
            ati_host_data_write(s, addr, data);
            return;
        }
    }

    if (size < 4 && ati_is_radeon(s) && !ati_reg_takes_bytes(addr) &&
        addr < sizeof(s->regfile)) {
        /* write-one-to-clear status: the other bytes write zeros */
        uint32_t base = (addr & ~3ULL) == GEN_INT_STATUS ? 0 :
                        s->regfile[addr / 4];
        uint32_t v = deposit32(base, (addr & 3) * BITS_PER_BYTE,
                               size * BITS_PER_BYTE, data);
        ati_mm_write_reg(opaque, addr & ~3ULL, v, 4);
        return;
    }
    ati_mm_write_reg(opaque, addr, data, size);
}

static const MemoryRegionOps ati_mm_ops = {
    .read = ati_mm_read,
    .write = ati_mm_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

/*
 * An 18-byte EDID detailed timing for w x h at 60 Hz, VESA CVT 1.1 reduced
 * blanking: 160-pixel horizontal blank (48 front porch, 32 sync), 3-line
 * vertical front porch, at least 460 us of vertical blank, 0.25 MHz clock
 * steps.  1680x1050 gives the standard 119.00 MHz, 1440x900 88.75 MHz.
 */
static void ati_edid_cvt_rb(uint8_t *d, unsigned w, unsigned h)
{
    const unsigned hb = 160, hfp = 48, hs = 32, vfp = 3;
    unsigned vs = w * 3 == h * 4 ? 4 : w * 9 == h * 16 ? 5 :
                  w * 10 == h * 16 ? 6 : w * 4 == h * 5 ? 7 : 10;
    double hperiod = (1000000.0 / 60 - 460) / h;          /* us */
    unsigned vb = (unsigned)(460 / hperiod) + 1;
    unsigned clk;

    if (vb < vfp + vs + 6) {
        vb = vfp + vs + 6;
    }
    /* in 10 kHz units, rounded down to 0.25 MHz */
    clk = (unsigned)(60.0 * (h + vb) * (w + hb) / 250000) * 25;
    memset(d, 0, 18);
    d[0] = clk & 0xff;
    d[1] = clk >> 8;
    d[2] = w & 0xff;
    d[3] = hb & 0xff;
    d[4] = ((w >> 8) << 4) | (hb >> 8);
    d[5] = h & 0xff;
    d[6] = vb & 0xff;
    d[7] = ((h >> 8) << 4) | (vb >> 8);
    d[8] = hfp;
    d[9] = hs;
    d[10] = ((vfp & 15) << 4) | (vs & 15);
    d[17] = 0x1a;       /* separate sync, +hsync, -vsync */
}

/*
 * Mac OS 9's ATI driver (ATI ROM Xtender, Radeon NDRV) opens in the mode its
 * "ATYA" property names: the preferred configuration it saves when a mode
 * is chosen (cscSavePreferredConfiguration), which a Mac keeps across
 * starts.  Without it the driver opens in its own default, the last of
 * the EDID's established timings in its table (1152x870 here), and Mac OS
 * 9 changed size twice during every boot: from the firmware's mode to
 * that default, then to the user's.  OpenBIOS publishes this record (fw_cfg
 * etc/ati/ATYA) so the driver keeps the firmware's mode, the -g size, until
 * Mac OS restores the user's, as it does with QEMU's VGA driver.
 *
 * Layout, from the driver's code (save at 0x66d4, open at 0xc00-0xe70,
 * detailed timing restore at 0x3794):
 *   0  u16  display mode ID: 0x73, the first programmable (detailed) slot
 *   4  u16  depth mode: 128 = 8, 129 = 16, 130 = 32 bits per pixel
 *   7  u8   checksum of the monitor's EDID (byte 127): a record saved for
 *           another monitor is ignored
 *   8  u16  pixel clock, 10 kHz units
 *  10  u16  h active, h total, h sync offset, h sync width,
 *  18       v active, v total, v sync offset, v sync width
 *  30  u8   refresh rate, Hz
 *  31  u8   sync polarity: bit 0 +hsync, bit 1 +vsync
 * The timing is the VESA CVT reduced-blanking one the EDID's detailed
 * timings use, read back the way the driver reads a detailed timing.
 */
static void ati_r100_publish_boot_mode(ATIVGAState *s)
{
    static bool published;
    FWCfgState *fw_cfg = fw_cfg_find();
    uint8_t dtd[18], *atya;
    unsigned w = graphic_width, h = graphic_height;
    unsigned clk, ha, hb, va, vb, ht, vt;

    if (published || !fw_cfg || !w || !h) {
        return;
    }
    ati_edid_cvt_rb(dtd, w, h);
    clk = dtd[0] | dtd[1] << 8;
    ha = dtd[2] | (dtd[4] >> 4) << 8;
    hb = dtd[3] | (dtd[4] & 15) << 8;
    va = dtd[5] | (dtd[7] >> 4) << 8;
    vb = dtd[6] | (dtd[7] & 15) << 8;
    ht = ha + hb;
    vt = va + vb;

    atya = g_malloc0(32);
    stw_be_p(atya + 0, 0x73);
    stw_be_p(atya + 4, graphic_depth == 8 ? 128 : graphic_depth <= 16 ? 129 : 130);
    atya[7] = s->i2cddc.edid_blob[127];
    stw_be_p(atya + 8, clk);
    stw_be_p(atya + 10, ha);
    stw_be_p(atya + 12, ht);
    stw_be_p(atya + 14, dtd[8] | ((dtd[11] >> 6) & 3) << 8);
    stw_be_p(atya + 16, dtd[9] | ((dtd[11] >> 4) & 3) << 8);
    stw_be_p(atya + 18, va);
    stw_be_p(atya + 20, vt);
    stw_be_p(atya + 22, (dtd[10] >> 4) | ((dtd[11] >> 2) & 3) << 4);
    stw_be_p(atya + 24, (dtd[10] & 15) | (dtd[11] & 3) << 4);
    atya[30] = ((uint64_t)clk * 100000 / vt / ht + 5) / 10;
    atya[31] = (dtd[17] & 2 ? 1 : 0) | (dtd[17] & 4 ? 2 : 0);
    fw_cfg_add_file(fw_cfg, "etc/ati/ATYA", atya, 32);
    published = true;
}

static void ati_vga_realize(PCIDevice *dev, Error **errp)
{
    ATIVGAState *s = ATI_VGA(dev);
    VGACommonState *vga = &s->vga;
    I2CBus *i2cbus;

#ifndef CONFIG_PIXMAN
    if (s->use_pixman != 0) {
        warn_report("x-pixman != 0, not effective without PIXMAN");
    }
#endif

    if (s->model) {
        int i;
        for (i = 0; i < ARRAY_SIZE(ati_model_aliases); i++) {
            if (!strcmp(s->model, ati_model_aliases[i].name)) {
                s->dev_id = ati_model_aliases[i].dev_id;
                break;
            }
        }
        if (i >= ARRAY_SIZE(ati_model_aliases)) {
            warn_report("Unknown ATI VGA model name, "
                        "using default rage128p");
        }
    }
    if (s->dev_id != PCI_DEVICE_ID_ATI_RAGE128_PF &&
        s->dev_id != PCI_DEVICE_ID_ATI_RADEON_QY &&
        s->dev_id != PCI_DEVICE_ID_ATI_RADEON_QD) {
        error_setg(errp, "Unknown ATI VGA device id, "
                   "only 0x5046, 0x5159 and 0x5144 are supported");
        return;
    }
    pci_set_word(dev->config + PCI_DEVICE_ID, s->dev_id);

    if (ati_is_radeon(s) &&
        s->vga.vram_size_mb < 16) {
        warn_report("Too small video memory for device id");
        s->vga.vram_size_mb = 16;
    }

    /* init vga bits */
    if (!vga_common_init(vga, OBJECT(s), errp)) {
        return;
    }
    vga_init(vga, OBJECT(s), pci_address_space(dev),
             pci_address_space_io(dev), true);
    ati_base_ops = s->vga.hw_ops;
    ati_vga_hw_ops = *ati_base_ops;
    ati_vga_hw_ops.gfx_update = ati_vga_gfx_update;
    s->vga.hw_ops = &ati_vga_hw_ops;
    vga->con = qemu_graphic_console_create(DEVICE(s), 0, s->vga.hw_ops, vga);
    if (s->cursor_guest_mode) {
        vga->cursor_invalidate = ati_cursor_invalidate;
        vga->cursor_draw_line = ati_cursor_draw_line;
    }

    /* ddc, edid */
    i2cbus = i2c_init_bus(DEVICE(s), "ati-vga.ddc");
    bitbang_i2c_init(&s->bbi2c, i2cbus);
    i2c_slave_set_address(I2C_SLAVE(&s->i2cddc), 0x50);
    /*
     * RetroBoot: i2c-ddc builds its EDID when the object is created, before
     * this device's xres/yres/xmax/ymax/refresh_rate properties are set, so
     * they never reached the monitor and it always reported 1280x800.  Build
     * it again with them: the detailed timing becomes the size asked for,
     * and Mac OS's ATI driver offers that size as a display mode.
     */
    qemu_edid_generate(s->i2cddc.edid_blob, sizeof(s->i2cddc.edid_blob),
                       &s->i2cddc.edid_info);
    if (ati_is_radeon(s)) {
        /*
         * A CRT on the VGA port: analog video input (0.7 V, separate and
         * composite sync, sync on green) and an RGB colour display.  With a
         * digital EDID on DVI, Mac OS's ATI driver takes its flat-panel
         * (TMDS) path, which this model does not emulate: non-standard sizes
         * such as 1512x948 hung the boot or showed a strip a few lines high.
         */
        uint8_t *e = s->i2cddc.edid_blob;
        unsigned sum = 0;

        e[20] = 0x0e;
        e[24] = (e[24] & ~0x18) | 0x08;
        /*
         * Detailed timings in VESA CVT reduced blanking, which is what Mac
         * OS 9 saves a chosen mode as: the preferred size (QEMU's generic
         * timing for it was not one the driver matched to a saved mode, so
         * a guest set to the host size fell back to 1152x870 at boot), a
         * smaller size of its shape, and 1680x1050, in the preferred,
         * established-timings-III and name slots (the last two unused by the
         * driver), so Monitors offers a mode that fills the host screen at
         * more than one size plus the common 16:10 one.  ATI's 2001 driver
         * reads standard-timing aspect 00 as 1:1, not 16:10, so standard
         * timings cannot carry them.  Where 1680x1050 is the preferred size
         * or doesn't fit in it, the name slot gets another size of the
         * preferred size's shape.
         */
        {
            static const uint16_t permille[2] = { 868, 759 };
            static const unsigned slot[2] = { 72, 108 };
            uint32_t pw = s->i2cddc.edid_info.prefx;
            uint32_t ph = s->i2cddc.edid_info.prefy;

            ati_edid_cvt_rb(e + 54, pw, ph);
            for (int k = 0; k < ARRAY_SIZE(permille); k++) {
                /* whole 8-pixel characters wide, even height, same shape */
                uint32_t w = (pw * permille[k] / 1000) & ~7u;
                uint32_t h = ((w * ph + pw / 2) / pw) & ~1u;

                if (k == 1 && pw >= 1680 && ph >= 1050 &&
                    (pw != 1680 || ph != 1050)) {
                    w = 1680;
                    h = 1050;
                }
                if (w >= 640 && h >= 480) {
                    ati_edid_cvt_rb(e + slot[k], w, h);
                }
            }
        }
        for (int i = 0; i < 127; i++) {
            sum += e[i];
        }
        e[127] = (uint8_t)(-sum);
        if (s->dev_id == PCI_DEVICE_ID_ATI_RADEON_QD) {
            ati_r100_publish_boot_mode(s);
        }
    }
    qdev_realize(DEVICE(&s->i2cddc), BUS(i2cbus), &error_abort);

    /* mmio register space */
    memory_region_init_io(&s->mm, OBJECT(s), &ati_mm_ops, s,
                          "ati.mmregs", 0x4000);
    /* io space is alias to beginning of mmregs */
    memory_region_init_alias(&s->io, OBJECT(s), "ati.io", &s->mm, 0, 0x100);

    /*
     * The framebuffer is at the beginning of the linear aperture. For
     * Rage128 the upper half of the aperture is reserved for an AGP
     * window (which we do not emulate.)
     */
    if (!s->linear_aper_sz) {
        if (s->dev_id == PCI_DEVICE_ID_ATI_RAGE128_PF) {
            s->linear_aper_sz = ATI_RAGE128_LINEAR_APER_SIZE;
        } else if (s->dev_id == PCI_DEVICE_ID_ATI_RADEON_QD) {
            /*
             * Two apertures, each the size of VRAM (32 MB on the Radeon Mac
             * Edition), so the BAR fits mac99's 256 MB PCI hole next to the
             * register BAR.
             */
            s->linear_aper_sz = MAX(2 * s->vga.vram_size, 16 * MiB);
        } else {
            s->linear_aper_sz = ATI_R100_LINEAR_APER_SIZE;
        }
    }
    if (s->linear_aper_sz > 256 * MiB) {
        error_setg(errp, "x-linear-aper-size is too large (maximum 256 MiB)");
        return;
    }
    if (s->linear_aper_sz < 16 * MiB) {
        error_setg(errp, "x-linear-aper-size is too small (minimum 16 MiB)");
        return;
    }
    memory_region_init(&s->linear_aper, OBJECT(dev), "ati-linear-aperture0",
                       s->linear_aper_sz);
    memory_region_add_subregion(&s->linear_aper, 0, &vga->vram);
    if (s->dev_id == PCI_DEVICE_ID_ATI_RADEON_QD &&
        s->linear_aper_sz >= 2 * vga->vram_size) {
        /* aperture 1: the same VRAM (byte swapping per aperture is not
         * modelled; the CPU view stays big-endian as programmed) */
        memory_region_init_alias(&s->linear_aper1, OBJECT(dev),
                                 "ati-linear-aperture1", &vga->vram, 0,
                                 vga->vram_size);
        memory_region_add_subregion(&s->linear_aper, s->linear_aper_sz / 2,
                                    &s->linear_aper1);
    }

    pci_register_bar(dev, 0, PCI_BASE_ADDRESS_MEM_PREFETCH, &s->linear_aper);
    pci_register_bar(dev, 1, PCI_BASE_ADDRESS_SPACE_IO, &s->io);
    pci_register_bar(dev, 2, PCI_BASE_ADDRESS_SPACE_MEMORY, &s->mm);

    /* most interrupts are not yet emulated but MacOS needs at least VBlank */
    dev->config[PCI_INTERRUPT_PIN] = 1;
    timer_init_ns(&s->vblank_timer, QEMU_CLOCK_VIRTUAL, ati_vga_vblank_irq, s);
    if (ati_is_radeon(s)) {
        ati_3d_init(s);
    }
}

static void ati_vga_reset(DeviceState *dev)
{
    ATIVGAState *s = ATI_VGA(dev);

    timer_del(&s->vblank_timer);
    ati_vga_update_irq(s);

    /* reset vga */
    vga_common_reset(&s->vga);
    s->mode = VGA_MODE;
    /*
     * A reset puts the card's registers back to their power-on state (zero:
     * the device starts out zeroed and nothing presets them), as a PCI
     * reset does on a real Radeon.  They used to keep the last session's
     * values, so after a restart (Mac OS's Restart, a bomb) the CRTC came
     * back in extended mode before the firmware programmed it, the
     * firmware's palette writes counted as a gamma ramp (lut_loaded), and
     * OpenBIOS's screen and the Happy Mac showed wrong colours.
     */
    memset(&s->regs, 0, sizeof(s->regs));
    memset(s->regfile, 0, sizeof(s->regfile));
    s->scan_bpp = 0;
    s->scan_stride = 0;
    s->scan_w = 0;
    s->scan_h = 0;
    s->lut_loaded = false;
    s->lut_applied = false;

    s->host_data.active = false;
    s->host_data.next = 0;
    s->host_data.row = 0;
    s->host_data.col = 0;
    ati_cp_reset(s);
    if (ati_is_radeon(s)) {
        ati_3d_tex_reset(s);
        /* The classic Mac OpenGL driver polls the idle-clean mask during
         * glFinish. Hand off an idle engine with both cache-clean waits
         * selected; a zero mask makes every finish reach its retry timeout. */
        s->regfile[WAIT_UNTIL / 4] = BIT(16) | BIT(17);
    }
}

static void ati_vga_exit(PCIDevice *dev)
{
    ATIVGAState *s = ATI_VGA(dev);

    timer_del(&s->vblank_timer);
    if (ati_is_radeon(s)) {
        ati_3d_exit(s);
    }
    qemu_graphic_console_close(s->vga.con);
}

static const Property ati_vga_properties[] = {
    DEFINE_PROP_UINT32("vgamem_mb", ATIVGAState, vga.vram_size_mb, 16),
    DEFINE_PROP_STRING("model", ATIVGAState, model),
    DEFINE_PROP_BOOL("x-wait-until-idle", ATIVGAState, wait_until_idle, true),
    DEFINE_PROP_BOOL("x-2d-sync-range", ATIVGAState, sync2d_range, true),
    DEFINE_PROP_BOOL("x-track-retire", ATIVGAState, track_retire, true),
    DEFINE_PROP_BOOL("x-gl-present", ATIVGAState, gl_present, true),
    DEFINE_PROP_BOOL("x-lazy-readback", ATIVGAState, lazy_readback, true),
    DEFINE_PROP_UINT16("x-device-id", ATIVGAState, dev_id,
                       PCI_DEVICE_ID_ATI_RAGE128_PF),
    DEFINE_PROP_BOOL("guest_hwcursor", ATIVGAState, cursor_guest_mode, false),
    /* this is a debug option, prefer PROP_UINT over PROP_BIT for simplicity */
    DEFINE_PROP_UINT8("x-pixman", ATIVGAState, use_pixman, DEFAULT_X_PIXMAN),
    DEFINE_PROP_UINT64("x-linear-aper-size", ATIVGAState, linear_aper_sz, 0),
    DEFINE_PROP_UINT32("x-debug", ATIVGAState, debug, 0),
    DEFINE_PROP_UINT32("x-vblank-hz", ATIVGAState, vblank_hz, 60),
    DEFINE_PROP_BOOL("x-tex-alpha", ATIVGAState, tex_alpha, true),
    DEFINE_EDID_PROPERTIES(ATIVGAState, i2cddc.edid_info),
};

static void ati_vga_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, ati_vga_reset);
    device_class_set_props(dc, ati_vga_properties);
    dc->hotpluggable = false;
    set_bit(DEVICE_CATEGORY_DISPLAY, dc->categories);

    k->class_id = PCI_CLASS_DISPLAY_VGA;
    k->vendor_id = PCI_VENDOR_ID_ATI;
    k->device_id = PCI_DEVICE_ID_ATI_RAGE128_PF;
    k->romfile = "vgabios-ati.bin";
    k->realize = ati_vga_realize;
    k->exit = ati_vga_exit;
}

/* RetroBoot: acceleration counters, evidence that the engines are used */
static char *ati_get_accel_stats(Object *o, Error **errp)
{
    ATIVGAState *s = ATI_VGA(o);

    return g_strdup_printf("ops2d=%" PRIu64 " pixels2d=%" PRIu64
                           " packets2d=%" PRIu64 " packets3=%" PRIu64
                           " mmio_w=%" PRIu64 " hostdata_dw=%" PRIu64
                           " pio_dw=%" PRIu64 " ring_dw=%" PRIu64
                           " ib_dw=%" PRIu64 " vblanks=%" PRIu64 " %s",
                           s->accel.ops2d, s->accel.pixels2d,
                           s->accel.packets2d, s->cp.packets3,
                           s->accel.mmio_w, s->accel.hd_dw, s->accel.pio_dw,
                           s->accel.ring_dw, s->accel.ib_dw, s->accel.vblanks,
                           s->r3d ? ati_3d_stats(s) : "");
}

/* ClassicMac: the host GL renderer the 3D engine uses ("" when 3D is off) */
static char *ati_get_gl_renderer(Object *o, Error **errp)
{
    ATIVGAState *s = ATI_VGA(o);

    return g_strdup(ati_3d_gl_info(s));
}

static void ati_vga_init(Object *o)
{
    ATIVGAState *s = ATI_VGA(o);

    object_property_add_str(o, "x-accel-stats", ati_get_accel_stats, NULL);
    object_property_add_str(o, "x-gl-renderer", ati_get_gl_renderer, NULL);

    object_initialize_child(o, "edid", &s->i2cddc, TYPE_I2CDDC);
    object_property_set_description(o, "x-pixman", "Use pixman for: "
                                    "1: fill, 2: blit");
}

static const TypeInfo ati_vga_info = {
    .name = TYPE_ATI_VGA,
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(ATIVGAState),
    .class_init = ati_vga_class_init,
    .instance_init = ati_vga_init,
    .interfaces = (const InterfaceInfo[]) {
          { INTERFACE_CONVENTIONAL_PCI_DEVICE },
          { },
    },
};

static void ati_vga_register_types(void)
{
    type_register_static(&ati_vga_info);
}

type_init(ati_vga_register_types)
