/*
 * Derived from VirtualIntelMac 2.3.3 (Source/vendor/qemu, MIT; the vendored
 * QEMU is GPL-2.0-or-later). Ported to the QEMU 10.0 tree: only header paths
 * differ, and the PassthroughVideo sources are found through an include path
 * (-I <hvdbt_engine>/../PassthroughVideo, set in meson.build) instead of a
 * relative path into the VirtualIntelMac source tree.
 */
/* Direct ring-3 CPUID hypercall video server inside QEMU (macOS host).
 *
 * Bridges guest VideoToolbox codecs directly to the host Mac's Apple Silicon /
 * Intel VideoToolbox Media Engine via guest RAM DMA (zero virtio-serial, zero
 * SLiRP TCP, zero guest-video-relay hop, works inside any macOS App Sandbox).
 */

#include "qemu/osdep.h"
#include "vim-video-hc.h"

#ifdef __APPLE__

#include "cpu.h"
#include "system/memory.h"
#include "system/address-spaces.h"
#include "system/ram_addr.h"
#include "qemu/rcu.h"

#include <pthread.h>
#include <stdlib.h>
#include <string.h>

#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wunused-function"
#pragma clang diagnostic ignored "-Wdeprecated-declarations"
#pragma clang diagnostic ignored "-Wshadow"
#pragma clang diagnostic ignored "-Wstrict-prototypes"
#pragma clang diagnostic ignored "-Wmissing-prototypes"
#define VIM_VIDEO_HOST_STANDALONE 1
#include "passthrough-video-host.c"
#include "passthrough-video-hc.h"
#pragma clang diagnostic pop

#define VIM_VIDEO_HC_MAX_CLIENTS 64

struct VIMVideoHcClient {
    uint64_t token;
    pthread_mutex_t lock;
    struct VIMVideoHostState host;
    struct VIMVideoResp pending_resp;
    unsigned char *pending_out;
    bool has_pending;
    bool in_use;
};

static pthread_mutex_t g_hc_table_lock = PTHREAD_MUTEX_INITIALIZER;
static struct VIMVideoHcClient g_hc_clients[VIM_VIDEO_HC_MAX_CLIENTS];
static uint64_t g_hc_next_token = 1;
static pthread_once_t g_hc_init_once = PTHREAD_ONCE_INIT;

static void vim_video_hc_init_table(void)
{
    for (int i = 0; i < VIM_VIDEO_HC_MAX_CLIENTS; ++i) {
        pthread_mutex_init(&g_hc_clients[i].lock, NULL);
        g_hc_clients[i].in_use = false;
        g_hc_clients[i].token = 0;
    }
}

/* Read an 8-byte guest physical value strictly from RAM (never MMIO). */
static bool vim_hc_read_phys_u64(uint64_t gpa, uint64_t *val_out)
{
    hwaddr xlat = 0;
    hwaddr plen = 8;
    MemoryRegion *mr;
    bool ok = false;

    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(&address_space_memory, gpa, &xlat, &plen,
                                 false, MEMTXATTRS_UNSPECIFIED);
    if (mr && memory_region_is_ram(mr) && plen >= 8) {
        const uint8_t *ptr = qemu_map_ram_ptr(mr->ram_block, xlat);
        if (ptr) {
            memcpy(val_out, ptr, 8);
            ok = true;
        }
    }
    return ok;
}

static bool vim_hc_read_phys_u32(uint64_t gpa, uint32_t *val_out)
{
    hwaddr xlat = 0;
    hwaddr plen = 4;
    MemoryRegion *mr;
    bool ok = false;

    RCU_READ_LOCK_GUARD();
    mr = address_space_translate(&address_space_memory, gpa, &xlat, &plen,
                                 false, MEMTXATTRS_UNSPECIFIED);
    if (mr && memory_region_is_ram(mr) && plen >= 4) {
        const uint8_t *ptr = qemu_map_ram_ptr(mr->ram_block, xlat);
        if (ptr) {
            memcpy(val_out, ptr, 4);
            ok = true;
        }
    }
    return ok;
}

/* Walk guest x86 page tables using the calling vCPU's live CR3/CR0/CR4/EFER/CPL.
 * Enforces P (present), U/S (user access when cpl == 3), and R/W (when is_write).
 * Returns false if not mapped or permission denied (caller returns EFAULT). */
static bool vim_hc_walk_va(uint64_t va, uint64_t cr3, uint64_t cr0, uint64_t cr4,
                           uint64_t efer, uint32_t cpl, bool is_write,
                           uint64_t *gpa_out, uint64_t *page_rem_out)
{
    const bool user = (cpl == 3);
    const bool wp = (cr0 & (1ULL << 16)) != 0;
    const bool need_w = is_write && (user || wp);

    /* Paging disabled: identity map (real/flat mode). */
    if (!(cr0 & (1ULL << 31))) {
        *gpa_out = va;
        *page_rem_out = 4096ULL - (va & 0xfffULL);
        return true;
    }

    /* 4-level IA-32e paging (64-bit & 32-bit compat under 64-bit macOS kernel). */
    if ((efer & (1ULL << 8)) && (cr4 & (1ULL << 5))) {
        /* Reject non-canonical 48-bit addresses. */
        int64_t sval = (int64_t)(va << 16) >> 16;
        if ((uint64_t)sval != va) {
            return false;
        }
        uint64_t pml4_gpa = (cr3 & 0x000ffffffffff000ULL) + (((va >> 39) & 0x1ffULL) << 3);
        uint64_t e;
        if (!vim_hc_read_phys_u64(pml4_gpa, &e)) return false;
        if (!(e & 1ULL)) return false;
        if (user && !(e & 4ULL)) return false;
        if (need_w && !(e & 2ULL)) return false;

        uint64_t pdpt_gpa = (e & 0x000ffffffffff000ULL) + (((va >> 30) & 0x1ffULL) << 3);
        if (!vim_hc_read_phys_u64(pdpt_gpa, &e)) return false;
        if (!(e & 1ULL)) return false;
        if (user && !(e & 4ULL)) return false;
        if (need_w && !(e & 2ULL)) return false;
        if (e & (1ULL << 7)) { /* 1 GB page */
            uint64_t off = va & ((1ULL << 30) - 1);
            *gpa_out = (e & 0x000fffffc0000000ULL) + off;
            *page_rem_out = (1ULL << 30) - off;
            return true;
        }

        uint64_t pd_gpa = (e & 0x000ffffffffff000ULL) + (((va >> 21) & 0x1ffULL) << 3);
        if (!vim_hc_read_phys_u64(pd_gpa, &e)) return false;
        if (!(e & 1ULL)) return false;
        if (user && !(e & 4ULL)) return false;
        if (need_w && !(e & 2ULL)) return false;
        if (e & (1ULL << 7)) { /* 2 MB page */
            uint64_t off = va & ((1ULL << 21) - 1);
            *gpa_out = (e & 0x000fffffffe00000ULL) + off;
            *page_rem_out = (1ULL << 21) - off;
            return true;
        }

        uint64_t pt_gpa = (e & 0x000ffffffffff000ULL) + (((va >> 12) & 0x1ffULL) << 3);
        if (!vim_hc_read_phys_u64(pt_gpa, &e)) return false;
        if (!(e & 1ULL)) return false;
        if (user && !(e & 4ULL)) return false;
        if (need_w && !(e & 2ULL)) return false;
        uint64_t off = va & 0xfffULL;
        *gpa_out = (e & 0x000ffffffffff000ULL) + off;
        *page_rem_out = 4096ULL - off;
        return true;
    }

    /* 32-bit PAE paging. */
    if (cr4 & (1ULL << 5)) {
        uint32_t va32 = (uint32_t)va;
        uint64_t pdpt_gpa = (cr3 & 0xffffffe0ULL) + (((uint64_t)(va32 >> 30) & 3ULL) << 3);
        uint64_t e;
        if (!vim_hc_read_phys_u64(pdpt_gpa, &e)) return false;
        if (!(e & 1ULL)) return false;

        uint64_t pd_gpa = (e & 0x000ffffffffff000ULL) + (((uint64_t)(va32 >> 21) & 0x1ffULL) << 3);
        if (!vim_hc_read_phys_u64(pd_gpa, &e)) return false;
        if (!(e & 1ULL)) return false;
        if (user && !(e & 4ULL)) return false;
        if (need_w && !(e & 2ULL)) return false;
        if (e & (1ULL << 7)) {
            uint64_t off = va32 & ((1ULL << 21) - 1);
            *gpa_out = (e & 0x000fffffffe00000ULL) + off;
            *page_rem_out = (1ULL << 21) - off;
            return true;
        }

        uint64_t pt_gpa = (e & 0x000ffffffffff000ULL) + (((uint64_t)(va32 >> 12) & 0x1ffULL) << 3);
        if (!vim_hc_read_phys_u64(pt_gpa, &e)) return false;
        if (!(e & 1ULL)) return false;
        if (user && !(e & 4ULL)) return false;
        if (need_w && !(e & 2ULL)) return false;
        uint64_t off = va32 & 0xfffULL;
        *gpa_out = (e & 0x000ffffffffff000ULL) + off;
        *page_rem_out = 4096ULL - off;
        return true;
    }

    /* Legacy 32-bit 2-level paging. */
    {
        uint32_t va32 = (uint32_t)va;
        uint64_t pd_gpa = (cr3 & 0xfffff000ULL) + (((uint64_t)(va32 >> 22) & 0x3ffULL) << 2);
        uint32_t e;
        if (!vim_hc_read_phys_u32(pd_gpa, &e)) return false;
        if (!(e & 1u)) return false;
        if (user && !(e & 4u)) return false;
        if (need_w && !(e & 2u)) return false;
        if ((cr4 & (1ULL << 4)) && (e & (1u << 7))) { /* 4 MB page */
            uint64_t off = va32 & ((1ULL << 22) - 1);
            *gpa_out = ((uint64_t)(e & 0xffc00000u)) + off;
            *page_rem_out = (1ULL << 22) - off;
            return true;
        }

        uint64_t pt_gpa = ((uint64_t)(e & 0xfffff000u)) + (((uint64_t)(va32 >> 12) & 0x3ffULL) << 2);
        if (!vim_hc_read_phys_u32(pt_gpa, &e)) return false;
        if (!(e & 1u)) return false;
        if (user && !(e & 4u)) return false;
        if (need_w && !(e & 2u)) return false;
        uint64_t off = va32 & 0xfffULL;
        *gpa_out = ((uint64_t)(e & 0xfffff000u)) + off;
        *page_rem_out = 4096ULL - off;
        return true;
    }
}

static bool vim_hc_copy_guest(uint64_t va, void *host_buf, size_t len, bool is_write,
                              uint64_t cr3, uint64_t cr0, uint64_t cr4,
                              uint64_t efer, uint32_t cpl)
{
    uint8_t *h = (uint8_t *)host_buf;
    size_t done = 0;
    const bool long_mode = (cr0 & (1ULL << 31)) && (efer & (1ULL << 8)) && (cr4 & (1ULL << 5));
    const bool user = (cpl == 3);
    const bool need_w = is_write && (user || ((cr0 & (1ULL << 16)) != 0));
    uint64_t cached_pd_tag = ~0ULL;
    const uint64_t *cached_pt = NULL;

    RCU_READ_LOCK_GUARD();
    while (done < len) {
        uint64_t cur_va = va + done;
        uint64_t gpa = 0, page_rem = 0;

        /* Fast 4-level IA-32e PT-page cache: 1 PT page covers 512 contiguous 4 KB
         * pages (2 MB), cutting 24,300 page-table lookups per 4K 10-bit frame to ~12. */
        if (long_mode) {
            uint64_t pd_tag = cur_va >> 21;
            if (pd_tag == cached_pd_tag && cached_pt) {
                uint64_t pte = cached_pt[(cur_va >> 12) & 0x1ffULL];
                if (!(pte & 1ULL) || (user && !(pte & 4ULL)) || (need_w && !(pte & 2ULL))) {
                    return false;
                }
                uint64_t off = cur_va & 0xfffULL;
                gpa = (pte & 0x000ffffffffff000ULL) + off;
                page_rem = 4096ULL - off;
            } else {
                cached_pd_tag = ~0ULL;
                cached_pt = NULL;
                int64_t sval = (int64_t)(cur_va << 16) >> 16;
                if ((uint64_t)sval != cur_va) return false;
                uint64_t e;
                if (!vim_hc_read_phys_u64((cr3 & 0x000ffffffffff000ULL) + (((cur_va >> 39) & 0x1ffULL) << 3), &e) ||
                    !(e & 1ULL) || (user && !(e & 4ULL)) || (need_w && !(e & 2ULL))) return false;
                if (!vim_hc_read_phys_u64((e & 0x000ffffffffff000ULL) + (((cur_va >> 30) & 0x1ffULL) << 3), &e) ||
                    !(e & 1ULL) || (user && !(e & 4ULL)) || (need_w && !(e & 2ULL))) return false;
                if (e & (1ULL << 7)) {
                    uint64_t off = cur_va & ((1ULL << 30) - 1);
                    gpa = (e & 0x000fffffc0000000ULL) + off;
                    page_rem = (1ULL << 30) - off;
                } else {
                    if (!vim_hc_read_phys_u64((e & 0x000ffffffffff000ULL) + (((cur_va >> 21) & 0x1ffULL) << 3), &e) ||
                        !(e & 1ULL) || (user && !(e & 4ULL)) || (need_w && !(e & 2ULL))) return false;
                    if (e & (1ULL << 7)) {
                        uint64_t off = cur_va & ((1ULL << 21) - 1);
                        gpa = (e & 0x000fffffffe00000ULL) + off;
                        page_rem = (1ULL << 21) - off;
                    } else {
                        uint64_t pt_base = e & 0x000ffffffffff000ULL;
                        hwaddr pt_xlat = 0, pt_plen = 4096;
                        MemoryRegion *pt_mr = address_space_translate(&address_space_memory, pt_base,
                                                                      &pt_xlat, &pt_plen, false,
                                                                      MEMTXATTRS_UNSPECIFIED);
                        if (!pt_mr || !memory_region_is_ram(pt_mr) || pt_plen < 4096) return false;
                        const uint64_t *pt_ptr = (const uint64_t *)qemu_map_ram_ptr(pt_mr->ram_block, pt_xlat);
                        if (!pt_ptr) return false;
                        cached_pd_tag = pd_tag;
                        cached_pt = pt_ptr;
                        uint64_t pte = pt_ptr[(cur_va >> 12) & 0x1ffULL];
                        if (!(pte & 1ULL) || (user && !(pte & 4ULL)) || (need_w && !(pte & 2ULL))) return false;
                        uint64_t off = cur_va & 0xfffULL;
                        gpa = (pte & 0x000ffffffffff000ULL) + off;
                        page_rem = 4096ULL - off;
                    }
                }
            }
        } else if (!vim_hc_walk_va(cur_va, cr3, cr0, cr4, efer, cpl, is_write,
                                   &gpa, &page_rem)) {
            return false;
        }
        size_t want = len - done;
        if (want > page_rem) {
            want = (size_t)page_rem;
        }
        hwaddr xlat = 0;
        hwaddr plen = want;
        MemoryRegion *mr = address_space_translate(&address_space_memory, gpa,
                                                   &xlat, &plen, is_write,
                                                   MEMTXATTRS_UNSPECIFIED);
        if (!mr || !memory_region_is_ram(mr) || (is_write && memory_region_is_rom(mr)) || plen == 0) {
            return false;
        }
        if (plen < want) {
            want = (size_t)plen;
        }
        uint8_t *ptr = qemu_map_ram_ptr(mr->ram_block, xlat);
        if (!ptr) {
            return false;
        }
        if (is_write) {
            memcpy(ptr, h + done, want);
        } else {
            memcpy(h + done, ptr, want);
        }
        done += want;
    }
    return true;
}

struct VIMHcDirectCtx {
    struct VIMVideoDirectTarget target;
    uint64_t cr3, cr0, cr4, efer;
    uint32_t cpl;
};

static int vim_hc_direct_copy_pb(void *opaque, CVPixelBufferRef pb,
                                 const struct VIMVideoDecodedFrameHdr *hdr)
{
    struct VIMHcDirectCtx *ctx = (struct VIMHcDirectCtx *)opaque;
    if (!ctx || !pb || !hdr) return 0;
    if (hdr->width != ctx->target.width ||
        hdr->height != ctx->target.height ||
        hdr->pixel_format != ctx->target.pixfmt ||
        hdr->plane_count != ctx->target.plane_count ||
        hdr->plane_count == 0 || hdr->plane_count > 2) {
        return 0;
    }

    if (CVPixelBufferIsPlanar(pb)) {
        for (uint32_t p = 0; p < hdr->plane_count; ++p) {
            const uint8_t *src = (const uint8_t *)CVPixelBufferGetBaseAddressOfPlane(pb, p);
            size_t sbpr = CVPixelBufferGetBytesPerRowOfPlane(pb, p);
            uint64_t dst_va = ctx->target.plane_va[p];
            size_t dbpr = ctx->target.plane_bpr[p];
            uint32_t ph = hdr->plane_height[p];
            size_t row_w = hdr->plane_stride[p];
            if (!src || !dst_va || ph > ctx->target.plane_height[p] || row_w > dbpr || row_w > sbpr) {
                return 0;
            }
            if (sbpr == dbpr && row_w == dbpr) {
                if (!vim_hc_copy_guest(dst_va, (void *)src, dbpr * (size_t)ph, true,
                                       ctx->cr3, ctx->cr0, ctx->cr4, ctx->efer, ctx->cpl)) {
                    return 0;
                }
            } else {
                for (uint32_t y = 0; y < ph; ++y) {
                    if (!vim_hc_copy_guest(dst_va + (uint64_t)y * dbpr,
                                           (void *)(src + (size_t)y * sbpr), row_w, true,
                                           ctx->cr3, ctx->cr0, ctx->cr4, ctx->efer, ctx->cpl)) {
                        return 0;
                    }
                }
            }
        }
        return 1;
    } else {
        const uint8_t *src = (const uint8_t *)CVPixelBufferGetBaseAddress(pb);
        size_t sbpr = CVPixelBufferGetBytesPerRow(pb);
        uint64_t dst_va = ctx->target.plane_va[0];
        size_t dbpr = ctx->target.plane_bpr[0];
        size_t row_w = hdr->plane_stride[0];
        if (!src || !dst_va || hdr->height > ctx->target.plane_height[0] || row_w > dbpr || row_w > sbpr) {
            return 0;
        }
        if (sbpr == dbpr && row_w == dbpr) {
            return vim_hc_copy_guest(dst_va, (void *)src, dbpr * (size_t)hdr->height, true,
                                     ctx->cr3, ctx->cr0, ctx->cr4, ctx->efer, ctx->cpl) ? 1 : 0;
        }
        for (uint32_t y = 0; y < hdr->height; ++y) {
            if (!vim_hc_copy_guest(dst_va + (uint64_t)y * dbpr,
                                   (void *)(src + (size_t)y * sbpr), row_w, true,
                                   ctx->cr3, ctx->cr0, ctx->cr4, ctx->efer, ctx->cpl)) {
                return 0;
            }
        }
        return 1;
    }
}

static struct VIMVideoHcClient *vim_hc_alloc_client(uint64_t *token_out)
{
    pthread_once(&g_hc_init_once, vim_video_hc_init_table);
    pthread_mutex_lock(&g_hc_table_lock);
    for (int i = 0; i < VIM_VIDEO_HC_MAX_CLIENTS; ++i) {
        if (!g_hc_clients[i].in_use) {
            uint64_t tok = g_hc_next_token++;
            if (tok == 0) tok = g_hc_next_token++;
            g_hc_clients[i].in_use = true;
            g_hc_clients[i].token = tok;
            g_hc_clients[i].has_pending = false;
            g_hc_clients[i].pending_out = NULL;
            memset(&g_hc_clients[i].host, 0, sizeof(g_hc_clients[i].host));
            g_hc_clients[i].host.next_id = 1;
            *token_out = tok;
            pthread_mutex_unlock(&g_hc_table_lock);
            return &g_hc_clients[i];
        }
    }
    pthread_mutex_unlock(&g_hc_table_lock);
    return NULL;
}

static struct VIMVideoHcClient *vim_hc_find_client(uint64_t token)
{
    if (!token) return NULL;
    pthread_once(&g_hc_init_once, vim_video_hc_init_table);
    pthread_mutex_lock(&g_hc_table_lock);
    for (int i = 0; i < VIM_VIDEO_HC_MAX_CLIENTS; ++i) {
        if (g_hc_clients[i].in_use && g_hc_clients[i].token == token) {
            pthread_mutex_lock(&g_hc_clients[i].lock);
            pthread_mutex_unlock(&g_hc_table_lock);
            return &g_hc_clients[i];
        }
    }
    pthread_mutex_unlock(&g_hc_table_lock);
    return NULL;
}

static void vim_hc_close_client(uint64_t token)
{
    if (!token) return;
    pthread_once(&g_hc_init_once, vim_video_hc_init_table);
    pthread_mutex_lock(&g_hc_table_lock);
    for (int i = 0; i < VIM_VIDEO_HC_MAX_CLIENTS; ++i) {
        if (g_hc_clients[i].in_use && g_hc_clients[i].token == token) {
            pthread_mutex_lock(&g_hc_clients[i].lock);
            g_hc_clients[i].in_use = false;
            g_hc_clients[i].token = 0;
            pthread_mutex_unlock(&g_hc_table_lock);
            free(g_hc_clients[i].pending_out);
            g_hc_clients[i].pending_out = NULL;
            g_hc_clients[i].has_pending = false;
            VIMVideoHostCleanup(&g_hc_clients[i].host);
            memset(&g_hc_clients[i].host, 0, sizeof(g_hc_clients[i].host));
            pthread_mutex_unlock(&g_hc_clients[i].lock);
            return;
        }
    }
    pthread_mutex_unlock(&g_hc_table_lock);
}

bool vim_video_hc_cpuid(CPUState *cs, uint32_t leaf, uint32_t subleaf,
                        uint64_t args_va, uint64_t cr3, uint64_t cr0,
                        uint64_t cr4, uint64_t efer, uint32_t cpl,
                        uint32_t out[4])
{
    (void)cs;
    if (leaf != VIM_VIDEO_HC_LEAF) {
        return false;
    }

    if (subleaf == VIM_VIDEO_HC_SUB_PROBE) {
        uint64_t caps = VIMVideoProbeHostCaps();
        out[0] = VIM_VIDEO_HC_SIG;
        out[1] = VIM_VIDEO_HC_ABI_VER;
        out[2] = (uint32_t)(caps & 0xffffffffu);
        out[3] = (uint32_t)(caps >> 32);
        return true;
    }

    struct VIMVideoHypercallArgs args;
    memset(&args, 0, sizeof(args));

    if (subleaf == VIM_VIDEO_HC_SUB_CLOSE) {
        if (args_va && vim_hc_copy_guest(args_va, &args, sizeof(args), false,
                                         cr3, cr0, cr4, efer, cpl) &&
            args.magic == VIM_VIDEO_HC_ARGS_MAGIC) {
            vim_hc_close_client(args.client_token);
            args.hc_status = VIM_VIDEO_HC_OK;
            (void)vim_hc_copy_guest(args_va, &args, sizeof(args), true,
                                    cr3, cr0, cr4, efer, cpl);
            out[0] = VIM_VIDEO_HC_OK;
        } else {
            out[0] = (uint32_t)VIM_VIDEO_HC_EINVAL;
        }
        out[1] = out[2] = out[3] = 0;
        return true;
    }

    if (subleaf == VIM_VIDEO_HC_SUB_DRAIN) {
        if (!args_va || !vim_hc_copy_guest(args_va, &args, sizeof(args), false,
                                           cr3, cr0, cr4, efer, cpl)) {
            out[0] = (uint32_t)VIM_VIDEO_HC_EFAULT;
            out[1] = out[2] = out[3] = 0;
            return true;
        }
        if (args.magic != VIM_VIDEO_HC_ARGS_MAGIC || !args.client_token || !args.resp_va) {
            out[0] = (uint32_t)VIM_VIDEO_HC_EINVAL;
            out[1] = out[2] = out[3] = 0;
            return true;
        }
        struct VIMVideoHcClient *cli = vim_hc_find_client(args.client_token);
        if (!cli) {
            args.hc_status = VIM_VIDEO_HC_ENODEV;
            goto write_args_done;
        }
        if (!cli->has_pending) {
            pthread_mutex_unlock(&cli->lock);
            args.hc_status = VIM_VIDEO_HC_EINVAL;
            goto write_args_done;
        }
        args.out_needed = cli->pending_resp.payload_bytes;
        if (cli->pending_resp.payload_bytes > 0) {
            if (!args.out_va || cli->pending_resp.payload_bytes > args.out_cap) {
                pthread_mutex_unlock(&cli->lock);
                args.hc_status = VIM_VIDEO_HC_ENOSPC;
                goto write_args_done;
            }
            if (!vim_hc_copy_guest(args.out_va, cli->pending_out,
                                   cli->pending_resp.payload_bytes, true,
                                   cr3, cr0, cr4, efer, cpl)) {
                pthread_mutex_unlock(&cli->lock);
                args.hc_status = VIM_VIDEO_HC_EFAULT;
                goto write_args_done;
            }
        }
        if (!vim_hc_copy_guest(args.resp_va, &cli->pending_resp,
                               sizeof(cli->pending_resp), true,
                               cr3, cr0, cr4, efer, cpl)) {
            pthread_mutex_unlock(&cli->lock);
            args.hc_status = VIM_VIDEO_HC_EFAULT;
            goto write_args_done;
        }
        free(cli->pending_out);
        cli->pending_out = NULL;
        cli->has_pending = false;
        pthread_mutex_unlock(&cli->lock);
        args.hc_status = VIM_VIDEO_HC_OK;
        goto write_args_done;
    }

    if (subleaf != VIM_VIDEO_HC_SUB_CALL || !args_va) {
        out[0] = (uint32_t)VIM_VIDEO_HC_EINVAL;
        out[1] = out[2] = out[3] = 0;
        return true;
    }

    if (!vim_hc_copy_guest(args_va, &args, sizeof(args), false,
                           cr3, cr0, cr4, efer, cpl)) {
        out[0] = (uint32_t)VIM_VIDEO_HC_EFAULT;
        out[1] = out[2] = out[3] = 0;
        return true;
    }
    if (args.magic != VIM_VIDEO_HC_ARGS_MAGIC || !args.req_va || !args.resp_va) {
        out[0] = (uint32_t)VIM_VIDEO_HC_EINVAL;
        out[1] = out[2] = out[3] = 0;
        return true;
    }

    /* HELLO handshake allocates a dedicated client_token + host state. */
    if (args.client_token == 0) {
        if (args.req_bytes != sizeof(struct VIMVideoHelloHeader)) {
            args.hc_status = VIM_VIDEO_HC_EINVAL;
            goto write_args_done;
        }
        struct VIMVideoHelloHeader hello;
        if (!vim_hc_copy_guest(args.req_va, &hello, sizeof(hello), false,
                               cr3, cr0, cr4, efer, cpl)) {
            args.hc_status = VIM_VIDEO_HC_EFAULT;
            goto write_args_done;
        }
        struct VIMVideoResp hresp;
        VIMVideoHostBuildHelloResp(&hello, &hresp);
        if (hresp.status == noErr) {
            uint64_t tok = 0;
            if (!vim_hc_alloc_client(&tok)) {
                args.hc_status = VIM_VIDEO_HC_ENOMEM;
                goto write_args_done;
            }
            args.client_token = tok;
        }
        if (!vim_hc_copy_guest(args.resp_va, &hresp, sizeof(hresp), true,
                               cr3, cr0, cr4, efer, cpl)) {
            if (args.client_token) {
                vim_hc_close_client(args.client_token);
                args.client_token = 0;
            }
            args.hc_status = VIM_VIDEO_HC_EFAULT;
            goto write_args_done;
        }
        args.hc_status = VIM_VIDEO_HC_OK;
        goto write_args_done;
    }

    if (args.req_bytes != sizeof(struct VIMVideoReq)) {
        args.hc_status = VIM_VIDEO_HC_EINVAL;
        goto write_args_done;
    }

    struct VIMVideoReq req;
    if (!vim_hc_copy_guest(args.req_va, &req, sizeof(req), false,
                           cr3, cr0, cr4, efer, cpl)) {
        args.hc_status = VIM_VIDEO_HC_EFAULT;
        goto write_args_done;
    }
    if (req.payload_bytes > VIM_VIDEO_MAX_PAYLOAD) {
        args.hc_status = VIM_VIDEO_HC_EINVAL;
        goto write_args_done;
    }

    unsigned char *in_buf = NULL;
    if (req.payload_bytes > 0) {
        if (!args.in_va) {
            args.hc_status = VIM_VIDEO_HC_EINVAL;
            goto write_args_done;
        }
        in_buf = (unsigned char *)malloc(req.payload_bytes);
        if (!in_buf) {
            args.hc_status = VIM_VIDEO_HC_ENOMEM;
            goto write_args_done;
        }
        if (!vim_hc_copy_guest(args.in_va, in_buf, req.payload_bytes, false,
                               cr3, cr0, cr4, efer, cpl)) {
            free(in_buf);
            args.hc_status = VIM_VIDEO_HC_EFAULT;
            goto write_args_done;
        }
    }

    /* Pre-validate guest output buffer pages BEFORE running a stateful decode
     * if out_va is provided,? No: out_cap might be larger than needed (e.g. 64MB
     * virtual reservation) so only validate the actual resp.payload_bytes below,
     * and if EFAULT happens on output copy, stash the pending response? Even
     * cleaner: pre-touch in guest ensures all out_cap bytes are resident BEFORE
     * calling CPUID, so output copy never EFAULTs! */
    struct VIMVideoHcClient *cli = vim_hc_find_client(args.client_token);
    if (!cli) {
        free(in_buf);
        args.hc_status = VIM_VIDEO_HC_ENODEV;
        goto write_args_done;
    }

    if (cli->has_pending) {
        free(cli->pending_out);
        cli->pending_out = NULL;
        cli->has_pending = false;
    }

    struct VIMHcDirectCtx dctx;
    bool use_direct = false;
    if (args.target_va && req.op == VIM_VID_OP_DEC_DECODE) {
        if (vim_hc_copy_guest(args.target_va, &dctx.target, sizeof(dctx.target), false,
                              cr3, cr0, cr4, efer, cpl)) {
            dctx.cr3 = cr3; dctx.cr0 = cr0; dctx.cr4 = cr4; dctx.efer = efer; dctx.cpl = cpl;
            use_direct = true;
        }
    }

    struct VIMVideoResp resp;
    unsigned char *out_buf = NULL;
    cli->host.direct_copy_pb = use_direct ? vim_hc_direct_copy_pb : NULL;
    cli->host.direct_copy_ctx = use_direct ? &dctx : NULL;
    VIMVideoHostHandleInMemory(&cli->host, &req, in_buf, &resp, &out_buf);
    cli->host.direct_copy_pb = NULL;
    cli->host.direct_copy_ctx = NULL;
    free(in_buf);

    args.out_needed = resp.payload_bytes;
    if (resp.payload_bytes > 0) {
        if (!args.out_va || resp.payload_bytes > args.out_cap) {
            cli->pending_resp = resp;
            cli->pending_out = out_buf;
            cli->has_pending = true;
            pthread_mutex_unlock(&cli->lock);
            args.hc_status = VIM_VIDEO_HC_ENOSPC;
            goto write_args_done;
        }
        if (!vim_hc_copy_guest(args.out_va, out_buf, resp.payload_bytes, true,
                               cr3, cr0, cr4, efer, cpl)) {
            cli->pending_resp = resp;
            cli->pending_out = out_buf;
            cli->has_pending = true;
            pthread_mutex_unlock(&cli->lock);
            args.hc_status = VIM_VIDEO_HC_EFAULT;
            goto write_args_done;
        }
    }
    if (!vim_hc_copy_guest(args.resp_va, &resp, sizeof(resp), true,
                           cr3, cr0, cr4, efer, cpl)) {
        cli->pending_resp = resp;
        cli->pending_out = out_buf;
        cli->has_pending = true;
        pthread_mutex_unlock(&cli->lock);
        args.hc_status = VIM_VIDEO_HC_EFAULT;
        goto write_args_done;
    }
    free(out_buf);
    pthread_mutex_unlock(&cli->lock);
    args.hc_status = VIM_VIDEO_HC_OK;

write_args_done:
    (void)vim_hc_copy_guest(args_va, &args, sizeof(args), true,
                            cr3, cr0, cr4, efer, cpl);
    out[0] = (uint32_t)args.hc_status;
    out[1] = args.out_needed;
    out[2] = 0;
    out[3] = 0;
    return true;
}

void vim_video_hc_reset(void)
{
    pthread_once(&g_hc_init_once, vim_video_hc_init_table);
    pthread_mutex_lock(&g_hc_table_lock);
    for (int i = 0; i < VIM_VIDEO_HC_MAX_CLIENTS; ++i) {
        if (g_hc_clients[i].in_use) {
            pthread_mutex_lock(&g_hc_clients[i].lock);
            g_hc_clients[i].in_use = false;
            g_hc_clients[i].token = 0;
            free(g_hc_clients[i].pending_out);
            g_hc_clients[i].pending_out = NULL;
            g_hc_clients[i].has_pending = false;
            VIMVideoHostCleanup(&g_hc_clients[i].host);
            memset(&g_hc_clients[i].host, 0, sizeof(g_hc_clients[i].host));
            pthread_mutex_unlock(&g_hc_clients[i].lock);
        }
    }
    pthread_mutex_unlock(&g_hc_table_lock);
}

#else /* !__APPLE__ */

void vim_video_hc_reset(void) {}

bool vim_video_hc_cpuid(CPUState *cs, uint32_t leaf, uint32_t subleaf,
                        uint64_t args_va, uint64_t cr3, uint64_t cr0,
                        uint64_t cr4, uint64_t efer, uint32_t cpl,
                        uint32_t out[4])
{
    (void)cs; (void)leaf; (void)subleaf; (void)args_va;
    (void)cr3; (void)cr0; (void)cr4; (void)efer; (void)cpl; (void)out;
    return false;
}

#endif /* __APPLE__ */
