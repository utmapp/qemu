/* Native ARM64 16 KiB-host / 4 KiB-guest bridge for Intel-guest PVG.
 * Allows Apple's macOS 26 ARM64 ParavirtualizedGraphics.framework (with guarded
 * 4 KiB geometry patches) to serve x86_64 macOS guests in a standard 16 KiB
 * ARM64 process without Rosetta or private entitlements.
 * SPDX-License-Identifier: MIT */
#ifndef APPLE_GFX_ARM64_BRIDGE_H
#define APPLE_GFX_ARM64_BRIDGE_H

#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct AppleGFXArm64RAMRegion {
    uint64_t guest;
    uint64_t length;
    uint8_t *host;
} AppleGFXArm64RAMRegion;

typedef struct AppleGFXArm64MetalRun {
    id<MTLBuffer> buffer; /* unretained reference owned by global RAM chunk table */
    NSUInteger offset;
    NSUInteger length;
    uint8_t *host;
} AppleGFXArm64MetalRun;

struct PGTask_s;
struct PGPhysicalMemoryRange_s;

void apple_gfx_arm64_register_ram(uint32_t count,
                                  const AppleGFXArm64RAMRegion *regions,
                                  id<MTLDevice> mtlDevice);

uint8_t *apple_gfx_arm64_resolve_host(uint64_t phys, uint64_t length);

/* Walk a PGLocalTask's 4 KiB page table for [virtualOffset, virtualOffset + length)
 * and append coalesced physical runs (split across 256 MiB Metal chunk boundaries).
 * Returns the number of runs on success, or 0 on failure. Caller frees *outRuns. */
size_t apple_gfx_arm64_collect_task_runs(id localTask,
                                         uint64_t virtualOffset,
                                         uint64_t length,
                                         AppleGFXArm64MetalRun **outRuns);

struct PGTask_s *apple_gfx_arm64_task_create(uint64_t length, void **base);
void apple_gfx_arm64_task_destroy(struct PGTask_s *task);
bool apple_gfx_arm64_task_map(struct PGTask_s *task,
                              uint64_t offset,
                              bool read_only,
                              const struct PGPhysicalMemoryRange_s *ranges,
                              uint32_t count);
bool apple_gfx_arm64_task_unmap(struct PGTask_s *task,
                                uint64_t offset,
                                uint64_t length);

void apple_gfx_arm64_sync_efi_framebuffers(void);

/* Wrap a guest MTLRenderCommandEncoder so MTLBarrierScopeRenderTargets /
 * textureBarrier splits the render pass cleanly on Apple Silicon TBDR GPUs. */
id apple_gfx_arm64_wrap_render_encoder(id cmdBuf,
                                       MTLRenderPassDescriptor *pass,
                                       MTLRenderPassDescriptor *origPass,
                                       id innerEncoder,
                                       IMP origRenderEncoder);

/* Call after dlopen() of the patched ARM26 ParavirtualizedGraphics.framework
 * and before apple_gfx_legacy_shadow_install() / PGCreateDeviceWithDescriptor(). */
void apple_gfx_arm64_bridge_install(void);

/* Call right after the donor device exists, before the guest submits work. */
void apple_gfx_arm64_use_single_queue(id pgdev);

#ifdef __cplusplus
}
#endif

#endif
