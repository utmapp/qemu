/* Local Rosetta bring-up experiment; not an upstream contribution.
 * macOS 26 Intel PVG's 4K fragmented mappings cannot always be imported by
 * Apple Silicon Metal. Preserve zero-copy when possible; stage rejected maps.
 * Standalone diagnostic build uses -DAPPLE_GFX_SHADOW_STANDALONE. */
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <objc/runtime.h>
#import <objc/message.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <mach/mach_vm.h>
#if defined(__arm64__)
#include "apple-gfx-arm64-bridge.h"
#endif

/* Local Intel-on-Apple-GPU compatibility experiment. Catalina's incremental
 * scanout passes can request DontCare while relying on untouched pixels.
 * Preserve IOSurface color attachments only during guest command decoding;
 * never alter explicit clears, depth/stencil, or host presentation passes. */
static __thread unsigned guest_render_depth;
static BOOL preserve_iosurface_dontcare;
static IMP original_render_encoder;
static IMP original_library_data;
extern dispatch_data_t PVGHostRepairLibrary(dispatch_data_t) __attribute__((weak_import));
static unsigned library_capture_sequence;
static id capture_library_data(id self, SEL cmd, dispatch_data_t data, NSError **error)
{
    /* Opt-in, bounded diagnostic capture before the compiler sees the bytes.
     * Not enabled by normal launch and never changes the submitted library. */
    unsigned sequence = __atomic_fetch_add(&library_capture_sequence, 1, __ATOMIC_RELAXED);
    if (getenv("PVG_CAPTURE_LIBRARIES") && sequence < 256) {
        const void *bytes = NULL;
        size_t size = 0;
        dispatch_data_t mapped = dispatch_data_create_map(data, &bytes, &size);
        if (mapped) {
            NSString *path = [NSString stringWithFormat:@"%s/library-%d-%03u.metallib",
                getenv("PVG_CAPTURE_LIBRARIES"), getpid(), sequence];
            BOOL saved = [[NSData dataWithBytesNoCopy:(void *)bytes length:size
                                         freeWhenDone:NO] writeToFile:path atomically:YES];
            fprintf(stderr, "PVG library capture %u bytes=%zu saved=%d\n", sequence, size, saved);
            dispatch_release(mapped);
        }
    }
    dispatch_data_t repaired = PVGHostRepairLibrary ? PVGHostRepairLibrary(data) : NULL;
    id library = ((id (*)(id, SEL, dispatch_data_t, NSError **))original_library_data)(self, cmd, repaired ?: data, error);
    if (repaired) dispatch_release(repaired);
    return library;
}
static id preserving_render_encoder(id self, SEL cmd, MTLRenderPassDescriptor *pass)
{
    MTLRenderPassDescriptor *adjusted = nil;
    if (guest_render_depth && preserve_iosurface_dontcare) {
        for (NSUInteger i = 0; i < 8; i++) {
            MTLRenderPassColorAttachmentDescriptor *a = pass.colorAttachments[i];
            if (a.loadAction == MTLLoadActionDontCare && a.texture.iosurface &&
                a.texture.storageMode != MTLStorageModeMemoryless) {
                if (!adjusted) adjusted = [pass copy];
                adjusted.colorAttachments[i].loadAction = MTLLoadActionLoad;
            }
        }
    }
#if defined(__arm64__)
    if (guest_render_depth && pass) {
        /* On Apple Silicon TBDR, splitting a render pass at textureBarrier /
         * MTLBarrierScopeRenderTargets discards any attachment whose storeAction
         * is DontCare (e.g. RenderBox's RG16Float coverage mask in colorAttachments[1]).
         * Promote DontCare/MultisampleResolve to Unknown so VIMBarrierRenderEncoder
         * can flush them to memory on a split and restore the original storeAction
         * at final endEncoding with zero overhead when no barrier occurs. */
        for (NSUInteger i = 0; i < 8; i++) {
            MTLRenderPassColorAttachmentDescriptor *a = (adjusted ?: pass).colorAttachments[i];
            if (a.texture && a.texture.storageMode != MTLStorageModeMemoryless &&
                (a.storeAction == MTLStoreActionDontCare ||
                 a.storeAction == MTLStoreActionMultisampleResolve)) {
                if (!adjusted) adjusted = [pass copy];
                adjusted.colorAttachments[i].storeAction = MTLStoreActionUnknown;
            }
        }
        MTLRenderPassDepthAttachmentDescriptor *da = (adjusted ?: pass).depthAttachment;
        if (da.texture && da.texture.storageMode != MTLStorageModeMemoryless &&
            (da.storeAction == MTLStoreActionDontCare ||
             da.storeAction == MTLStoreActionMultisampleResolve)) {
            if (!adjusted) adjusted = [pass copy];
            adjusted.depthAttachment.storeAction = MTLStoreActionUnknown;
        }
        MTLRenderPassStencilAttachmentDescriptor *sa = (adjusted ?: pass).stencilAttachment;
        if (sa.texture && sa.texture.storageMode != MTLStorageModeMemoryless &&
            (sa.storeAction == MTLStoreActionDontCare ||
             sa.storeAction == MTLStoreActionMultisampleResolve)) {
            if (!adjusted) adjusted = [pass copy];
            adjusted.stencilAttachment.storeAction = MTLStoreActionUnknown;
        }
    }
#endif
    id result = ((id (*)(id, SEL, id))original_render_encoder)(
        self, cmd, adjusted ?: pass);
#if defined(__arm64__)
    if (guest_render_depth && result) {
        result = apple_gfx_arm64_wrap_render_encoder(
            self, adjusted ?: pass, pass, result, original_render_encoder);
    }
#endif
    [adjusted release];
    return result;
}

@interface AppleGFXLegacyShadow : NSObject {
@public
    void *guest;
    NSUInteger length;
    NSArray *pages;
    id<MTLBuffer> baseline;
#if defined(__arm64__)
    AppleGFXArm64MetalRun *runs;
    size_t runCount;
#endif
}
@end
@implementation AppleGFXLegacyShadow
- (void)dealloc {
#if defined(__arm64__)
    free(runs);
#endif
    [baseline release]; [pages release]; [super dealloc];
}
@end

#if !defined(__arm64__)
/* Older AGX rejects a CPU-read-only mapping even when that object permits
 * writable aliases. Do not change the task view's requested protection. Metal
 * gets a separately owned alias of the SAME pages, not a new data allocation. */
@interface AppleGFXMetalAlias : NSObject {
@public mach_vm_address_t address; mach_vm_size_t length;
}
- (void)releaseMapping;
@end
@implementation AppleGFXMetalAlias
- (void)releaseMapping {
    if (address) { mach_vm_deallocate(mach_task_self(), address, length); address = 0; }
}
- (void)dealloc { [self releaseMapping]; [super dealloc]; }
@end

static id<MTLBuffer> readonly_page_buffer(id<MTLDevice> device, const void *bytes, NSUInteger length)
{
    mach_vm_address_t source = (mach_vm_address_t)bytes, region = source;
    mach_vm_size_t size = 0;
    vm_region_basic_info_data_64_t info = {0};
    mach_msg_type_number_t count = VM_REGION_BASIC_INFO_COUNT_64;
    mach_port_t object = MACH_PORT_NULL;
    kern_return_t status = mach_vm_region(mach_task_self(), &region, &size,
        VM_REGION_BASIC_INFO_64, (vm_region_info_t)&info, &count, &object);
    if (object) mach_port_deallocate(mach_task_self(), object);
    if (status || !length || region > source || source - region >= size ||
        length > size - (source - region) || !(info.protection & VM_PROT_READ) ||
        (info.protection & VM_PROT_WRITE) || !(info.max_protection & VM_PROT_WRITE)) return nil;
    mach_vm_address_t alias = 0;
    vm_prot_t current, maximum;
    status = mach_vm_remap(mach_task_self(), &alias, length, 0, VM_FLAGS_ANYWHERE,
        mach_task_self(), source, FALSE, &current, &maximum, VM_INHERIT_NONE);
    if (status) return nil;
    AppleGFXMetalAlias *owner = [AppleGFXMetalAlias new];
    owner->address = alias; owner->length = length;
    status = mach_vm_protect(mach_task_self(), alias, length, FALSE, VM_PROT_READ | VM_PROT_WRITE);
    id<MTLBuffer> buffer = status ? nil : [device newBufferWithBytesNoCopy:(void *)alias length:length
        options:MTLResourceStorageModeShared deallocator:^(void *pointer, NSUInteger size) {
            [owner releaseMapping];
        }];
    [owner release];
    return buffer;
}
#endif

static char shadow_key;
static char order_key;
static char pipeline_key;
static char copy_pipeline_key;
static Ivar host_valid_ivar, guest_valid_ivar;
static BOOL resource_flag(id obj, Ivar iv)
{
    if (!iv) return NO;
    return ((*(const uint8_t *)((const char *)obj + ivar_getOffset(iv))) & 1) != 0;
}
@interface AppleGFXShadowCompletion : NSObject {
@public
    BOOL donorDone, gpuDone;
    uint32_t result;
    NSError *failure;
    void (^callback)(uint32_t, NSError *);
}
- (void)finishDonor:(BOOL)donor result:(uint32_t)value error:(NSError *)error;
@end
@implementation AppleGFXShadowCompletion
- (void)finishDonor:(BOOL)donor result:(uint32_t)value error:(NSError *)error
{
    void (^ready)(uint32_t, NSError *) = nil;
    @synchronized (self) {
        if (donor) { donorDone = YES; result = value; } else gpuDone = YES;
        if (error && !failure) failure = [error retain];
        if (donorDone && gpuDone) { ready = callback; callback = nil; }
    }
    if (ready) { ready(result, failure); [ready release]; }
}
- (void)dealloc { [callback release]; [failure release]; [super dealloc]; }
@end
@interface AppleGFXShadowOrder : NSObject {
@public
    id<MTLEvent> event;
    uint64_t value;
    uint64_t completedValue;
}
@end
@implementation AppleGFXShadowOrder
- (void)dealloc { [event release]; [super dealloc]; }
@end
static IMP original_needs_prepare, original_exec;
static IMP original_backing_prepare, original_backing_sync;
static IMP original_private_prepare, original_private_sync;
static IMP original_heap_prepare, original_heap_sync;
static IMP original_compute_texture_page;
static IMP original_evict_encoder, original_sync_cpu;
static Ivar shared_buffer;
static bool g_shadow_suspending;
static uint32_t g_susp_shared, g_susp_backing, g_susp_private, g_susp_heap;
static uint32_t g_susp_tex, g_susp_ctex, g_susp_evict, g_susp_cpu_sync;

void apple_gfx_legacy_shadow_install(void);
void apple_gfx_legacy_shadow_set_suspending(bool suspending);
void apple_gfx_legacy_shadow_drain(id pgdev);

void apple_gfx_legacy_shadow_set_suspending(bool suspending)
{
    if (suspending) {
        __atomic_store_n(&g_susp_shared, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_susp_backing, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_susp_private, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_susp_heap, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_susp_tex, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_susp_ctex, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_susp_evict, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_susp_cpu_sync, 0, __ATOMIC_RELAXED);
        __atomic_store_n(&g_shadow_suspending, true, __ATOMIC_RELEASE);
    } else {
        __atomic_store_n(&g_shadow_suspending, false, __ATOMIC_RELEASE);
        fprintf(stderr, "PVG shadow suspend stats: shared=%u backing=%u private=%u heap=%u tex=%u ctex=%u evict=%u cpuSync=%u\n",
                __atomic_load_n(&g_susp_shared, __ATOMIC_RELAXED),
                __atomic_load_n(&g_susp_backing, __ATOMIC_RELAXED),
                __atomic_load_n(&g_susp_private, __ATOMIC_RELAXED),
                __atomic_load_n(&g_susp_heap, __ATOMIC_RELAXED),
                __atomic_load_n(&g_susp_tex, __ATOMIC_RELAXED),
                __atomic_load_n(&g_susp_ctex, __ATOMIC_RELAXED),
                __atomic_load_n(&g_susp_evict, __ATOMIC_RELAXED),
                __atomic_load_n(&g_susp_cpu_sync, __ATOMIC_RELAXED));
    }
}

void apple_gfx_legacy_shadow_drain(id pgdev)
{
    if (!pgdev) return;
    @autoreleasepool {
        const char *qnames[] = {"execQueue", "blitDownQueue", "blitUpQueue"};
        for (unsigned i = 0; i < 3; i++) {
            SEL sel = sel_registerName(qnames[i]);
            if ([pgdev respondsToSelector:sel]) {
                id<MTLCommandQueue> q = ((id (*)(id, SEL))objc_msgSend)(pgdev, sel);
                if (q) {
                    id<MTLCommandBuffer> cb = [q commandBuffer];
                    [cb commit];
                    [cb waitUntilCompleted];
                }
            }
        }
    }
}

static id send_id(id obj, const char *name)
{
    return ((id (*)(id, SEL))objc_msgSend)(obj, sel_registerName(name));
}

static id legacy_buffer(id self, SEL cmd, uint32_t page, uint64_t length)
{
    (void)cmd;
#if defined(__arm64__)
    id<MTLDevice> device = send_id(self, "mtlDevice");
    AppleGFXArm64MetalRun *runs = NULL;
    size_t runCount = apple_gfx_arm64_collect_task_runs(self, (uint64_t)page << 12, length, &runs);
    if (!runCount || !runs) {
        [NSException raise:NSInternalInconsistencyException
                    format:@"PVG arm64 legacy page walk failed page=%u length=%llu",
                           page, (unsigned long long)length];
    }
    if (runCount == 1 && ((((uintptr_t)runs[0].host) | length) & 16383ULL) == 0) {
        id<MTLBuffer> direct = [device newBufferWithBytesNoCopy:runs[0].host length:length
            options:MTLResourceStorageModeShared deallocator:nil];
        if (direct) {
            free(runs);
            return direct;
        }
    }
    id<MTLBuffer> buffer = [device newBufferWithLength:length options:MTLResourceStorageModeShared];
    if (!buffer) {
        free(runs);
        [NSException raise:NSMallocException format:@"PVG arm64 legacy shadow allocation failed"];
    }
    uint8_t *dst = (uint8_t *)buffer.contents;
    size_t copied = 0;
    for (size_t i = 0; i < runCount && copied < length; i++) {
        size_t sz = MIN(runs[i].length, length - copied);
        if (runs[i].host && sz > 0) memcpy(dst + copied, runs[i].host, sz);
        copied += sz;
    }
    AppleGFXLegacyShadow *shadow = [AppleGFXLegacyShadow new];
    shadow->guest = runs[0].host;
    shadow->length = length;
    shadow->baseline = nil; /* lazily allocated only for PGSharedBufferResource */
    shadow->runs = runs;
    shadow->runCount = runCount;
    objc_setAssociatedObject(buffer, &shadow_key, shadow, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
    [shadow release];
    static unsigned count;
    if (__atomic_fetch_add(&count, 1, __ATOMIC_RELAXED) < 12) {
        fprintf(stderr, "PVG arm64 legacy shadow: page=%u length=%llu runs=%zu\n",
                page, (unsigned long long)length, runCount);
    }
    return buffer;
#else
    void *bytes = ((void *(*)(id, SEL, uint32_t, uint64_t))objc_msgSend)(
        self, sel_registerName("mappedAddressForPageNumber:length:"), page, length);
    if (!bytes) [NSException raise:NSInternalInconsistencyException
                            format:@"PVG legacy mapping failed"];
    id<MTLDevice> device = send_id(self, "mtlDevice");
    id<MTLBuffer> buffer = [device newBufferWithBytesNoCopy:bytes length:length
        options:MTLResourceStorageModeShared deallocator:nil];
    if (buffer) return buffer;
    buffer = [device newBufferWithBytes:bytes length:length
        options:MTLResourceStorageModeShared];
    if (!buffer) [NSException raise:NSMallocException
                             format:@"PVG legacy shadow allocation failed"];
    AppleGFXLegacyShadow *shadow = [AppleGFXLegacyShadow new];
    shadow->guest = bytes;
    shadow->length = length;
    shadow->baseline = [device newBufferWithBytes:bytes length:length
        options:MTLResourceStorageModeShared];
    if (!shadow->baseline) abort();
    NSMutableArray *pages = [NSMutableArray array];
    BOOL coalesce = getenv("PVG_SHADOW_COALESCE") != NULL;
    NSUInteger maximumChunk = 65536;
    const char *chunkSetting = getenv("PVG_SHADOW_MAX_CHUNK");
    if (chunkSetting) {
        char *end;
        unsigned long parsed = strtoul(chunkSetting, &end, 10);
        if (end != chunkSetting && !*end && parsed >= 4096 &&
            parsed <= 1048576 && !(parsed & (parsed - 1))) maximumChunk = parsed;
    }
    NSUInteger nextChunk = maximumChunk;
    for (NSUInteger offset = 0; offset < length;) {
        // Bounded speculative import, never infer compatibility from virtual
        // adjacency. Metal must accept the actual no-copy range. Fall back to
        // the existing single-page path on fragmented backing.
        NSUInteger chunk = coalesce ? nextChunk : 4096;
        while (chunk > length - offset && chunk > 4096) chunk /= 2;
        id<MTLBuffer> pageBuffer = nil;
        for (;;) {
            pageBuffer = [device newBufferWithBytesNoCopy:(char *)bytes + offset
                length:chunk options:MTLResourceStorageModeShared deallocator:nil];
            if (!pageBuffer) pageBuffer = readonly_page_buffer(device, (char *)bytes + offset, chunk);
            if (pageBuffer || chunk == 4096) break;
            chunk /= 2;
        }
        if (!pageBuffer) {
            static unsigned failures;
            if (__atomic_fetch_add(&failures, 1, __ATOMIC_RELAXED) < 8) {
                mach_vm_address_t address = (mach_vm_address_t)bytes + offset;
                mach_vm_size_t size = 0;
                vm_region_basic_info_data_64_t info = {0};
                mach_msg_type_number_t count = VM_REGION_BASIC_INFO_COUNT_64;
                mach_port_t object = MACH_PORT_NULL;
                kern_return_t status = mach_vm_region(mach_task_self(), &address, &size,
                    VM_REGION_BASIC_INFO_64, (vm_region_info_t)&info, &count, &object);
                if (object) mach_port_deallocate(mach_task_self(), object);
                fprintf(stderr, "PVG page import failed: offset=0x%lx length=0x%lx VM=%d prot=%x max=%x region=0x%llx\n",
                    (unsigned long)offset, (unsigned long)chunk, status, info.protection,
                    info.max_protection, (unsigned long long)size);
            }
            [NSException raise:NSInternalInconsistencyException format:@"PVG single-page Metal import failed"];
        }
        [pages addObject:pageBuffer];
        [pageBuffer release];
        offset += chunk;
        /* Probe growth after a success, but do not retry all large sizes
         * for every 4K page in a persistently fractured region. */
        nextChunk = MIN(maximumChunk, chunk * 2);
    }
    shadow->pages = [pages copy];
    objc_setAssociatedObject(buffer, &shadow_key, shadow,
                             OBJC_ASSOCIATION_RETAIN_NONATOMIC);
    [shadow release];
    static unsigned count;
    if (__atomic_fetch_add(&count, 1, __ATOMIC_RELAXED) < 12)
        fprintf(stderr, "PVG legacy shadow: page=%u length=%llu runs=%lu coalesce=%d\n",
                page, length, (unsigned long)pages.count, coalesce);
    return buffer;
#endif
}

static BOOL needs_prepare(id self, SEL cmd)
{
    id buffer = object_getIvar(self, shared_buffer);
    if (objc_getAssociatedObject(buffer, &shadow_key)) return YES;
    return ((BOOL (*)(id, SEL))original_needs_prepare)(self, cmd);
}

static void transfer_with_baseline(id<MTLBuffer> buffer, id<MTLBlitCommandEncoder> encoder, BOOL upload, BOOL saveBaseline)
{
    AppleGFXLegacyShadow *shadow = objc_getAssociatedObject(buffer, &shadow_key);
    if (!shadow) return;
    NSUInteger offset = 0;
#if defined(__arm64__)
    for (size_t i = 0; i < shadow->runCount; i++) {
        AppleGFXArm64MetalRun *r = &shadow->runs[i];
        NSUInteger size = MIN(r->length, shadow->length - offset);
        if (upload) [encoder copyFromBuffer:r->buffer sourceOffset:r->offset toBuffer:buffer
            destinationOffset:offset size:size];
        else [encoder copyFromBuffer:buffer sourceOffset:offset toBuffer:r->buffer
            destinationOffset:r->offset size:size];
        offset += size;
    }
#else
    for (id<MTLBuffer> page in shadow->pages) {
        NSUInteger size = MIN(page.length, shadow->length - offset);
        if (upload) [encoder copyFromBuffer:page sourceOffset:0 toBuffer:buffer
            destinationOffset:offset size:size];
        else [encoder copyFromBuffer:buffer sourceOffset:offset toBuffer:page
            destinationOffset:0 size:size];
        offset += size;
    }
#endif
    if (upload && saveBaseline) {
        if (!shadow->baseline) {
            shadow->baseline = [buffer.device newBufferWithLength:shadow->length
                                                          options:MTLResourceStorageModeShared];
            if (!shadow->baseline) abort();
        }
        [encoder copyFromBuffer:buffer sourceOffset:0
            toBuffer:shadow->baseline destinationOffset:0 size:shadow->length];
    }
}

/* Exact-range texture downloads.
 * A shadowed texture's transfer buffer is the guest backing rounded up to
 * whole 4 KiB pages. The guest packs small layer textures into pages it also
 * uses for other data (WindowServer's malloc blocks among them), so copying
 * the whole buffer back wrote stale bytes over live guest memory and
 * corrupted heaps (Mojave WindowServer crashes on Safari quit). Zero-copy
 * mappings, as on Intel hosts, only ever received the bytes the GPU wrote.
 * Record exactly what the donor's paging blit writes into the transfer
 * buffer and copy back only those bytes. */
typedef struct { NSUInteger offset, length; } AppleGFXByteRange;

static NSUInteger pixel_bytes(MTLPixelFormat format)
{
    switch (format) {
    case MTLPixelFormatA8Unorm: case MTLPixelFormatR8Unorm: case MTLPixelFormatR8Unorm_sRGB:
    case MTLPixelFormatR8Snorm: case MTLPixelFormatR8Uint: case MTLPixelFormatR8Sint:
    case MTLPixelFormatStencil8:
        return 1;
    case MTLPixelFormatR16Unorm: case MTLPixelFormatR16Snorm: case MTLPixelFormatR16Uint:
    case MTLPixelFormatR16Sint: case MTLPixelFormatR16Float: case MTLPixelFormatRG8Unorm:
    case MTLPixelFormatRG8Unorm_sRGB: case MTLPixelFormatRG8Snorm: case MTLPixelFormatRG8Uint:
    case MTLPixelFormatRG8Sint: case MTLPixelFormatB5G6R5Unorm: case MTLPixelFormatA1BGR5Unorm:
    case MTLPixelFormatABGR4Unorm: case MTLPixelFormatBGR5A1Unorm: case MTLPixelFormatDepth16Unorm:
        return 2;
    case MTLPixelFormatR32Uint: case MTLPixelFormatR32Sint: case MTLPixelFormatR32Float:
    case MTLPixelFormatRG16Unorm: case MTLPixelFormatRG16Snorm: case MTLPixelFormatRG16Uint:
    case MTLPixelFormatRG16Sint: case MTLPixelFormatRG16Float: case MTLPixelFormatRGBA8Unorm:
    case MTLPixelFormatRGBA8Unorm_sRGB: case MTLPixelFormatRGBA8Snorm: case MTLPixelFormatRGBA8Uint:
    case MTLPixelFormatRGBA8Sint: case MTLPixelFormatBGRA8Unorm: case MTLPixelFormatBGRA8Unorm_sRGB:
    case MTLPixelFormatRGB10A2Unorm: case MTLPixelFormatRGB10A2Uint: case MTLPixelFormatRG11B10Float:
    case MTLPixelFormatRGB9E5Float: case MTLPixelFormatBGR10A2Unorm: case MTLPixelFormatDepth32Float:
        return 4;
    case MTLPixelFormatRG32Uint: case MTLPixelFormatRG32Sint: case MTLPixelFormatRG32Float:
    case MTLPixelFormatRGBA16Unorm: case MTLPixelFormatRGBA16Snorm: case MTLPixelFormatRGBA16Uint:
    case MTLPixelFormatRGBA16Sint: case MTLPixelFormatRGBA16Float:
        return 8;
    case MTLPixelFormatRGBA32Uint: case MTLPixelFormatRGBA32Sint: case MTLPixelFormatRGBA32Float:
        return 16;
    default:
        return 0; /* packed, compressed or depth/stencil: whole rows */
    }
}

@interface AppleGFXDownloadRecorder : NSObject {
@public
    id inner;
    id target;
    AppleGFXByteRange *ranges;
    size_t count, capacity;
    BOOL unknown;
}
@end
@implementation AppleGFXDownloadRecorder
- (void)dealloc { free(ranges); [inner release]; [target release]; [super dealloc]; }
- (void)add:(NSUInteger)offset length:(NSUInteger)length
{
    if (!length) return;
    if (count == capacity) {
        size_t grown = capacity ? capacity * 2 : 64;
        AppleGFXByteRange *next = realloc(ranges, grown * sizeof(*ranges));
        if (!next) { unknown = YES; return; }
        ranges = next; capacity = grown;
    }
    ranges[count++] = (AppleGFXByteRange){offset, length};
}
- (void)texture:(id<MTLTexture>)texture size:(MTLSize)size buffer:(id<MTLBuffer>)buffer
         offset:(NSUInteger)offset bytesPerRow:(NSUInteger)bytesPerRow
  bytesPerImage:(NSUInteger)bytesPerImage
{
    if (buffer != target) return;
    NSUInteger pixel = pixel_bytes(texture.pixelFormat);
    NSUInteger row = pixel ? size.width * pixel : bytesPerRow;
    if (!row || row > bytesPerRow) row = bytesPerRow;
    NSUInteger depth = size.depth ? size.depth : 1, height = size.height ? size.height : 1;
    if (!pixel && !bytesPerRow) { unknown = YES; return; }
    /* One span from the first texel to the last row's end. Row and image
     * padding lie inside the texture's own layout; only the tail after the
     * last row (the 4 KiB rounding) belongs to other guest data. Per-row
     * ranges would turn one padded download into one blit per row. */
    NSUInteger last = (depth - 1) * bytesPerImage + (height - 1) * bytesPerRow;
    [self add:offset length:last + row];
}
- (void)copyFromTexture:(id<MTLTexture>)t sourceSlice:(NSUInteger)ss sourceLevel:(NSUInteger)sl
           sourceOrigin:(MTLOrigin)so sourceSize:(MTLSize)size toBuffer:(id<MTLBuffer>)b
      destinationOffset:(NSUInteger)o destinationBytesPerRow:(NSUInteger)bpr
destinationBytesPerImage:(NSUInteger)bpi
{
    [self texture:t size:size buffer:b offset:o bytesPerRow:bpr bytesPerImage:bpi];
    [inner copyFromTexture:t sourceSlice:ss sourceLevel:sl sourceOrigin:so sourceSize:size
                  toBuffer:b destinationOffset:o destinationBytesPerRow:bpr destinationBytesPerImage:bpi];
}
- (void)copyFromTexture:(id<MTLTexture>)t sourceSlice:(NSUInteger)ss sourceLevel:(NSUInteger)sl
           sourceOrigin:(MTLOrigin)so sourceSize:(MTLSize)size toBuffer:(id<MTLBuffer>)b
      destinationOffset:(NSUInteger)o destinationBytesPerRow:(NSUInteger)bpr
destinationBytesPerImage:(NSUInteger)bpi options:(MTLBlitOption)options
{
    /* Depth or stencil from a combined format: rows are whole bytesPerRow. */
    if (options) [self texture:nil size:size buffer:b offset:o bytesPerRow:bpr bytesPerImage:bpi];
    else [self texture:t size:size buffer:b offset:o bytesPerRow:bpr bytesPerImage:bpi];
    [inner copyFromTexture:t sourceSlice:ss sourceLevel:sl sourceOrigin:so sourceSize:size
                  toBuffer:b destinationOffset:o destinationBytesPerRow:bpr destinationBytesPerImage:bpi
                   options:options];
}
- (void)copyFromBuffer:(id<MTLBuffer>)src sourceOffset:(NSUInteger)so toBuffer:(id<MTLBuffer>)dst
     destinationOffset:(NSUInteger)o size:(NSUInteger)size
{
    if (dst == target) [self add:o length:size];
    [inner copyFromBuffer:src sourceOffset:so toBuffer:dst destinationOffset:o size:size];
}
- (void)fillBuffer:(id<MTLBuffer>)b range:(NSRange)range value:(uint8_t)value
{
    if (b == target) [self add:range.location length:range.length];
    [inner fillBuffer:b range:range value:value];
}
- (BOOL)conformsToProtocol:(Protocol *)p { return [inner conformsToProtocol:p] || [super conformsToProtocol:p]; }
- (BOOL)respondsToSelector:(SEL)s { return [super respondsToSelector:s] || [inner respondsToSelector:s]; }
- (id)forwardingTargetForSelector:(SEL)s
{
    /* Anything else that could write the target is unknown: fall back to
     * nothing rather than guessing (see download_recorded_ranges). */
    if (s == sel_registerName("fillBuffer:range:pattern4:")) unknown = YES;
    return inner;
}
- (NSMethodSignature *)methodSignatureForSelector:(SEL)s
{
    return [super methodSignatureForSelector:s] ?: [(id)inner methodSignatureForSelector:s];
}
- (void)forwardInvocation:(NSInvocation *)invocation { [invocation invokeWithTarget:inner]; }
@end

static int compare_ranges(const void *a, const void *b)
{
    NSUInteger x = ((const AppleGFXByteRange *)a)->offset, y = ((const AppleGFXByteRange *)b)->offset;
    return x < y ? -1 : x > y;
}

/* Copy only [ranges] of a shadowed buffer back to the guest pages behind it. */
static void download_ranges(id<MTLBuffer> buffer, id<MTLBlitCommandEncoder> encoder,
                            AppleGFXByteRange *ranges, size_t count)
{
    AppleGFXLegacyShadow *shadow = objc_getAssociatedObject(buffer, &shadow_key);
    if (!shadow || !count) return;
    qsort(ranges, count, sizeof(*ranges), compare_ranges);
    size_t merged = 0;
    for (size_t i = 0; i < count; i++) {
        NSUInteger start = ranges[i].offset, end;
        if (start >= shadow->length) continue;
        end = MIN(shadow->length, start + ranges[i].length);
        if (merged && start <= ranges[merged - 1].offset + ranges[merged - 1].length) {
            NSUInteger prevEnd = ranges[merged - 1].offset + ranges[merged - 1].length;
            if (end > prevEnd) ranges[merged - 1].length = end - ranges[merged - 1].offset;
        } else {
            ranges[merged++] = (AppleGFXByteRange){start, end - start};
        }
    }
    /* Walk the guest segments (ARM64 page runs or Intel page aliases) in
     * buffer order alongside the sorted ranges. */
#if defined(__arm64__)
    size_t segments = shadow->runCount;
#else
    size_t segments = shadow->pages.count;
#endif
    NSUInteger segmentStart = 0;
    size_t r = 0;
    for (size_t i = 0; i < segments && r < merged; i++) {
#if defined(__arm64__)
        id<MTLBuffer> guest = shadow->runs[i].buffer;
        NSUInteger guestOffset = shadow->runs[i].offset;
        NSUInteger segmentLength = MIN(shadow->runs[i].length, shadow->length - segmentStart);
#else
        id<MTLBuffer> guest = shadow->pages[i];
        NSUInteger guestOffset = 0;
        NSUInteger segmentLength = MIN(guest.length, shadow->length - segmentStart);
#endif
        NSUInteger segmentEnd = segmentStart + segmentLength;
        while (r < merged && ranges[r].offset < segmentEnd) {
            NSUInteger from = MAX(ranges[r].offset, segmentStart);
            NSUInteger to = MIN(ranges[r].offset + ranges[r].length, segmentEnd);
            if (to > from)
                [encoder copyFromBuffer:buffer sourceOffset:from toBuffer:guest
                      destinationOffset:guestOffset + (from - segmentStart) size:to - from];
            if (ranges[r].offset + ranges[r].length <= segmentEnd) r++;
            else break;
        }
        segmentStart = segmentEnd;
    }
}

static void transfer(id<MTLBuffer> buffer, id<MTLBlitCommandEncoder> encoder, BOOL upload)
{
    transfer_with_baseline(buffer, encoder, upload, NO);
}

static BOOL cpu_paging(id self, SEL cmd) { return NO; }
static BOOL needs_sync(id self, SEL cmd)
{
    return objc_getAssociatedObject(object_getIvar(self, shared_buffer), &shadow_key) != nil;
}
static void prepare(id self, SEL cmd, id encoder)
{
    send_id(self, "ensurePhysical");
    transfer_with_baseline(object_getIvar(self, shared_buffer), encoder, YES, YES);
}
static void synchronize(id self, SEL cmd, id encoder)
{
    /* Shared storage can be CPU-written in disjoint regions while the GPU is
     * using it. Whole-buffer scatter clobbers those writes. The execution tail
     * selectively scatters GPU-changed bytes before publishing completion.
     * During suspend, vCPUs are halted so a full shadow writeback is safe and
     * guarantees GPU-resident shared buffer contents are present in RAM. */
    if (__atomic_load_n(&g_shadow_suspending, __ATOMIC_ACQUIRE)) {
        __atomic_fetch_add(&g_susp_shared, 1, __ATOMIC_RELAXED);
        transfer(object_getIvar(self, shared_buffer), encoder, NO);
    }
}

static id<MTLComputePipelineState> scatter_pipeline(id<MTLDevice> device)
{
    @synchronized (device) {
        id pipeline = objc_getAssociatedObject(device, &pipeline_key);
        if (pipeline) return pipeline;
        NSError *error = nil;
        id<MTLLibrary> library = [device newLibraryWithSource:
            @"#include <metal_stdlib>\nusing namespace metal;\n"
             "kernel void scatter(device const uchar *after [[buffer(0)]],"
             "device const uchar *before [[buffer(1)]],"
             "device uchar *guest [[buffer(2)]],"
             "constant uint &byteLen [[buffer(3)]],"
             "uint gid [[thread_position_in_grid]])"
             "{ uint base = gid * 4;"
             "  if (base + 4 <= byteLen) {"
             "    uchar4 a = *(device const uchar4 *)(after + base);"
             "    uchar4 b = *(device const uchar4 *)(before + base);"
             "    if (any(a != b)) {"
             "      if (a.x != b.x) guest[base + 0] = a.x;"
             "      if (a.y != b.y) guest[base + 1] = a.y;"
             "      if (a.z != b.z) guest[base + 2] = a.z;"
             "      if (a.w != b.w) guest[base + 3] = a.w;"
             "    }"
             "  } else {"
             "    for (uint k = base; k < byteLen; k++) {"
             "      if (after[k] != before[k]) guest[k] = after[k];"
             "    }"
             "  } }"
            options:nil error:&error];
        id function = [library newFunctionWithName:@"scatter"];
        pipeline = function ? [device newComputePipelineStateWithFunction:function
            error:&error] : nil;
        [function release]; [library release];
        if (!pipeline) [NSException raise:NSInternalInconsistencyException
            format:@"PVG selective scatter compile failed: %@", error];
        objc_setAssociatedObject(device, &pipeline_key, pipeline,
                                 OBJC_ASSOCIATION_RETAIN_NONATOMIC);
        [pipeline release];
        return pipeline;
    }
}
static id<MTLComputePipelineState> copy_pipeline(id<MTLDevice> device)
{
    @synchronized (device) {
        id pipeline = objc_getAssociatedObject(device, &copy_pipeline_key);
        if (pipeline) return pipeline;
        NSError *error = nil;
        id<MTLLibrary> library = [device newLibraryWithSource:
            @"#include <metal_stdlib>\nusing namespace metal;\n"
             "kernel void copy_bytes(device const uchar *src [[buffer(0)]],"
             "device uchar *dst [[buffer(1)]], uint i [[thread_position_in_grid]])"
             "{ dst[i] = src[i]; }"
            options:nil error:&error];
        id function = [library newFunctionWithName:@"copy_bytes"];
        pipeline = function ? [device newComputePipelineStateWithFunction:function
            error:&error] : nil;
        [function release]; [library release];
        if (!pipeline) [NSException raise:NSInternalInconsistencyException
            format:@"PVG compute copy compile failed: %@", error];
        objc_setAssociatedObject(device, &copy_pipeline_key, pipeline,
                                 OBJC_ASSOCIATION_RETAIN_NONATOMIC);
        [pipeline release];
        return pipeline;
    }
}
static void compute_transfer(id<MTLBuffer> buffer, id<MTLComputeCommandEncoder> encoder, BOOL upload)
{
    AppleGFXLegacyShadow *shadow = objc_getAssociatedObject(buffer, &shadow_key);
    if (!shadow) return;
    [encoder setComputePipelineState:copy_pipeline(buffer.device)];
    NSUInteger offset = 0;
#if defined(__arm64__)
    for (size_t i = 0; i < shadow->runCount; i++) {
        AppleGFXArm64MetalRun *r = &shadow->runs[i];
        NSUInteger size = MIN(r->length, shadow->length - offset);
        if (upload) {
            [encoder setBuffer:r->buffer offset:r->offset atIndex:0];
            [encoder setBuffer:buffer offset:offset atIndex:1];
        } else {
            [encoder setBuffer:buffer offset:offset atIndex:0];
            [encoder setBuffer:r->buffer offset:r->offset atIndex:1];
        }
        [encoder dispatchThreads:MTLSizeMake(size, 1, 1)
           threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
        offset += size;
    }
#else
    for (id<MTLBuffer> page in shadow->pages) {
        NSUInteger size = MIN(page.length, shadow->length - offset);
        if (upload) {
            [encoder setBuffer:page offset:0 atIndex:0];
            [encoder setBuffer:buffer offset:offset atIndex:1];
        } else {
            [encoder setBuffer:buffer offset:offset atIndex:0];
            [encoder setBuffer:page offset:0 atIndex:1];
        }
        [encoder dispatchThreads:MTLSizeMake(size, 1, 1)
           threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
        offset += size;
    }
#endif
}
static void backing_prepare(id self, SEL cmd, id encoder)
{
    if (!resource_flag(self, host_valid_ivar)) {
        send_id(self, "ensurePhysical");
        Ivar ivar = class_getInstanceVariable(object_getClass(self), "_transferBuffer");
        transfer(object_getIvar(self, ivar), encoder, YES);
    }
    ((void (*)(id, SEL, id))original_backing_prepare)(self, cmd, encoder);
}
static void backing_sync(id self, SEL cmd, id encoder)
{
    BOOL needsSync = !resource_flag(self, guest_valid_ivar);
    ((void (*)(id, SEL, id))original_backing_sync)(self, cmd, encoder);
    if (needsSync) {
        if (__atomic_load_n(&g_shadow_suspending, __ATOMIC_RELAXED))
            __atomic_fetch_add(&g_susp_backing, 1, __ATOMIC_RELAXED);
        Ivar ivar = class_getInstanceVariable(object_getClass(self), "_transferBuffer");
        transfer(object_getIvar(self, ivar), encoder, NO);
    }
}

/* PGPrivateBufferResource owns its own transfer buffer and does not inherit
 * PGBackingResource's paging methods. The donor's ensurePhysical creates that
 * legacy mapping; mirror it around the donor's ordinary private-buffer blits.
 * Unlike shared buffers, managed/private staging follows explicit ownership. */
static void private_prepare(id self, SEL cmd, id encoder)
{
    send_id(self, "devolatilize");
    if (!resource_flag(self, host_valid_ivar)) {
        send_id(self, "ensurePhysical");
        Ivar ivar = class_getInstanceVariable(object_getClass(self), "_transferBuffer");
        transfer(object_getIvar(self, ivar), encoder, YES);
    }
    ((void (*)(id, SEL, id))original_private_prepare)(self, cmd, encoder);
}
static void private_sync(id self, SEL cmd, id encoder)
{
    BOOL needsSync = !resource_flag(self, guest_valid_ivar);
    ((void (*)(id, SEL, id))original_private_sync)(self, cmd, encoder);
    if (needsSync) {
        if (__atomic_load_n(&g_shadow_suspending, __ATOMIC_RELAXED))
            __atomic_fetch_add(&g_susp_private, 1, __ATOMIC_RELAXED);
        Ivar ivar = class_getInstanceVariable(object_getClass(self), "_transferBuffer");
        transfer(object_getIvar(self, ivar), encoder, NO);
    }
}

static void heap_prepare(id self, SEL cmd, id encoder)
{
    send_id(self, "devolatilize");
    if (!resource_flag(self, host_valid_ivar)) {
        send_id(self, "ensurePhysical");
        Ivar ivar = class_getInstanceVariable(object_getClass(self), "_transferBuffer");
        transfer(object_getIvar(self, ivar), encoder, YES);
    }
    ((void (*)(id, SEL, id))original_heap_prepare)(self, cmd, encoder);
}
static void heap_sync(id self, SEL cmd, id encoder)
{
    BOOL needsSync = !resource_flag(self, guest_valid_ivar);
    ((void (*)(id, SEL, id))original_heap_sync)(self, cmd, encoder);
    if (needsSync) {
        if (__atomic_load_n(&g_shadow_suspending, __ATOMIC_RELAXED))
            __atomic_fetch_add(&g_susp_heap, 1, __ATOMIC_RELAXED);
        Ivar ivar = class_getInstanceVariable(object_getClass(self), "_transferBuffer");
        transfer(object_getIvar(self, ivar), encoder, NO);
    }
}
static void compute_texture_page(id self, SEL cmd, id encoder, BOOL download)
{
    Ivar ivar = class_getInstanceVariable(object_getClass(self), "_transferBuffer");
    if (!ivar) abort();
    id buffer = object_getIvar(self, ivar);
    if (!download) compute_transfer(buffer, encoder, YES);
    ((void (*)(id, SEL, id, BOOL))original_compute_texture_page)(self, cmd, encoder, download);
    if (download) {
        if (__atomic_load_n(&g_shadow_suspending, __ATOMIC_RELAXED))
            __atomic_fetch_add(&g_susp_ctex, 1, __ATOMIC_RELAXED);
        compute_transfer(object_getIvar(self, ivar), encoder, NO);
    }
}

/* These texture classes inherit PGTextureResource, not PGBackingResource.
 * Hook the actual paging operation, inside the donor's validity checks, so
 * already-valid GPU textures are not overwritten by stale guest bytes.
 * Compute paging is deliberately excluded: a compute encoder cannot blit. */
static const char *texture_classes[] = {
    "PGSinglePlaneTextureResource",
    "PGDualPlaneBlitTextureResource",
    "PGSinglePlaneSharedTextureBackingResource",
    "PGDualPlaneSharedTextureBackingResource",
};
static IMP original_texture_page[4];
static void texture_page(unsigned index, id self, SEL cmd, id encoder,
                         BOOL download)
{
    Ivar ivar = class_getInstanceVariable(object_getClass(self), "_transferBuffer");
    if (!ivar) abort();
    id buffer = object_getIvar(self, ivar);
    if (!download) {
        transfer(buffer, encoder, YES);
        ((void (*)(id, SEL, id, BOOL))original_texture_page[index])(
            self, cmd, encoder, download);
        return;
    }
    if (__atomic_load_n(&g_shadow_suspending, __ATOMIC_RELAXED))
        __atomic_fetch_add(&g_susp_tex, 1, __ATOMIC_RELAXED);
    if (!objc_getAssociatedObject(buffer, &shadow_key)) {
        /* Zero-copy: the GPU writes guest memory directly. */
        ((void (*)(id, SEL, id, BOOL))original_texture_page[index])(
            self, cmd, encoder, download);
        return;
    }
    AppleGFXDownloadRecorder *recorder = [AppleGFXDownloadRecorder new];
    recorder->inner = [encoder retain];
    recorder->target = [buffer retain];
    ((void (*)(id, SEL, id, BOOL))original_texture_page[index])(
        self, cmd, recorder, download);
    /* The donor may have replaced its transfer buffer while paging. */
    id current = object_getIvar(self, ivar);
    if (current == buffer && !recorder->unknown && recorder->count) {
        download_ranges(buffer, encoder, recorder->ranges, recorder->count);
    } else {
        static unsigned skipped;
        if (__atomic_fetch_add(&skipped, 1, __ATOMIC_RELAXED) < 8)
            fprintf(stderr, "PVG texture download skipped: %s wrote its transfer buffer "
                    "through an unrecorded path\n", object_getClassName(self));
    }
    [recorder release];
}
static void resource_evict_encoder(id self, SEL cmd, id encoder)
{
    if (__atomic_load_n(&g_shadow_suspending, __ATOMIC_RELAXED))
        __atomic_fetch_add(&g_susp_evict, 1, __ATOMIC_RELAXED);
    ((void (*)(id, SEL, id))original_evict_encoder)(self, cmd, encoder);
}
static void resource_sync_cpu(id self, SEL cmd)
{
    if (__atomic_load_n(&g_shadow_suspending, __ATOMIC_RELAXED))
        __atomic_fetch_add(&g_susp_cpu_sync, 1, __ATOMIC_RELAXED);
    ((void (*)(id, SEL))original_sync_cpu)(self, cmd);
}
#define TEXTURE_PAGE_WRAPPER(N) \
static void texture_page_##N(id self, SEL cmd, id encoder, BOOL download) \
{ texture_page(N, self, cmd, encoder, download); }
TEXTURE_PAGE_WRAPPER(0)
TEXTURE_PAGE_WRAPPER(1)
TEXTURE_PAGE_WRAPPER(2)
TEXTURE_PAGE_WRAPPER(3)
#undef TEXTURE_PAGE_WRAPPER

/* Verified donor PGResourceList vtable returns id | flags << 32. */
typedef struct LegacyResourceList {
    uint64_t (**vtable)(void *, uint64_t);
    uint64_t count;
} LegacyResourceList;
typedef struct ShadowResourceList {
    LegacyResourceList base;
    LegacyResourceList *original;
    id task;
} ShadowResourceList;
static uint64_t get_entry(void *list, uint64_t index)
{
    ShadowResourceList *wrapper = list;
    uint64_t entry = wrapper->original->vtable[0](wrapper->original, index);
    // Resolve only when the donor enumerates: doExecIndirect first refreshes
    // the object list. Eager resolution before that initialization is invalid.
    id resource = ((id (*)(id, SEL, uint32_t))objc_msgSend)(wrapper->task,
        sel_registerName("getHostResource:"), (uint32_t)entry);
    /* Shared storage relies on coherence: even GPU-written buffers can arrive
     * with flags=0 (verified with a compute output buffer). Request download
     * for every shared buffer, not only those explicitly marked GPU-written.
     * First enumeration precedes ensurePhysical, so do not require an existing
     * shadow here. needsSync filters zero-copy maps after initialization. */
    if ([resource isKindOfClass:NSClassFromString(@"PGSharedBufferResource")])
        entry |= UINT64_C(4) << 32;
    return entry;
}

static void execute(id self, SEL cmd, uint32_t count, void *commands,
                    LegacyResourceList *resources, id event, uint64_t *value,
                    void (^completion)(uint32_t, NSError *))
{
    uint64_t (*vtable[])(void *, uint64_t) = {get_entry};
    ShadowResourceList list = {{vtable, resources->count}, resources, self};
    @synchronized (self) {
        AppleGFXShadowOrder *order = objc_getAssociatedObject(self, &order_key);
        if (!order) {
            order = [AppleGFXShadowOrder new];
            order->event = [send_id(self, "mtlDevice") newEvent];
            if (!order->event) abort();
            objc_setAssociatedObject(self, &order_key, order,
                                     OBJC_ASSOCIATION_RETAIN_NONATOMIC);
            [order release];
        }
        id device = send_id(self, "device");
        Ivar paging = class_getInstanceVariable(object_getClass(self), "_pagingQueue");
        if (!paging) abort();
        id<MTLCommandQueue> pagingQueue = object_getIvar(self, paging);
        id<MTLCommandQueue> execQueue = send_id(device, "execQueue");
        id<MTLCommandQueue> blitDownQueue = send_id(device, "blitDownQueue");
        uint64_t completed;
        @synchronized (order) { completed = order->completedValue; }
        if (order->value > completed) {
            /* Donor FIFO event signals rendering completion, not completion
             * of our additional scatter on blitDownQueue. Fence paging and
             * execution queues that differ from blitDownQueue; an in-order
             * shared queue already orders every commit after the scatter. */
            id<MTLCommandQueue> queues[] = {pagingQueue, execQueue};
            for (unsigned i = 0; i < 2; i++) {
                if (!queues[i] || queues[i] == blitDownQueue) continue;
                if (i == 1 && queues[1] == queues[0]) continue;
                id<MTLCommandBuffer> barrier = [queues[i] commandBuffer];
                [barrier encodeWaitForEvent:order->event value:order->value];
                [barrier commit];
            }
        }
        AppleGFXShadowCompletion *done = [AppleGFXShadowCompletion new];
        done->callback = [completion copy];
        guest_render_depth++;
        @try {
        ((void (*)(id, SEL, uint32_t, void *, void *, id, uint64_t *, id))
            original_exec)(self, cmd, count, commands, &list, event, value,
                ^(uint32_t result, NSError *error) {
                    [done finishDonor:YES result:result error:error];
                });
        } @finally {
            guest_render_depth--;
        }
        NSMutableSet *buffers = [NSMutableSet set];
        for (uint64_t i = 0; i < resources->count; i++) {
            uint64_t entry = resources->vtable[0](resources, i);
            id resource = ((id (*)(id, SEL, uint32_t))objc_msgSend)(self,
                sel_registerName("getExistingHostResource:"), (uint32_t)entry);
            if (![resource isKindOfClass:NSClassFromString(@"PGSharedBufferResource")]) continue;
            id buffer = object_getIvar(resource, shared_buffer);
            if (objc_getAssociatedObject(buffer, &shadow_key)) [buffers addObject:buffer];
        }
        if (!buffers.count) {
            /* No extra GPU writes: donor completion is sufficient. Keep the
             * last real scatter fence for later submissions, but do not add
             * an empty blitDown submission or advance its sequence. */
            [done finishDonor:NO result:0 error:nil];
            [done release];
            return;
        }
        id<MTLCommandBuffer> tail = [blitDownQueue commandBuffer];
        if (blitDownQueue != execQueue) {
            [tail encodeWaitForEvent:event value:*value];
        }
        if (buffers.count) {
            id<MTLComputeCommandEncoder> compute = [tail computeCommandEncoder];
            [compute setComputePipelineState:scatter_pipeline(send_id(self, "mtlDevice"))];
            for (id<MTLBuffer> buffer in buffers) {
                AppleGFXLegacyShadow *shadow = objc_getAssociatedObject(buffer, &shadow_key);
                if (!shadow || !shadow->baseline) continue;
                NSUInteger offset = 0;
#if defined(__arm64__)
                for (size_t ri = 0; ri < shadow->runCount; ri++) {
                    AppleGFXArm64MetalRun *r = &shadow->runs[ri];
                    NSUInteger size = MIN(r->length, shadow->length - offset);
                    uint32_t byteLen = (uint32_t)size;
                    NSUInteger quads = (size + 3) / 4;
                    if (!quads) { offset += size; continue; }
                    [compute setBuffer:buffer offset:offset atIndex:0];
                    [compute setBuffer:shadow->baseline offset:offset atIndex:1];
                    [compute setBuffer:r->buffer offset:r->offset atIndex:2];
                    [compute setBytes:&byteLen length:sizeof(byteLen) atIndex:3];
                    [compute dispatchThreads:MTLSizeMake(quads, 1, 1)
                        threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
                    offset += size;
                }
#else
                for (id<MTLBuffer> page in shadow->pages) {
                    NSUInteger size = MIN(page.length, shadow->length - offset);
                    uint32_t byteLen = (uint32_t)size;
                    NSUInteger quads = (size + 3) / 4;
                    if (!quads) { offset += size; continue; }
                    [compute setBuffer:buffer offset:offset atIndex:0];
                    [compute setBuffer:shadow->baseline offset:offset atIndex:1];
                    [compute setBuffer:page offset:0 atIndex:2];
                    [compute setBytes:&byteLen length:sizeof(byteLen) atIndex:3];
                    [compute dispatchThreads:MTLSizeMake(quads, 1, 1)
                        threadsPerThreadgroup:MTLSizeMake(256, 1, 1)];
                    offset += size;
                }
#endif
            }
            [compute endEncoding];
        }
        BOOL needOrderFence = (pagingQueue && pagingQueue != blitDownQueue) ||
                              (execQueue && execQueue != blitDownQueue);
        uint64_t submitted = 0;
        if (needOrderFence) {
            submitted = ++order->value;
            [tail encodeSignalEvent:order->event value:submitted];
        }
        [tail addCompletedHandler:^(id<MTLCommandBuffer> command) {
            /* Only successful GPU completion retires a dependency. The
             * callback retains order; publish under its own short lock, not
             * the task lock held by submission. Never erase an in-flight
             * newer fence, and keep error paths conservatively fenced. */
            if (needOrderFence && command.status == MTLCommandBufferStatusCompleted) {
                @synchronized (order) {
                    order->completedValue = MAX(order->completedValue, submitted);
                }
            }
            [done finishDonor:NO result:0 error:command.error];
        }];
        [tail commit];
        [done release];
    }
}

static IMP replace(Class cls, const char *name, IMP replacement)
{
    SEL selector = sel_registerName(name);
    Method method = class_getInstanceMethod(cls, selector);
    if (!method) abort();
    IMP old = method_getImplementation(method);
    class_replaceMethod(cls, selector, replacement, method_getTypeEncoding(method));
    return old;
}

#include "apple-gfx-classic-shadow.h"

#ifdef APPLE_GFX_SHADOW_STANDALONE
__attribute__((constructor))
#endif
void apple_gfx_legacy_shadow_install(void)
{
    static bool installed = false;
    if (installed) {
        return;
    }
    installed = true;
    Class task = NSClassFromString(@"PGLocalTask");
    Class shared = NSClassFromString(@"PGSharedBufferResource");
    if (!getenv("PVG_LEGACY_SHADOW")) return;
    if (getenv("PVG_CAPTURE_LIBRARIES") || (PVGHostRepairLibrary && getenv("PVG_HOST_AIR_LLVM"))) {
        id<MTLDevice> device = MTLCreateSystemDefaultDevice();
        original_library_data = replace(object_getClass(device),
            "newLibraryWithData:error:", (IMP)capture_library_data);
        [device release];
    }
    const char *preserve = getenv("PVG_PRESERVE_IOSURFACE");
    preserve_iosurface_dontcare = (preserve && strcmp(preserve, "0") != 0);
#if defined(__arm64__)
    if (1) {
#else
    if (preserve_iosurface_dontcare) {
#endif
        id<MTLDevice> device = MTLCreateSystemDefaultDevice();
        id<MTLCommandQueue> queue = [device newCommandQueue];
        id buffer = [queue commandBuffer];
        original_render_encoder = replace(object_getClass(buffer),
            "renderCommandEncoderWithDescriptor:", (IMP)preserving_render_encoder);
        [queue release];
        [device release];
    }
    /* The Metal hooks above apply to every framework. Older frameworks have
     * a different native preparation/completion interface. */
    if (!task || !shared) {
        if (classic_shadow_install()) return;
        fprintf(stderr, "PVG legacy shadow: framework has no legacy task classes; shadow disabled\n");
        return;
    }
    Class resCls = NSClassFromString(@"PGResource");
    if (resCls) {
        host_valid_ivar = class_getInstanceVariable(resCls, "_hostValid");
        guest_valid_ivar = class_getInstanceVariable(resCls, "_guestValid");
    }
    shared_buffer = class_getInstanceVariable(shared, "_buffer");
    if (!shared_buffer) abort();
    replace(task, "newLegacyBufferForVirtualPage:length:", (IMP)legacy_buffer);
    replace(shared, "prepareInEncoder:", (IMP)prepare);
    replace(shared, "synchronizeInEncoder:", (IMP)synchronize);
    /* macOS 26 adds CPU paging for shared buffers; keep the encoder path we
     * shadow. Earlier frameworks (macOS 15) only have the encoder path. */
    if (class_getInstanceMethod(shared, sel_registerName("needsCPUPaging")))
        replace(shared, "needsCPUPaging", (IMP)cpu_paging);
    replace(shared, "needsSync", (IMP)needs_sync);
    original_needs_prepare = replace(shared, "needsPrepare", (IMP)needs_prepare);
    Class backing = NSClassFromString(@"PGBackingResource");
    if (backing && class_getInstanceMethod(backing, sel_registerName("prepareInEncoder:"))) {
        original_backing_prepare = replace(backing, "prepareInEncoder:", (IMP)backing_prepare);
        original_backing_sync = replace(backing, "synchronizeInEncoder:", (IMP)backing_sync);
    }
    if (resCls) {
        if (class_getInstanceMethod(resCls, sel_registerName("evictInEncoder:")))
            original_evict_encoder = replace(resCls, "evictInEncoder:", (IMP)resource_evict_encoder);
        if (class_getInstanceMethod(resCls, sel_registerName("synchronizeWithCPU")))
            original_sync_cpu = replace(resCls, "synchronizeWithCPU", (IMP)resource_sync_cpu);
    }
#if defined(__arm64__)
    if (1) {
#else
    if (getenv("PVG_SHADOW_PRIVATE_PAGING")) {
#endif
        Class private = NSClassFromString(@"PGPrivateBufferResource");
        if (private && class_getInstanceVariable(private, "_transferBuffer")) {
            original_private_prepare = replace(private, "prepareInEncoder:", (IMP)private_prepare);
            original_private_sync = replace(private, "synchronizeInEncoder:", (IMP)private_sync);
        }
    }
    Class heap = NSClassFromString(@"PGLegacyHeapResource");
    if (heap && class_getInstanceVariable(heap, "_transferBuffer")) {
        original_heap_prepare = replace(heap, "prepareInEncoder:", (IMP)heap_prepare);
        original_heap_sync = replace(heap, "synchronizeInEncoder:", (IMP)heap_sync);
    }
#if defined(__arm64__)
    if (1) {
#else
    if (getenv("PVG_SHADOW_TEXTURE_PAGING")) {
#endif
        IMP hooks[] = {(IMP)texture_page_0, (IMP)texture_page_1,
                       (IMP)texture_page_2, (IMP)texture_page_3};
        for (unsigned i = 0; i < 4; i++) {
            Class cls = objc_getClass(texture_classes[i]);
            if (!cls || !class_getInstanceVariable(cls, "_transferBuffer")) abort();
            original_texture_page[i] = replace(cls,
                "pageTextureInEncoder:isDownload:", hooks[i]);
        }
        Class dualCompute = objc_getClass("PGDualPlaneComputeTextureResource");
        if (dualCompute && class_getInstanceVariable(dualCompute, "_transferBuffer")) {
            original_compute_texture_page = replace(dualCompute,
                "pageTextureInEncoder:isDownload:", (IMP)compute_texture_page);
        }
    }
    original_exec = replace(task,
        "doExecIndirect:cmdBuffers:resourceList:fifoEvent:fifoEventValue:completionHandler:",
        (IMP)execute);
    fprintf(stderr, "PVG legacy shadow experiment enabled\n");
}
