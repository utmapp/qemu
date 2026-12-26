/* Local app integration; not an upstream contribution. SPDX-License-Identifier: MIT */
#ifndef APPLE_GFX_APP_H
#define APPLE_GFX_APP_H
#include "apple-gfx-app-wire.h"
#import <IOSurface/IOSurface.h>
#include <servers/bootstrap.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/mman.h>

/* Wire-compatible with Source/PassthroughOpenGL/display-surface-message.h. */
#define APPLE_GFX_APP_SURFACE_MSG_ID 0x56494d53u
#define APPLE_GFX_APP_SURFACE_SLOTS 3

typedef struct {
    mach_msg_header_t header;
    mach_msg_body_t body;
    mach_msg_port_descriptor_t surface;
    uint64_t generation, ticket;
    uint32_t slot, width, height, version;
} AppleGFXAppSurfaceFrameMsg;

typedef struct {
    mach_msg_header_t header;
    uint64_t generation, ticket;
    uint32_t slot, status;
} AppleGFXAppSurfaceReleaseMsg;

typedef struct {
    IOSurfaceRef surface;
    mach_port_t surface_port;
    id<MTLTexture> texture;
    uint32_t width, height;
    mach_port_t reply_port;
    dispatch_source_t reply_source;
    bool in_flight;
} AppleGFXAppSurfaceSlot;

typedef struct AppleGFXApp {
    int fd;
    void *memory;
    id<MTLBuffer> buffer;
    id<MTLTexture> legacy_texture;
    id<PGDisplay> pgdisp;
    dispatch_queue_t writer;
    dispatch_queue_t frames;
    uint64_t sequence;
    AppleGFXState *state;
    uint32_t frame_width;
    uint32_t frame_height;
    uint16_t refresh_hz;
    uint32_t power_epoch;
    bool power_sleeping;
    bool framework_sleeping;
    bool service_sleeping;
    bool frame_busy;
    bool frame_dirty;
    bool disable_iosurface;
    int cursor_visibility;
    mach_port_t surface_service_port;
    uint64_t surface_generation;
    uint64_t surface_ticket;
    AppleGFXAppSurfaceSlot surface_slots[APPLE_GFX_APP_SURFACE_SLOTS];
} AppleGFXApp;

#if defined(__arm64__)
void apple_gfx_arm64_sync_efi_framebuffers(void);
#endif

static uint16_t app_configured_refresh_hz(void)
{
    double host_hz = 60.0;
    CGDirectDisplayID host_display = CGMainDisplayID();
    CGDisplayModeRef host_mode = CGDisplayCopyDisplayMode(host_display);
    if (host_mode) {
        double mode_hz = CGDisplayModeGetRefreshRate(host_mode);
        if (mode_hz > 0.0) { host_hz = mode_hz; }
        CGDisplayModeRelease(host_mode);
    }
    const char *refresh_env = getenv("PVG_OOP_REFRESH_RATE");
    if (refresh_env && *refresh_env) {
        long parsed = strtol(refresh_env, NULL, 10);
        if (parsed >= 30 && parsed <= 240) { host_hz = (double)parsed; }
    }
    if (host_hz > 120.0) { return 120; }
    if (host_hz >= 60.0) { return (uint16_t)llround(host_hz); }
    return 60;
}

static void app_fail_at(const char *why, uint64_t a, uint64_t b)
{
    error_report("Virtual Intel Mac direct display disconnected or invalid (%s: a=0x%llx b=0x%llx errno=%d)",
                 why, (unsigned long long)a, (unsigned long long)b, errno);
    _exit(1);
}
#define app_fail() app_fail_at(__func__, __LINE__, 0)

static void app_send(AppleGFXApp *a, AppleGFXAppMessage message, NSData *pixels)
{
    [pixels retain];
    dispatch_async(a->writer, ^{
        AppleGFXAppMessage m = message;
        if (!apple_gfx_oop_io(a->fd, &m, sizeof(m), true) ||
            (pixels && !apple_gfx_oop_io(a->fd, (void *)pixels.bytes,
                                       pixels.length, true))) {
            app_fail();
        }
        [pixels release];
    });
}

/* PGDisplayDescriptor's serial frames queue serializes all state transitions. */
static void app_update_power(AppleGFXApp *a)
{
    bool sleeping = a->framework_sleeping || a->service_sleeping;
    if (a->power_sleeping == sleeping) {
        return;
    }
    a->power_sleeping = sleeping;
    if (a->power_epoch == UINT32_MAX) {
        app_fail();
    }
    uint32_t epoch = ++a->power_epoch;
    AppleGFXAppMessage message = { .magic = APPLE_GFX_APP_MAGIC,
        .operation = APPLE_GFX_APP_DISPLAY_POWER,
        .sequence = epoch, .width = sleeping };
    app_send(a, message, nil);
}

static void app_display_power(AppleGFXApp *a, bool sleeping)
{
    if (!a) { return; }
    a->framework_sleeping = sleeping;
    app_update_power(a);
}

static kern_return_t app_surface_send(mach_port_t destination, mach_port_t reply,
                                      mach_port_t surface_port, uint64_t generation,
                                      uint64_t ticket, uint32_t slot,
                                      uint32_t width, uint32_t height,
                                      mach_msg_timeout_t timeout)
{
    AppleGFXAppSurfaceFrameMsg m;
    memset(&m, 0, sizeof(m));
    if (!surface_port) { return KERN_INVALID_ARGUMENT; }
    m.header.msgh_bits = MACH_MSGH_BITS_COMPLEX |
        MACH_MSGH_BITS(MACH_MSG_TYPE_COPY_SEND, MACH_MSG_TYPE_MAKE_SEND_ONCE);
    m.header.msgh_size = sizeof(m);
    m.header.msgh_remote_port = destination;
    m.header.msgh_local_port = reply;
    m.header.msgh_id = APPLE_GFX_APP_SURFACE_MSG_ID;
    m.body.msgh_descriptor_count = 1;
    m.surface.name = surface_port;
    m.surface.disposition = MACH_MSG_TYPE_COPY_SEND;
    m.surface.type = MACH_MSG_PORT_DESCRIPTOR;
    m.generation = generation;
    m.ticket = ticket;
    m.slot = slot;
    m.width = width;
    m.height = height;
    m.version = 1;
    return mach_msg(&m.header, MACH_SEND_MSG | MACH_SEND_TIMEOUT,
                    sizeof(m), 0, MACH_PORT_NULL, timeout, MACH_PORT_NULL);
}

static bool app_surface_ensure_slot(AppleGFXAppSurfaceSlot *slot, id<MTLDevice> device,
                                    MTLTextureUsage usage, uint32_t width, uint32_t height)
{
    if (slot->surface && slot->surface_port && slot->texture &&
        slot->width == width && slot->height == height) {
        return true;
    }
    [slot->texture release];
    slot->texture = nil;
    if (slot->surface_port) {
        mach_port_deallocate(mach_task_self(), slot->surface_port);
        slot->surface_port = MACH_PORT_NULL;
    }
    if (slot->surface) { CFRelease(slot->surface); slot->surface = NULL; }
    slot->width = 0;
    slot->height = 0;
    size_t bpr = ((size_t)width * 4 + 63) & ~(size_t)63;
    NSDictionary *props = @{
        (id)kIOSurfaceWidth: @(width),
        (id)kIOSurfaceHeight: @(height),
        (id)kIOSurfaceBytesPerElement: @4,
        (id)kIOSurfaceBytesPerRow: @(bpr),
        (id)kIOSurfaceAllocSize: @(bpr * height),
        (id)kIOSurfacePixelFormat: @(0x42475241u), /* 'BGRA' */
    };
    IOSurfaceRef surf = IOSurfaceCreate((CFDictionaryRef)props);
    if (!surf) { return false; }
    mach_port_t sport = IOSurfaceCreateMachPort(surf);
    if (!sport) { CFRelease(surf); return false; }
    MTLTextureDescriptor *td = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
        width:width height:height mipmapped:NO];
    td.usage = usage | MTLTextureUsageShaderRead | MTLTextureUsageRenderTarget;
    td.storageMode = MTLStorageModeShared;
    id<MTLTexture> tex = [device newTextureWithDescriptor:td iosurface:surf plane:0];
    if (!tex) { mach_port_deallocate(mach_task_self(), sport); CFRelease(surf); return false; }
    slot->surface = surf;
    slot->surface_port = sport;
    slot->texture = tex;
    slot->width = width;
    slot->height = height;
    return true;
}

/* Must be called on a->frames serial queue. */
static void app_handle_new_frame(AppleGFXApp *a)
{
    AppleGFXState *s = a->state;
    id<PGDisplay> disp = a->pgdisp ?: s->pgdisp;
    if (!disp) { return; }
    app_display_power(a, false);

    if (a->surface_service_port != MACH_PORT_NULL) {
        int chosen = -1;
        for (int i = 0; i < APPLE_GFX_APP_SURFACE_SLOTS; i++) {
            if (!a->surface_slots[i].in_flight) { chosen = i; break; }
        }
        if (chosen < 0) { a->frame_dirty = true; return; }
        uint32_t width = a->frame_width, height = a->frame_height;
        AppleGFXAppSurfaceSlot *slot = &a->surface_slots[chosen];
        if (!app_surface_ensure_slot(slot, s->mtl, disp.minimumTextureUsage, width, height)) {
            return;
        }
#if defined(__arm64__)
        if (s->arm64_inproc) {
            apple_gfx_arm64_sync_efi_framebuffers();
        }
#endif
        id<MTLCommandBuffer> command = [s->mtl_queue commandBuffer];
        if (![disp encodeCurrentFrameToCommandBuffer:command texture:slot->texture
              region:MTLRegionMake2D(0, 0, width, height)]) {
            return;
        }
        slot->in_flight = true;
        uint64_t gen = a->surface_generation;
        uint64_t ticket = ++a->surface_ticket;
        uint32_t slot_idx = (uint32_t)chosen;
        [command addCompletedHandler:^(id<MTLCommandBuffer> completed) {
            if (completed.status != MTLCommandBufferStatusCompleted) {
                error_report("PVG direct IOSurface command buffer failed: status=%lu err=%s",
                             (unsigned long)completed.status,
                             completed.error ? completed.error.localizedDescription.UTF8String : "(nil)");
                dispatch_async(a->frames, ^{
                    slot->in_flight = false;
                    if (a->frame_dirty) { a->frame_dirty = false; app_handle_new_frame(a); }
                });
                return;
            }
            dispatch_async(a->frames, ^{
                if (a->surface_service_port == MACH_PORT_NULL ||
                    app_surface_send(a->surface_service_port, slot->reply_port,
                                     slot->surface_port, gen, ticket, slot_idx,
                                     width, height, 1000) != KERN_SUCCESS) {
                    slot->in_flight = false;
                    if (a->frame_dirty) { a->frame_dirty = false; app_handle_new_frame(a); }
                }
            });
        }];
        [command commit];
        return;
    }

    if (a->frame_busy) { a->frame_dirty = true; return; }
    uint32_t width = a->frame_width, height = a->frame_height;
    if (!a->legacy_texture) {
        MTLTextureDescriptor *td = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatBGRA8Unorm
            width:width height:height mipmapped:NO];
        td.usage = disp.minimumTextureUsage;
        a->legacy_texture = [s->mtl newTextureWithDescriptor:td];
        if (!a->legacy_texture) { app_fail(); }
    }
    a->frame_busy = true;
    uint32_t frame_power_epoch = a->power_epoch;
    size_t stride = ((size_t)width * 4 + 255) & ~(size_t)255;
#if defined(__arm64__)
    if (s->arm64_inproc) {
        apple_gfx_arm64_sync_efi_framebuffers();
    }
#endif
    id<MTLCommandBuffer> command = [s->mtl_queue commandBuffer];
    if (![disp encodeCurrentFrameToCommandBuffer:command texture:a->legacy_texture
          region:MTLRegionMake2D(0, 0, width, height)]) {
        a->frame_busy = false;
        return;
    }
    id<MTLBlitCommandEncoder> blit = [command blitCommandEncoder];
    [blit copyFromTexture:a->legacy_texture sourceSlice:0 sourceLevel:0
        sourceOrigin:MTLOriginMake(0, 0, 0)
        sourceSize:MTLSizeMake(width, height, 1)
        toBuffer:a->buffer destinationOffset:0
        destinationBytesPerRow:stride
        destinationBytesPerImage:stride * height];
    if (a->buffer.storageMode == MTLStorageModeManaged) {
        [blit synchronizeResource:a->buffer];
    }
    [blit endEncoding];
    [command addCompletedHandler:^(id<MTLCommandBuffer> completed) {
        if (completed.status != MTLCommandBufferStatusCompleted) {
            error_report("PVG direct legacy command buffer failed: status=%lu err=%s",
                         (unsigned long)completed.status,
                         completed.error ? completed.error.localizedDescription.UTF8String : "(nil)");
            dispatch_async(a->frames, ^{
                a->frame_busy = false;
                if (a->frame_dirty) { a->frame_dirty = false; app_handle_new_frame(a); }
            });
            return;
        }
        dispatch_async(a->frames, ^{
            uint64_t seq = ++a->sequence;
            AppleGFXAppMessage event = { .magic = APPLE_GFX_APP_MAGIC,
                .operation = APPLE_GFX_APP_POWER_FRAME, .sequence = seq,
                .width = width, .height = height, .stride = (uint32_t)stride,
                .reserved = frame_power_epoch };
            app_send(a, event, nil);
        });
    }];
    [command commit];
}

static AppleGFXApp *app_connect_path(AppleGFXState *s, dispatch_queue_t frames_queue,
                                     const char *path,
                                     uint32_t initial_width, uint32_t initial_height)
{
    if (!path || !*path) {
        return NULL;
    }
    AppleGFXApp *a = g_new0(AppleGFXApp, 1);
    a->state = s;
    a->frames = frames_queue;
    a->frame_width = initial_width;
    a->frame_height = initial_height;
    a->refresh_hz = app_configured_refresh_hz();
    a->surface_generation = 1;
    a->cursor_visibility = -1;
    a->disable_iosurface = getenv("PVG_OOP_DISABLE_IOSURFACE") != NULL;
    a->writer = dispatch_queue_create(
        "pvg.direct.app",
        dispatch_queue_attr_make_with_qos_class(DISPATCH_QUEUE_SERIAL, QOS_CLASS_USER_INTERACTIVE, 0));
    struct sockaddr_un address = { .sun_family = AF_UNIX };
    if (strlen(path) >= sizeof(address.sun_path)) {
        app_fail();
    }
    pstrcpy(address.sun_path, sizeof(address.sun_path), path);
    a->fd = socket(AF_UNIX, SOCK_STREAM, 0);
    uid_t uid; gid_t gid;
    if (a->fd < 0 || connect(a->fd, (struct sockaddr *)&address, sizeof(address)) ||
        getpeereid(a->fd, &uid, &gid) || uid != getuid()) {
        app_fail();
    }
    int one = 1;
    setsockopt(a->fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
    int memory_fd = qemu_shm_alloc(APPLE_GFX_OOP_FRAME_SIZE, &error_fatal);
    a->memory = mmap(NULL, APPLE_GFX_OOP_FRAME_SIZE, PROT_READ | PROT_WRITE,
                     MAP_SHARED, memory_fd, 0);
    if (a->memory == MAP_FAILED) {
        app_fail();
    }
    a->buffer = [s->mtl newBufferWithBytesNoCopy:a->memory
        length:APPLE_GFX_OOP_FRAME_SIZE options:MTLResourceStorageModeShared
        deallocator:nil];
    if (!a->buffer) {
        app_fail();
    }
    AppleGFXAppMessage hello = { .magic = APPLE_GFX_APP_MAGIC,
        .operation = APPLE_GFX_APP_HELLO };
    char control[CMSG_SPACE(sizeof(int))] = {0};
    struct iovec iov = { &hello, sizeof(hello) };
    struct msghdr msg = { .msg_iov = &iov, .msg_iovlen = 1,
        .msg_control = control, .msg_controllen = sizeof(control) };
    struct cmsghdr *cmsg = CMSG_FIRSTHDR(&msg);
    cmsg->cmsg_level = SOL_SOCKET; cmsg->cmsg_type = SCM_RIGHTS;
    cmsg->cmsg_len = CMSG_LEN(sizeof(int));
    memcpy(CMSG_DATA(cmsg), &memory_fd, sizeof(memory_fd));
    ssize_t n;
    do { n = sendmsg(a->fd, &msg, 0); } while (n < 0 && errno == EINTR);
    if (n <= 0 || ((size_t)n < sizeof(hello) &&
        !apple_gfx_oop_io(a->fd, (char *)&hello + n, sizeof(hello) - n, true))) {
        app_fail();
    }
    close(memory_fd);

    /* Dedicated blocking socket reader thread (never consumes global GCD pool). */
    [NSThread detachNewThreadWithBlock:^{
        NSThread.currentThread.name = @"pvg-app-input";
        for (;;) {
            AppleGFXAppMessage m;
            if (!apple_gfx_oop_io(a->fd, &m, sizeof(m), false)) {
                app_fail_at("eof", 0, 0);
            }
            if (m.magic != APPLE_GFX_APP_MAGIC || m.reserved ||
                (m.stride && (m.operation != APPLE_GFX_APP_SET_MODE || m.stride > 4))) {
                app_fail_at("bad-hdr", m.operation, ((uint64_t)m.reserved << 32) | m.stride);
            }
            AppleGFXAppMessage msg_copy = m;
            if (msg_copy.operation == APPLE_GFX_APP_ACK && !msg_copy.width && !msg_copy.height) {
                dispatch_async(a->frames, ^{
                    if (!a->frame_busy || msg_copy.sequence != a->sequence) { app_fail(); }
                    a->frame_busy = false;
                    if (a->frame_dirty) { a->frame_dirty = false; app_handle_new_frame(a); }
                });
            } else if (msg_copy.operation == APPLE_GFX_APP_GUEST_POWER &&
                       !msg_copy.sequence && msg_copy.width <= 1 && !msg_copy.height) {
                dispatch_async(a->frames, ^{
                    bool was_asleep = a->power_sleeping;
                    a->service_sleeping = msg_copy.width != 0;
                    app_update_power(a);
                    if (was_asleep && !a->power_sleeping) {
                        app_handle_new_frame(a);
                    }
                });
            } else if (msg_copy.operation == APPLE_GFX_APP_SET_MODE && !msg_copy.sequence &&
                       msg_copy.width >= 320 && msg_copy.width <= APPLE_GFX_OOP_MAX_DIMENSION &&
                       msg_copy.height >= 200 && msg_copy.height <= APPLE_GFX_OOP_MAX_DIMENSION) {
                dispatch_async(a->frames, ^{
                    id<PGDisplay> disp = a->pgdisp ?: s->pgdisp;
                    if (!disp) { return; }
                    Class mode_cls = NSClassFromString(@"PGDisplayMode");
                    if (!mode_cls) { return; }
                    PGDisplayCoord_t size = { msg_copy.width, msg_copy.height };
                    PGDisplayMode *mode = [[mode_cls alloc]
                        initWithSizeInPixels:size refreshRateInHz:a->refresh_hz];
                    disp.modeList = @[mode];
                    [mode release];
                });
            } else if (msg_copy.operation == APPLE_GFX_APP_SURFACE_SERVICE && !msg_copy.sequence &&
                       msg_copy.width >= 1 && msg_copy.width <= 255 && !msg_copy.height) {
                char service_name[256] = {0};
                if (!apple_gfx_oop_io(a->fd, service_name, msg_copy.width, false)) {
                    app_fail();
                }
                service_name[msg_copy.width] = '\0';
                if (!a->disable_iosurface) {
                    mach_port_t service_port = MACH_PORT_NULL;
                    if (bootstrap_look_up(bootstrap_port, service_name, &service_port) == KERN_SUCCESS &&
                        service_port != MACH_PORT_NULL) {
                        dispatch_async(a->frames, ^{
                            if (a->surface_service_port != MACH_PORT_NULL) {
                                mach_port_deallocate(mach_task_self(), service_port);
                                return;
                            }
                            bool ports_ok = true;
                            for (int i = 0; i < APPLE_GFX_APP_SURFACE_SLOTS; i++) {
                                mach_port_t rp = MACH_PORT_NULL;
                                if (mach_port_allocate(mach_task_self(), MACH_PORT_RIGHT_RECEIVE, &rp) != KERN_SUCCESS) {
                                    ports_ok = false; break;
                                }
                                dispatch_source_t src = dispatch_source_create(DISPATCH_SOURCE_TYPE_MACH_RECV, rp, 0, a->frames);
                                if (!src) {
                                    mach_port_destroy(mach_task_self(), rp);
                                    ports_ok = false; break;
                                }
                                AppleGFXAppSurfaceSlot *slot = &a->surface_slots[i];
                                slot->reply_port = rp;
                                slot->reply_source = src;
                                dispatch_source_set_event_handler(src, ^{
                                    struct { AppleGFXAppSurfaceReleaseMsg m; mach_msg_max_trailer_t t; } pkt;
                                    while (mach_msg(&pkt.m.header, MACH_RCV_MSG | MACH_RCV_TIMEOUT,
                                                    0, sizeof(pkt), rp, 0, MACH_PORT_NULL) == KERN_SUCCESS) {
                                        mach_msg_destroy(&pkt.m.header);
                                    }
                                    slot->in_flight = false;
                                    if (a->frame_dirty) {
                                        a->frame_dirty = false;
                                        app_handle_new_frame(a);
                                    }
                                });
                                dispatch_resume(src);
                            }
                            if (!ports_ok) {
                                mach_port_deallocate(mach_task_self(), service_port);
                                return;
                            }
                            a->surface_service_port = service_port;
                            if (a->pgdisp ?: s->pgdisp) { app_handle_new_frame(a); }
                        });
                    }
                }
            } else {
                app_fail();
            }
        }
    }];
    return a;
}

static AppleGFXApp *app_connect(AppleGFXState *s, dispatch_queue_t frames_queue,
                                uint32_t initial_width, uint32_t initial_height)
{
    return app_connect_path(s, frames_queue, getenv("PVG_APP_DISPLAY_SOCKET"),
                            initial_width, initial_height);
}
#endif
