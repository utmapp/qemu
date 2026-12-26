/* Native ARM64 16 KiB-host / 4 KiB-guest bridge for Intel-guest PVG.
 * SPDX-License-Identifier: MIT */
#import <Foundation/Foundation.h>
#import <Metal/Metal.h>
#import <ParavirtualizedGraphics/ParavirtualizedGraphics.h>
#import <objc/runtime.h>
#import <objc/message.h>
#include <mach/mach_vm.h>
#include <pthread.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <unordered_map>
#include <vector>
#include "apple-gfx-arm64-bridge.h"

static constexpr uint64_t kGuestPageSize = 4096;
static constexpr uint64_t kGuestPageMask = kGuestPageSize - 1;
static constexpr uint64_t kHostPageSize = 16384;
static constexpr uint64_t kHostPageMask = kHostPageSize - 1;
/* Guest RAM is handed to Metal as no-copy buffers of this size. Submitting a
 * command buffer that touches one makes the whole buffer resident first, so
 * with 256 MiB chunks a single blit after the host paged or compressed idle
 * guest RAM made IOGPUCommandQueueSubmitCommandBuffers fault in hundreds of
 * MB: GPU round trips took 1-75 s and the guest's WindowServer, and its input,
 * stalled behind them. 4 MiB keeps that work proportional to what the
 * command buffer uses. */
static constexpr uint64_t kMetalChunkSize = 4ULL * 1024ULL * 1024ULL; /* 4 MiB */

struct MetalChunk {
    uint64_t guest_start;
    uint64_t length;
    uint8_t *host;
    id<MTLBuffer> buffer; /* retained */
};

static std::vector<AppleGFXArm64RAMRegion> g_ram_regions;
static std::vector<MetalChunk> g_metal_chunks;

void apple_gfx_arm64_register_ram(uint32_t count,
                                  const AppleGFXArm64RAMRegion *regions,
                                  id<MTLDevice> mtlDevice)
{
    if (!g_ram_regions.empty()) {
        return;
    }
    g_ram_regions.assign(regions, regions + count);
    for (auto &c : g_metal_chunks) {
        [c.buffer release];
    }
    g_metal_chunks.clear();
    uint64_t maxChunk = kMetalChunkSize;
    if (mtlDevice && mtlDevice.maxBufferLength < maxChunk) {
        maxChunk = mtlDevice.maxBufferLength & ~kHostPageMask;
    }
    for (uint32_t i = 0; i < count; i++) {
        uint64_t off = 0;
        while (off < regions[i].length) {
            uint64_t len = regions[i].length - off;
            if (len > maxChunk) len = maxChunk;
            len &= ~kHostPageMask;
            if (!len) break;
            id<MTLBuffer> buf = [mtlDevice newBufferWithBytesNoCopy:regions[i].host + off
                                                             length:(NSUInteger)len
                                                            options:MTLResourceStorageModeShared
                                                        deallocator:nil];
            if (!buf) {
                fprintf(stderr, "PVG arm64 bridge: failed to create Metal RAM chunk guest=0x%llx len=0x%llx\n",
                        (unsigned long long)(regions[i].guest + off), (unsigned long long)len);
                _exit(61);
            }
            g_metal_chunks.push_back({regions[i].guest + off, len, regions[i].host + off, buf});
            off += len;
        }
    }
}

uint8_t *apple_gfx_arm64_resolve_host(uint64_t phys, uint64_t length)
{
    for (const auto &r : g_ram_regions) {
        if (phys < r.guest) continue;
        uint64_t off = phys - r.guest;
        if (off <= r.length && length <= r.length - off) {
            return r.host + off;
        }
    }
    return nullptr;
}

static bool resolve_metal_chunk(uint64_t phys, uint64_t length,
                                id<MTLBuffer> *outBuf, NSUInteger *outOff,
                                uint8_t **outHost, uint64_t *outTake)
{
    for (const auto &c : g_metal_chunks) {
        if (phys < c.guest_start) continue;
        uint64_t off = phys - c.guest_start;
        if (off < c.length) {
            uint64_t avail = c.length - off;
            uint64_t take = length < avail ? length : avail;
            *outBuf = c.buffer;
            *outOff = (NSUInteger)off;
            *outHost = c.host + off;
            *outTake = take;
            return true;
        }
    }
    return false;
}

/* =========================================================================
 * Task shadow virtual address space + 4 KiB virtual->physical page table
 * ========================================================================= */

struct PGTask_s {
    mach_vm_address_t address;
    uint64_t alloc_length;
    uint64_t length;
    std::mutex lock;
    std::unordered_map<uint64_t, uint8_t *> pages; /* (voff >> 12) -> live host RAM ptr */
    uint64_t generation;
    bool is_remapped;
    bool is_efi_copy;
    uint8_t *efi_host;
    uint64_t efi_length;
};

static pthread_mutex_t g_efi_tasks_lock = PTHREAD_MUTEX_INITIALIZER;
static std::vector<PGTask_s *> g_efi_tasks;

static void lock_efi_tasks(void)
{
    int rc = pthread_mutex_lock(&g_efi_tasks_lock);
    if (rc != 0) {
        fprintf(stderr, "PVG arm64 bridge: g_efi_tasks_lock lock failed rc=%d\n", rc);
        abort();
    }
}

static void unregister_efi_task(PGTask_s *task)
{
    lock_efi_tasks();
    for (auto it = g_efi_tasks.begin(); it != g_efi_tasks.end(); ++it) {
        if (*it == task) {
            g_efi_tasks.erase(it);
            break;
        }
    }
    pthread_mutex_unlock(&g_efi_tasks_lock);
}

PGTask_s *apple_gfx_arm64_task_create(uint64_t length, void **base)
{
    *base = nullptr;
    if (!length || (length & kGuestPageMask)) return nullptr;
    uint64_t alloc_len = (length + kHostPageMask) & ~kHostPageMask;
    if (alloc_len < length) return nullptr;
    mach_vm_address_t addr = 0;
    kern_return_t kr = mach_vm_allocate(mach_task_self(), &addr, alloc_len, VM_FLAGS_ANYWHERE);
    if (kr != KERN_SUCCESS) return nullptr;
    PGTask_s *task = new PGTask_s();
    task->address = addr;
    task->alloc_length = alloc_len;
    task->length = length;
    task->generation = 1;
    task->is_remapped = false;
    task->is_efi_copy = false;
    task->efi_host = nullptr;
    task->efi_length = 0;
    *base = (void *)addr;
    return task;
}

void apple_gfx_arm64_task_destroy(PGTask_s *task)
{
    if (!task) return;
    unregister_efi_task(task);
    mach_vm_deallocate(mach_task_self(), task->address, task->alloc_length);
    delete task;
}

bool apple_gfx_arm64_task_map(PGTask_s *task,
                              uint64_t offset,
                              bool read_only,
                              const PGPhysicalMemoryRange_t *ranges,
                              uint32_t count)
{
    (void)read_only;
    if (!task || (offset & kGuestPageMask) || offset > task->length || (count && !ranges)) {
        return false;
    }
    uint64_t total = 0;
    for (uint32_t i = 0; i < count; i++) {
        uint64_t pa = ranges[i].physicalAddress;
        uint64_t len = ranges[i].physicalLength;
        if (!len || ((pa | len) & kGuestPageMask) ||
            len > task->length - offset - total ||
            !apple_gfx_arm64_resolve_host(pa, len)) {
            return false;
        }
        total += len;
    }
    bool register_efi = false;
    {
        std::lock_guard<std::mutex> guard(task->lock);
        task->generation++;
        /* Single contiguous framebuffer mapping (e.g., PGEFIDisplay) */
        if (count == 1 && offset == 0 && total == task->length && task->length <= 64ULL * 1024ULL * 1024ULL) {
            uint8_t *host = apple_gfx_arm64_resolve_host(ranges[0].physicalAddress, total);
            if ((((uintptr_t)host | total) & kHostPageMask) == 0) {
                mach_vm_address_t target = task->address;
                vm_prot_t cur, maxp;
                kern_return_t kr = mach_vm_remap(mach_task_self(), &target, total, 0,
                    VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE, mach_task_self(),
                    (mach_vm_address_t)host, FALSE, &cur, &maxp, VM_INHERIT_NONE);
                if (kr == KERN_SUCCESS) {
                    task->is_remapped = true;
                    task->is_efi_copy = false;
                    for (uint64_t p = 0; p < total; p += kGuestPageSize) {
                        task->pages[(offset + p) >> 12] = host + p;
                    }
                    return true;
                }
            }
            if (task->is_remapped) {
                mach_vm_address_t target = task->address;
                mach_vm_allocate(mach_task_self(), &target, task->alloc_length,
                                 VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE);
                task->is_remapped = false;
            }
            task->is_efi_copy = true;
            task->efi_host = host;
            task->efi_length = total;
            register_efi = true;
        } else if (task->is_remapped) {
            /* Unalias before writing into our private shadow buffer so we never
             * overwrite live guest RAM through a prior mach_vm_remap alias. */
            mach_vm_address_t target = task->address;
            mach_vm_allocate(mach_task_self(), &target, task->alloc_length,
                             VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE);
            task->is_remapped = false;
            for (const auto &kv : task->pages) {
                memcpy((uint8_t *)task->address + (kv.first << 12), kv.second, kGuestPageSize);
            }
        }
        uint64_t cur_off = offset;
        for (uint32_t i = 0; i < count; i++) {
            uint64_t pa = ranges[i].physicalAddress;
            uint64_t len = ranges[i].physicalLength;
            uint8_t *host = apple_gfx_arm64_resolve_host(pa, len);
            memcpy((uint8_t *)task->address + cur_off, host, (size_t)len);
            for (uint64_t p = 0; p < len; p += kGuestPageSize) {
                task->pages[(cur_off + p) >> 12] = host + p;
            }
            cur_off += len;
        }
    }
    if (register_efi) {
        lock_efi_tasks();
        bool found = false;
        for (auto *t : g_efi_tasks) if (t == task) found = true;
        if (!found) g_efi_tasks.push_back(task);
        pthread_mutex_unlock(&g_efi_tasks_lock);
    }
    return true;
}

bool apple_gfx_arm64_task_unmap(PGTask_s *task, uint64_t offset, uint64_t length)
{
    if (!task || !length || ((offset | length) & kGuestPageMask) ||
        offset > task->length || length > task->length - offset) {
        return false;
    }
    std::lock_guard<std::mutex> guard(task->lock);
    task->generation++;
    for (uint64_t p = offset; p < offset + length; p += kGuestPageSize) {
        task->pages.erase(p >> 12);
    }
    if (task->is_remapped) {
        /* Replace live-RAM VM alias with fresh anonymous zero pages without
         * EVER writing zeroes into guest physical RAM. */
        mach_vm_address_t target = task->address;
        mach_vm_allocate(mach_task_self(), &target, task->alloc_length,
                         VM_FLAGS_FIXED | VM_FLAGS_OVERWRITE);
        task->is_remapped = false;
        for (const auto &kv : task->pages) {
            memcpy((uint8_t *)task->address + (kv.first << 12), kv.second, kGuestPageSize);
        }
    } else if (!task->is_efi_copy) {
        /* Safe zeroing of private shadow region without requiring 16 KiB alignment */
        memset((uint8_t *)task->address + offset, 0, (size_t)length);
    }
    return true;
}

void apple_gfx_arm64_sync_efi_framebuffers(void)
{
    lock_efi_tasks();
    for (PGTask_s *task : g_efi_tasks) {
        std::lock_guard<std::mutex> tg(task->lock);
        if (task->is_efi_copy && task->efi_host && task->efi_length) {
            memcpy((void *)task->address, task->efi_host, (size_t)task->efi_length);
        }
    }
    pthread_mutex_unlock(&g_efi_tasks_lock);
}

static void sync_task_from_guest(PGTask_s *task, uint64_t offset, uint64_t length)
{
    if (!task || !length || offset >= task->length) return;
    if (length > task->length - offset) length = task->length - offset;
    uint64_t first = offset >> 12;
    uint64_t last = (offset + length - 1) >> 12;
    std::lock_guard<std::mutex> guard(task->lock);
    if (task->is_remapped) return;
    for (uint64_t vp = first; vp <= last; vp++) {
        auto it = task->pages.find(vp);
        if (it != task->pages.end()) {
            memcpy((uint8_t *)task->address + (vp << 12), it->second, kGuestPageSize);
        }
    }
}

static void sync_task_to_guest(PGTask_s *task, uint64_t offset, uint64_t length)
{
    if (!task || !length || offset >= task->length) return;
    if (length > task->length - offset) length = task->length - offset;
    std::lock_guard<std::mutex> guard(task->lock);
    if (task->is_remapped) return;
    uint64_t pos = offset;
    uint64_t rem = length;
    while (rem > 0) {
        uint64_t vp = pos >> 12;
        uint64_t in_page = pos & kGuestPageMask;
        uint64_t take = kGuestPageSize - in_page;
        if (take > rem) take = rem;
        auto it = task->pages.find(vp);
        if (it != task->pages.end()) {
            memcpy(it->second + in_page, (uint8_t *)task->address + pos, (size_t)take);
        }
        pos += take;
        rem -= take;
    }
}

/* =========================================================================
 * Intel 4 KiB Page Table Walker (PGPageTableIterator)
 * ========================================================================= */

typedef BOOL (^PGPageReadBlock)(uint64_t address, uint64_t size, void *out);
typedef void (^PGPageVisitBlock)(uint64_t offset, uint32_t page, BOOL writable);

static Ivar g_pti_root_ivar, g_pti_depth_ivar, g_pti_holes_ivar, g_pti_read_ivar;
static Ivar g_task_pti_ivar, g_task_info_ivar, g_task_root_ivar;

static void pti_fail(NSString *reason)
{
    [NSException raise:NSInternalInconsistencyException format:@"%@", reason];
}

static void pti_walk(uint32_t table, unsigned depth, uint64_t first, uint64_t last,
                     uint64_t prefix, BOOL holes, PGPageReadBlock read, PGPageVisitBlock visit)
{
    if (!table) {
        if (!holes) pti_fail(@"Missing Intel PVG page table");
        return;
    }
    unsigned shift = (depth - 1) * 10;
    unsigned lo = (unsigned)((first >> shift) & 1023);
    unsigned hi = (unsigned)((last >> shift) & 1023);
    uint32_t entries[1024];
    unsigned count = hi - lo + 1;
    if (!read(((uint64_t)table << 12) + lo * 4, count * 4, entries)) {
        pti_fail(@"Reading Intel PVG page table failed");
    }
    for (unsigned i = lo; i <= hi; i++) {
        uint32_t pte = entries[i - lo];
        uint32_t page = pte & 0x7fffffff;
        uint64_t child = prefix | ((uint64_t)i << shift);
        if (!page) {
            if (!holes) pti_fail(@"Missing Intel PVG page");
            continue;
        }
        if (depth == 1) {
            visit(child << 12, page, (pte >> 31) != 0);
        } else {
            uint64_t mask = (UINT64_C(1) << shift) - 1;
            pti_walk(page, depth - 1, i == lo ? first : child,
                     i == hi ? last : child | mask, child, holes, read, visit);
        }
    }
}

static void pti_visit_pages(id self, SEL cmd, uint64_t offset, uint64_t length,
                            PGPageVisitBlock visitor)
{
    (void)cmd;
    uint64_t root = 0;
    unsigned depth = 0;
    BOOL holes = NO;
    memcpy(&root, (char *)self + ivar_getOffset(g_pti_root_ivar), sizeof(root));
    memcpy(&depth, (char *)self + ivar_getOffset(g_pti_depth_ivar), sizeof(depth));
    memcpy(&holes, (char *)self + ivar_getOffset(g_pti_holes_ivar), sizeof(holes));
    if (!length || (offset & kGuestPageMask) || (length & kGuestPageMask) ||
        offset > UINT64_MAX - (length - 1) || depth < 1 || depth > 6) {
        pti_fail(@"Invalid Intel PVG page-table range");
    }
    uint64_t first = offset >> 12;
    uint64_t last = (offset + length - 1) >> 12;
    if (depth < 6 && (last >> (depth * 10))) {
        pti_fail(@"Intel PVG range exceeds page-table depth");
    }
    /* ARM26 PGPageTableIterator initWithRoot: shifts root PFN left by 14. */
    pti_walk((uint32_t)(root >> 14), depth, first, last, 0, holes,
             object_getIvar(self, g_pti_read_ivar), visitor);
}

size_t apple_gfx_arm64_collect_task_runs(id localTask,
                                         uint64_t virtualOffset,
                                         uint64_t length,
                                         AppleGFXArm64MetalRun **outRuns)
{
    *outRuns = nullptr;
    if (!localTask || !length || (virtualOffset & kGuestPageMask)) return 0;
    id pti = object_getIvar(localTask, g_task_pti_ivar);
    if (!pti) return 0;

    uint64_t walkLength = (length + kGuestPageMask) & ~kGuestPageMask;
    if (walkLength < length) return 0;

    __block std::vector<AppleGFXArm64MetalRun> runs;
    __block uint64_t expected_voff = virtualOffset;
    __block uint64_t remaining = length;
    __block bool failed = false;

    PGPageVisitBlock visitor = ^(uint64_t voff, uint32_t page, BOOL writable) {
        (void)writable;
        if (failed || !remaining) return;
        if (voff != expected_voff) { failed = true; return; }
        expected_voff += kGuestPageSize;
        uint64_t need = remaining < kGuestPageSize ? remaining : kGuestPageSize;
        remaining -= need;
        uint64_t pa = (uint64_t)page << 12;
        id<MTLBuffer> buf = nil;
        NSUInteger off = 0;
        uint8_t *host = nullptr;
        uint64_t take = 0;
        if (!resolve_metal_chunk(pa, need, &buf, &off, &host, &take) || take != need) {
            failed = true;
            return;
        }
        if (!runs.empty()) {
            auto &prev = runs.back();
            if (prev.buffer == buf && prev.offset + prev.length == off && prev.host + prev.length == host) {
                prev.length += (NSUInteger)need;
                return;
            }
        }
        runs.push_back({buf, off, (NSUInteger)need, host});
    };

    ((void (*)(id, SEL, uint64_t, uint64_t, PGPageVisitBlock))objc_msgSend)(
        pti, sel_registerName("visitPagesInRange:length:visitor:"), virtualOffset, walkLength, visitor);

    if (failed || remaining != 0 || runs.empty()) return 0;
    AppleGFXArm64MetalRun *result = (AppleGFXArm64MetalRun *)malloc(runs.size() * sizeof(AppleGFXArm64MetalRun));
    if (!result) return 0;
    memcpy(result, runs.data(), runs.size() * sizeof(AppleGFXArm64MetalRun));
    *outRuns = result;
    return runs.size();
}

/* =========================================================================
 * _PGDevice direct live mappings (zero mach_vm_remap)
 * ========================================================================= */

static id device_new_contiguous_mapping(id self, SEL cmd, uint32_t page, uint64_t length)
{
    (void)self; (void)cmd;
    uint64_t phys = (uint64_t)page << 12;
    uint8_t *host = apple_gfx_arm64_resolve_host(phys, length);
    if (!host) {
        fprintf(stderr, "PVG arm64 bridge: newContiguousMapping failed page=0x%x len=0x%llx\n",
                page, (unsigned long long)length);
        return nil;
    }
    Class cls = NSClassFromString(@"PGMapping");
    id mapping = ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("alloc"));
    return ((id (*)(id, SEL, void *, uint64_t, BOOL))objc_msgSend)(
        mapping, sel_registerName("initWithVirtualAddress:length:writable:"), host, length, YES);
}

static id device_new_range_mapping(id self, SEL cmd,
                                   const PGPhysicalMemoryRange_t *ranges,
                                   uint32_t count,
                                   uint64_t totalLength,
                                   BOOL readOnly)
{
    (void)self; (void)cmd;
    if (!count || !ranges || !totalLength) return nil;
    uint8_t *first_host = apple_gfx_arm64_resolve_host(ranges[0].physicalAddress, ranges[0].physicalLength);
    if (!first_host) return nil;
    uint64_t acc = ranges[0].physicalLength;
    bool contiguous = true;
    for (uint32_t i = 1; i < count; i++) {
        uint8_t *h = apple_gfx_arm64_resolve_host(ranges[i].physicalAddress, ranges[i].physicalLength);
        if (!h || h != first_host + acc) { contiguous = false; break; }
        acc += ranges[i].physicalLength;
    }
    if (!contiguous || acc != totalLength) {
        fprintf(stderr, "PVG arm64 bridge: non-contiguous newRangeMapping count=%u total=0x%llx\n",
                count, (unsigned long long)totalLength);
        return nil;
    }
    Class cls = NSClassFromString(@"PGMapping");
    id mapping = ((id (*)(id, SEL))objc_msgSend)((id)cls, sel_registerName("alloc"));
    return ((id (*)(id, SEL, void *, uint64_t, BOOL))objc_msgSend)(
        mapping, sel_registerName("initWithVirtualAddress:length:writable:"),
        first_host, totalLength, !readOnly);
}

/* =========================================================================
 * PGChildFIFO live 4 KiB page-pointer ring reader (zero mach_vm_remap)
 * ========================================================================= */

struct PGChildFIFOBaseNode {
    uint32_t written;
    uint32_t read;
    uint32_t fault;
    uint16_t stampIndex;
    uint16_t running;
    uint32_t pageTablePFN;
};

@interface VIMChildFIFOPages : NSObject {
@public
    std::vector<uint8_t *> pages;
}
@end
@implementation VIMChildFIFOPages
@end

static char g_child_fifo_pages_key;
static Ivar g_fifo_mutex_ivar, g_fifo_cond_ivar, g_fifo_cmdlen_ivar, g_fifo_quiesced_ivar, g_fifo_mapping_ivar;
static Ivar g_cfifo_read_off_ivar, g_cfifo_last_read_off_ivar, g_cfifo_read_cnt_ivar;
static Ivar g_cfifo_cache_written_ivar, g_cfifo_base_node_ivar, g_cfifo_base_ptr_ivar, g_cfifo_cmd_start_ivar;

template <typename T>
static inline T *ivar_ptr(id obj, Ivar iv)
{
    return reinterpret_cast<T *>(reinterpret_cast<char *>(obj) + ivar_getOffset(iv));
}

static BOOL child_fifo_setup_mapping(id self, SEL cmd)
{
    (void)cmd;
    PGChildFIFOBaseNode *node = *ivar_ptr<PGChildFIFOBaseNode *>(self, g_cfifo_base_node_ivar);
    if (!node) return NO;
    uint32_t table_pfn = node->pageTablePFN;
    uint32_t *pfns = (uint32_t *)apple_gfx_arm64_resolve_host((uint64_t)table_pfn << 12, kGuestPageSize);
    if (!pfns) return NO;

    uint32_t count = 0;
    while (count < 1024 && pfns[count] != 0) count++;
    if (count == 0) return NO;

    VIMChildFIFOPages *holder = [VIMChildFIFOPages new];
    holder->pages.reserve(count);
    for (uint32_t i = 0; i < count; i++) {
        uint8_t *page = apple_gfx_arm64_resolve_host((uint64_t)pfns[i] << 12, kGuestPageSize);
        if (!page) { [holder release]; return NO; }
        holder->pages.push_back(page);
    }

    uint32_t total = count << 12;
    objc_setAssociatedObject(self, &g_child_fifo_pages_key, holder, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
    [holder release];

    Class mapCls = NSClassFromString(@"PGMapping");
    id oldMap = object_getIvar(self, g_fifo_mapping_ivar);
    id dummy = ((id (*)(id, SEL))objc_msgSend)((id)mapCls, sel_registerName("alloc"));
    dummy = ((id (*)(id, SEL, void *, uint64_t, BOOL))objc_msgSend)(
        dummy, sel_registerName("initWithVirtualAddress:length:writable:"),
        holder->pages[0], total, NO);
    object_setIvar(self, g_fifo_mapping_ivar, dummy);
    [oldMap release];

    *ivar_ptr<uint32_t>(self, g_fifo_cmdlen_ivar) = total;
    *ivar_ptr<void *>(self, g_cfifo_base_ptr_ivar) = holder->pages[0];
    *ivar_ptr<void *>(self, g_cfifo_cmd_start_ivar) = holder->pages[0];
    uint32_t initial = node->read % total;
    *ivar_ptr<uint32_t>(self, g_cfifo_read_off_ivar) = initial;
    *ivar_ptr<uint32_t>(self, g_cfifo_last_read_off_ivar) = initial;
    return YES;
}

static void child_fifo_teardown_mapping(id self, SEL cmd)
{
    (void)cmd;
    objc_setAssociatedObject(self, &g_child_fifo_pages_key, nil, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
    id oldMap = object_getIvar(self, g_fifo_mapping_ivar);
    object_setIvar(self, g_fifo_mapping_ivar, nil);
    [oldMap release];
    *ivar_ptr<uint32_t>(self, g_fifo_cmdlen_ivar) = 0;
    *ivar_ptr<void *>(self, g_cfifo_base_ptr_ivar) = nullptr;
    *ivar_ptr<void *>(self, g_cfifo_cmd_start_ivar) = nullptr;
}

static BOOL child_fifo_get_bytes(id self, SEL cmd, uint64_t length, void *dstVoid)
{
    (void)cmd;
    auto *quiesced = ivar_ptr<std::atomic<bool>>(self, g_fifo_quiesced_ivar);
    if (quiesced->load(std::memory_order_acquire)) return NO;

    VIMChildFIFOPages *holder = objc_getAssociatedObject(self, &g_child_fifo_pages_key);
    if (!holder || holder->pages.empty()) return NO;

    auto *fifoMutex = ivar_ptr<std::mutex>(self, g_fifo_mutex_ivar);
    auto *fifoCond = ivar_ptr<std::condition_variable>(self, g_fifo_cond_ivar);
    uint32_t *cmdLen = ivar_ptr<uint32_t>(self, g_fifo_cmdlen_ivar);
    uint32_t *readOff = ivar_ptr<uint32_t>(self, g_cfifo_read_off_ivar);
    uint32_t *readCnt = ivar_ptr<uint32_t>(self, g_cfifo_read_cnt_ivar);
    uint32_t *cacheWritten = ivar_ptr<uint32_t>(self, g_cfifo_cache_written_ivar);
    PGChildFIFOBaseNode *node = *ivar_ptr<PGChildFIFOBaseNode *>(self, g_cfifo_base_node_ivar);
    uint8_t *dst = (uint8_t *)dstVoid;

    do {
        uint32_t toEnd = *cmdLen - *readOff;
        if (toEnd == 0) {
            *readOff = 0;
        } else {
            if (length == 0) return YES;
            uint32_t avail = *cacheWritten - *readCnt;
            if (length > avail) {
                uint32_t w = __atomic_load_n(&node->written, __ATOMIC_ACQUIRE);
                *cacheWritten = w;
                avail = w - *readCnt;
            }
            if (avail == 0) {
                std::unique_lock<std::mutex> lock(*fifoMutex);
                if (!quiesced->load(std::memory_order_acquire)) {
                    uint32_t a2 = *cacheWritten - *readCnt;
                    if (length > a2) {
                        uint32_t w = __atomic_load_n(&node->written, __ATOMIC_ACQUIRE);
                        *cacheWritten = w;
                        a2 = w - *readCnt;
                    }
                    if (a2 == 0) {
                        fifoCond->wait(lock);
                    }
                }
            } else {
                uint64_t take64 = length < toEnd ? length : toEnd;
                uint32_t take = avail < take64 ? avail : (uint32_t)take64;
                uint32_t pos = *readOff;
                uint32_t rem = take;
                while (rem > 0) {
                    uint32_t p = pos >> 12;
                    uint32_t in_p = pos & kGuestPageMask;
                    uint32_t chunk = (uint32_t)(kGuestPageSize - in_p);
                    if (chunk > rem) chunk = rem;
                    memcpy(dst, holder->pages[p] + in_p, chunk);
                    dst += chunk;
                    pos += chunk;
                    rem -= chunk;
                }
                length -= take;
                *readOff += take;
                *readCnt += take;
            }
        }
    } while (!quiesced->load(std::memory_order_acquire));
    return NO;
}

/* =========================================================================
 * PGLocalTask Object-List Live Sync & Reply Writeback
 * ========================================================================= */

struct VIMCachedSyncRange {
    uint8_t *dst;
    uint8_t *src;
    size_t len;
};

@interface VIMTaskObjectListInfo : NSObject {
@public
    std::mutex cacheLock;
    uint64_t objOffset;
    uint32_t objLength;
    uint64_t placeOffset;
    uint32_t placeLength;
    PGTask_s *cachedTask;
    uint64_t cachedGen;
    std::vector<VIMCachedSyncRange> ranges;
}
@end
@implementation VIMTaskObjectListInfo
@end

static char g_task_objlist_key;
static __thread id g_objlist_synced_task = nil;
static __thread uint64_t g_objlist_synced_gen = 0;

struct PGTaskInfoLayout {
    PGTask_s *task;
    void *baseAddress;
};

static PGTask_s *task_struct_for_local_task(id localTask)
{
    if (!localTask || !g_task_info_ivar) return nullptr;
    PGTaskInfoLayout info;
    memcpy(&info, (char *)localTask + ivar_getOffset(g_task_info_ivar), sizeof(info));
    return info.task;
}

static void append_cached_ranges(PGTask_s *task, uint64_t offset, uint64_t length,
                                 std::vector<VIMCachedSyncRange> &out)
{
    if (!length || offset >= task->length) return;
    if (length > task->length - offset) length = task->length - offset;
    uint64_t first = offset >> 12;
    uint64_t last = (offset + length - 1) >> 12;
    for (uint64_t vp = first; vp <= last; vp++) {
        auto it = task->pages.find(vp);
        if (it == task->pages.end()) continue;
        uint8_t *dst = (uint8_t *)task->address + (vp << 12);
        uint8_t *src = it->second;
        if (!out.empty()) {
            auto &prev = out.back();
            if (prev.dst + prev.len == dst && prev.src + prev.len == src) {
                prev.len += kGuestPageSize;
                continue;
            }
        }
        out.push_back({dst, src, kGuestPageSize});
    }
}

static void sync_object_list_for_task(id localTask)
{
    PGTask_s *task = task_struct_for_local_task(localTask);
    if (!task) return;
    VIMTaskObjectListInfo *info = objc_getAssociatedObject(localTask, &g_task_objlist_key);
    if (!info) return;
    std::lock_guard<std::mutex> infoGuard(info->cacheLock);
    std::lock_guard<std::mutex> taskGuard(task->lock);
    if (task->is_remapped) return;
    if (info->cachedTask != task || info->cachedGen != task->generation) {
        info->ranges.clear();
        if (info->objLength) {
            append_cached_ranges(task, info->objOffset, info->objLength, info->ranges);
        }
        if (info->placeLength) {
            append_cached_ranges(task, info->placeOffset, info->placeLength, info->ranges);
        }
        info->cachedTask = task;
        info->cachedGen = task->generation;
    }
    for (const auto &r : info->ranges) {
        memcpy(r.dst, r.src, r.len);
    }
}

static IMP orig_legacy_mapped_addr;
static void *hooked_legacy_mapped_addr(id self, SEL cmd, uint64_t offset, uint64_t length)
{
    void *ptr = ((void *(*)(id, SEL, uint64_t, uint64_t))orig_legacy_mapped_addr)(
        self, cmd, offset, length);
    if (ptr && length) {
        PGTask_s *task = task_struct_for_local_task(self);
        if (task) {
            sync_task_from_guest(task, offset, length);
        }
    }
    return ptr;
}

static void *task_mapped_page(id self, SEL cmd, uint32_t page, uint64_t length)
{
    (void)cmd;
    return ((void *(*)(id, SEL, uint64_t, uint64_t, BOOL))objc_msgSend)(
        self, sel_registerName("mappedAddressForOffset:length:needWritable:"),
        (uint64_t)page << 12, length, NO);
}

static IMP orig_init_with_device;
/* The donor spreads each submission over several Metal queues that wait on
 * one another's events on the GPU: a task's paging queue waits for the
 * previous exec, the exec queue waits for that paging, and downloads wait for
 * the exec. Every dependency is committed before the work that waits on it,
 * so one in-order queue preserves the donor's ordering. Separate queues do
 * not: once another process shares the GPU, a queue parked in such a wait can
 * keep the queue it waits for from being scheduled until the GPU's 5 s
 * event-wait watchdog kills it, after which the kernel ignores every later
 * submission from this process and the guest's display never recovers.
 * The cross-queue handoffs also cost tens of milliseconds per frame. */
static bool single_queue_enabled(void)
{
    static int enabled = -1;
    if (enabled < 0) {
        const char *split = getenv("PVG_SPLIT_QUEUES");
        enabled = !(split && *split == '1');
    }
    return enabled;
}

static void set_queue_ivar(id obj, const char *name, id queue)
{
    Ivar iv = class_getInstanceVariable(object_getClass(obj), name);
    if (!iv) {
        fprintf(stderr, "PVG arm64 bridge: missing queue ivar %s.%s\n", object_getClassName(obj), name);
        _exit(64);
    }
    /* The donor may still hold the old queue elsewhere: keep it alive. */
    [queue retain];
    object_setIvar(obj, iv, queue);
}

static id device_exec_queue(id device)
{
    Ivar iv = class_getInstanceVariable(object_getClass(device), "_execQueue");
    return iv ? object_getIvar(device, iv) : nil;
}

void apple_gfx_arm64_use_single_queue(id pgdev)
{
    if (!pgdev || !single_queue_enabled()) {
        return;
    }
    id exec = device_exec_queue(pgdev);
    if (!exec) {
        fprintf(stderr, "PVG arm64 bridge: donor device has no exec queue\n");
        _exit(64);
    }
    set_queue_ivar(pgdev, "_blitDownQueue", exec);
    set_queue_ivar(pgdev, "_blitUpQueue", exec);
}

static id hooked_init_with_device(id self, SEL cmd, id device, uint32_t taskRoot,
                                  uint64_t length, uint32_t taskID)
{
    id res = ((id (*)(id, SEL, id, uint32_t, uint64_t, uint32_t))orig_init_with_device)(
        self, cmd, device, taskRoot, length, taskID);
    if (res && single_queue_enabled()) {
        id exec = device_exec_queue(device);
        if (exec) {
            set_queue_ivar(res, "_pagingQueue", exec);
        }
    }
    if (res && g_task_root_ivar) {
        const uint8_t *tr = nullptr;
        memcpy(&tr, (const char *)res + ivar_getOffset(g_task_root_ivar), sizeof(tr));
        if (tr) {
            uint64_t objOff = 0, placeOff = 0;
            uint32_t objLen = 0, placeLen = 0;
            memcpy(&objOff, tr + 0x08, sizeof(objOff));
            memcpy(&objLen, tr + 0x10, sizeof(objLen));
            memcpy(&placeOff, tr + 0x1c, sizeof(placeOff));
            memcpy(&placeLen, tr + 0x24, sizeof(placeLen));
            if (objLen || placeLen) {
                VIMTaskObjectListInfo *info = objc_getAssociatedObject(res, &g_task_objlist_key);
                if (!info) {
                    info = [VIMTaskObjectListInfo new];
                    objc_setAssociatedObject(res, &g_task_objlist_key, info,
                                             OBJC_ASSOCIATION_RETAIN_NONATOMIC);
                    [info release];
                }
                {
                    std::lock_guard<std::mutex> guard(info->cacheLock);
                    info->objOffset = objOff;
                    info->objLength = objLen;
                    info->placeOffset = placeOff;
                    info->placeLength = placeLen;
                    info->cachedGen = 0;
                }
                sync_object_list_for_task(res);
                fprintf(stderr, "PVG arm64 bridge: restored task %u objectList off=0x%llx len=%u placeOff=0x%llx placeLen=%u\n",
                        taskID, (unsigned long long)objOff, objLen,
                        (unsigned long long)placeOff, placeLen);
            }
        }
    }
    return res;
}

static IMP orig_set_object_list;
static void hooked_set_object_list(id self, SEL cmd, uint64_t objOff, uint32_t objLen,
                                   uint64_t placeOff, uint32_t placeLen, id completion)
{
    VIMTaskObjectListInfo *info = objc_getAssociatedObject(self, &g_task_objlist_key);
    if (!info) {
        info = [VIMTaskObjectListInfo new];
        objc_setAssociatedObject(self, &g_task_objlist_key, info, OBJC_ASSOCIATION_RETAIN_NONATOMIC);
        [info release];
    }
    {
        std::lock_guard<std::mutex> guard(info->cacheLock);
        info->objOffset = objOff;
        info->objLength = objLen;
        info->placeOffset = placeOff;
        info->placeLength = placeLen;
        info->cachedGen = 0;
    }
    sync_object_list_for_task(self);
    ((void (*)(id, SEL, uint64_t, uint32_t, uint64_t, uint32_t, id))orig_set_object_list)(
        self, cmd, objOff, objLen, placeOff, placeLen, completion);
    /* mapObjectList inside setObjectList may have newly populated task->pages; refresh once more. */
    sync_object_list_for_task(self);
}

static void sync_object_list_if_needed(id localTask)
{
    PGTask_s *task = task_struct_for_local_task(localTask);
    if (localTask == g_objlist_synced_task && task && task->generation == g_objlist_synced_gen) {
        return;
    }
    sync_object_list_for_task(localTask);
}

static IMP orig_do_exec;
static void hooked_do_exec(id self, SEL cmd, uint32_t count, void *cmds, void *res,
                           id event, uint64_t *val, id completion)
{
    sync_object_list_for_task(self);
    id prevTask = g_objlist_synced_task;
    uint64_t prevGen = g_objlist_synced_gen;
    PGTask_s *task = task_struct_for_local_task(self);
    g_objlist_synced_task = self;
    g_objlist_synced_gen = task ? task->generation : 0;
    @try {
        ((void (*)(id, SEL, uint32_t, void *, void *, id, uint64_t *, id))orig_do_exec)(
            self, cmd, count, cmds, res, event, val, completion);
    } @finally {
        g_objlist_synced_task = prevTask;
        g_objlist_synced_gen = prevGen;
    }
}

static IMP orig_info_indirect;
static void hooked_info_indirect(id self, SEL cmd, uint32_t cbCount, void *cbs,
                                 uint32_t resCount, void *res, uint32_t stamp,
                                 id event, uint64_t *val, id completion)
{
    sync_object_list_for_task(self);
    id prevTask = g_objlist_synced_task;
    uint64_t prevGen = g_objlist_synced_gen;
    PGTask_s *task = task_struct_for_local_task(self);
    g_objlist_synced_task = self;
    g_objlist_synced_gen = task ? task->generation : 0;
    @try {
        ((void (*)(id, SEL, uint32_t, void *, uint32_t, void *, uint32_t, id, uint64_t *, id))orig_info_indirect)(
            self, cmd, cbCount, cbs, resCount, res, stamp, event, val, completion);
    } @finally {
        g_objlist_synced_task = prevTask;
        g_objlist_synced_gen = prevGen;
    }
}

static IMP orig_delete_object;
static void hooked_delete_object(id self, SEL cmd, const void *data, uint64_t size, id completion)
{
    sync_object_list_for_task(self);
    ((void (*)(id, SEL, const void *, uint64_t, id))orig_delete_object)(self, cmd, data, size, completion);
}

static IMP orig_delete_resource;
static void hooked_delete_resource(id self, SEL cmd, uint32_t ref, id completion)
{
    sync_object_list_for_task(self);
    ((void (*)(id, SEL, uint32_t, id))orig_delete_resource)(self, cmd, ref, completion);
}

static IMP orig_invalidate_resources;
static void hooked_invalidate_resources(id self, SEL cmd, const void *refs, uint32_t count, id completion)
{
    sync_object_list_for_task(self);
    ((void (*)(id, SEL, const void *, uint32_t, id))orig_invalidate_resources)(self, cmd, refs, count, completion);
}

static IMP orig_discard_resources;
static void hooked_discard_resources(id self, SEL cmd, const void *refs, uint32_t count, id completion)
{
    sync_object_list_for_task(self);
    ((void (*)(id, SEL, const void *, uint32_t, id))orig_discard_resources)(self, cmd, refs, count, completion);
}

static IMP orig_replace_physical;
static void hooked_replace_physical(id self, SEL cmd, uint32_t ref, id completion)
{
    sync_object_list_for_task(self);
    ((void (*)(id, SEL, uint32_t, id))orig_replace_physical)(self, cmd, ref, completion);
}

static IMP orig_delete_backing;
static void hooked_delete_backing(id self, SEL cmd, uint32_t backingID, id completion)
{
    sync_object_list_for_task(self);
    ((void (*)(id, SEL, uint32_t, id))orig_delete_backing)(self, cmd, backingID, completion);
}

static IMP orig_new_shared_handle;
static id hooked_new_shared_handle(id self, SEL cmd, uint32_t backingID)
{
    sync_object_list_if_needed(self);
    return ((id (*)(id, SEL, uint32_t))orig_new_shared_handle)(self, cmd, backingID);
}

static IMP orig_backing_for_id;
static id hooked_backing_for_id(id self, SEL cmd, uint32_t backingID)
{
    sync_object_list_if_needed(self);
    return ((id (*)(id, SEL, uint32_t))orig_backing_for_id)(self, cmd, backingID);
}

static IMP orig_prepared_backing_for_id;
static id hooked_prepared_backing_for_id(id self, SEL cmd, uint32_t backingID)
{
    sync_object_list_if_needed(self);
    return ((id (*)(id, SEL, uint32_t))orig_prepared_backing_for_id)(self, cmd, backingID);
}

static IMP orig_get_compute_info;
static void hooked_get_compute_info(id self, SEL cmd, uint32_t ref, uint32_t maxKey,
                                    uint32_t count, uint64_t offset,
                                    void (^completion)(uint32_t, NSError *))
{
    sync_object_list_for_task(self);
    uint64_t byteLen = (uint64_t)count * 8;
    void (^wrapped)(uint32_t, NSError *) = ^(uint32_t result, NSError *error) {
        PGTask_s *task = task_struct_for_local_task(self);
        if (task && byteLen) sync_task_to_guest(task, offset, byteLen);
        if (completion) completion(result, error);
    };
    ((void (*)(id, SEL, uint32_t, uint32_t, uint32_t, uint64_t, id))orig_get_compute_info)(
        self, cmd, ref, maxKey, count, offset, wrapped);
}

static IMP orig_heap_size_and_align;
static void hooked_heap_size_and_align(id self, SEL cmd, const void *payload, uint32_t payloadLen,
                                       uint64_t replyOffset, uint64_t replyLen,
                                       void (^completion)(uint32_t, NSError *))
{
    sync_object_list_for_task(self);
    void (^wrapped)(uint32_t, NSError *) = ^(uint32_t result, NSError *error) {
        PGTask_s *task = task_struct_for_local_task(self);
        if (task && replyLen) sync_task_to_guest(task, replyOffset, replyLen);
        if (completion) completion(result, error);
    };
    ((void (*)(id, SEL, const void *, uint32_t, uint64_t, uint64_t, id))orig_heap_size_and_align)(
        self, cmd, payload, payloadLen, replyOffset, replyLen, wrapped);
}

/* =========================================================================
 * Render-target memoryBarrier / textureBarrier pass splitter for Apple GPU
 * =========================================================================
 * On Apple Silicon TBDR GPUs, AGXMetal emulates MTLBarrierScopeRenderTargets
 * and textureBarrier in Rosetta x86_64 processes, but treats them as a no-op
 * in native ARM64 processes. Intel macOS guests (SkyLight / CoreAnimation
 * fixed_lpf_cpf_frag, CoreImage, etc.) rely on textureBarrier to sample the
 * active render target in subsequent draws within the same encoder.
 * Splitting the render pass (endEncoding + reopen with MTLLoadActionLoad +
 * replay bound encoder state) implements exact Intel barrier semantics using
 * standard public Metal APIs. */

struct VIMUsedResourceEntry {
    id<MTLResource> resource;
    MTLResourceUsage usage;
    MTLRenderStages stages;
    bool hasStages;
};

struct VIMUsedHeapEntry {
    id<MTLHeap> heap;
    MTLRenderStages stages;
    bool hasStages;
};

struct VIMBufferBinding {
    id<MTLBuffer> buffer;
    NSUInteger offset;
    NSUInteger stride;
    bool hasStride;
    NSData *bytes;
    bool bound;
};

struct VIMSamplerBinding {
    id<MTLSamplerState> sampler;
    float lodMin;
    float lodMax;
    float lodBias;
    bool hasLod;
    bool hasBias;
    bool bound;
};

@interface VIMBarrierRenderEncoder : NSObject {
@public
    id<MTLCommandBuffer> _cmdBuf;
    MTLRenderPassDescriptor *_pass;
    id<MTLRenderCommandEncoder> _inner;
    IMP _origRenderEncoder;

    id<MTLRenderPipelineState> _rps;
    id<MTLDepthStencilState> _dss;

    VIMBufferBinding _vbuf[31];
    VIMBufferBinding _fbuf[31];
    id<MTLTexture> _vtex[31];
    bool _vtexBound[31];
    id<MTLTexture> _ftex[31];
    bool _ftexBound[31];
    VIMSamplerBinding _vsmp[16];
    VIMSamplerBinding _fsmp[16];

    MTLViewport _viewports[16];
    NSUInteger _viewportCount;
    MTLScissorRect _scissors[16];
    NSUInteger _scissorCount;

    MTLCullMode _cullMode;
    bool _hasCullMode;
    MTLWinding _frontFacing;
    bool _hasFrontFacing;
    MTLTriangleFillMode _fillMode;
    bool _hasFillMode;
    MTLDepthClipMode _depthClip;
    bool _hasDepthClip;
    bool _depthClipSPI;
    float _depthBias, _slopeScale, _depthClamp;
    bool _hasDepthBias;
    float _blendR, _blendG, _blendB, _blendA;
    bool _hasBlendColor;
    uint32_t _stencilFront, _stencilBack;
    bool _hasStencilRef;
    MTLVisibilityResultMode _visMode;
    NSUInteger _visOffset;
    bool _hasVisMode;
    float _tessScale;
    bool _hasTessScale;
    id<MTLBuffer> _tessBuf;
    NSUInteger _tessOff, _tessStride;
    bool _hasTessBuf;

    std::vector<VIMUsedResourceEntry> _usedResources;
    std::vector<VIMUsedHeapEntry> _usedHeaps;

    MTLStoreAction _origColorStore[8];
    bool _deferredColorStore[8];
    MTLStoreAction _origDepthStore;
    bool _deferredDepthStore;
    MTLStoreAction _origStencilStore;
    bool _deferredStencilStore;
}
@end

@implementation VIMBarrierRenderEncoder

- (instancetype)initWithCommandBuffer:(id<MTLCommandBuffer>)cmdBuf
                       passDescriptor:(MTLRenderPassDescriptor *)pass
                       origDescriptor:(MTLRenderPassDescriptor *)origPass
                         innerEncoder:(id<MTLRenderCommandEncoder>)inner
                    origRenderEncoder:(IMP)origRenderEncoder
{
    self = [super init];
    if (self) {
        _cmdBuf = [cmdBuf retain];
        _pass = [pass copy];
        _inner = [inner retain];
        _origRenderEncoder = origRenderEncoder;
        MTLRenderPassDescriptor *src = origPass ?: pass;
        for (NSUInteger i = 0; i < 8; i++) {
            MTLRenderPassColorAttachmentDescriptor *a = _pass.colorAttachments[i];
            MTLRenderPassColorAttachmentDescriptor *oa = src.colorAttachments[i];
            _origColorStore[i] = oa.storeAction;
            _deferredColorStore[i] = (a.texture && a.storeAction == MTLStoreActionUnknown &&
                                      oa.storeAction != MTLStoreActionUnknown);
        }
        _origDepthStore = src.depthAttachment.storeAction;
        _deferredDepthStore = (_pass.depthAttachment.texture &&
                               _pass.depthAttachment.storeAction == MTLStoreActionUnknown &&
                               src.depthAttachment.storeAction != MTLStoreActionUnknown);
        _origStencilStore = src.stencilAttachment.storeAction;
        _deferredStencilStore = (_pass.stencilAttachment.texture &&
                                 _pass.stencilAttachment.storeAction == MTLStoreActionUnknown &&
                                 src.stencilAttachment.storeAction != MTLStoreActionUnknown);
    }
    return self;
}

- (void)releaseTrackedState
{
    [_rps release]; _rps = nil;
    [_dss release]; _dss = nil;
    [_tessBuf release]; _tessBuf = nil;
    for (int i = 0; i < 31; i++) {
        [_vbuf[i].buffer release]; _vbuf[i].buffer = nil;
        [_vbuf[i].bytes release]; _vbuf[i].bytes = nil;
        _vbuf[i].bound = false;
        [_fbuf[i].buffer release]; _fbuf[i].buffer = nil;
        [_fbuf[i].bytes release]; _fbuf[i].bytes = nil;
        _fbuf[i].bound = false;
        [_vtex[i] release]; _vtex[i] = nil; _vtexBound[i] = false;
        [_ftex[i] release]; _ftex[i] = nil; _ftexBound[i] = false;
    }
    for (int i = 0; i < 16; i++) {
        [_vsmp[i].sampler release]; _vsmp[i].sampler = nil; _vsmp[i].bound = false;
        [_fsmp[i].sampler release]; _fsmp[i].sampler = nil; _fsmp[i].bound = false;
    }
    for (auto &e : _usedResources) [e.resource release];
    _usedResources.clear();
    for (auto &e : _usedHeaps) [e.heap release];
    _usedHeaps.clear();
}

- (void)dealloc
{
    [self releaseTrackedState];
    [_inner release];
    [_pass release];
    [_cmdBuf release];
    [super dealloc];
}

- (BOOL)conformsToProtocol:(Protocol *)aProtocol
{
    return [_inner conformsToProtocol:aProtocol] || [super conformsToProtocol:aProtocol];
}

- (BOOL)respondsToSelector:(SEL)aSelector
{
    return [super respondsToSelector:aSelector] || [_inner respondsToSelector:aSelector];
}

- (id)forwardingTargetForSelector:(SEL)aSelector
{
    return _inner;
}

- (NSMethodSignature *)methodSignatureForSelector:(SEL)aSelector
{
    return [super methodSignatureForSelector:aSelector] ?: [(id)_inner methodSignatureForSelector:aSelector];
}

- (void)forwardInvocation:(NSInvocation *)anInvocation
{
    [anInvocation invokeWithTarget:_inner];
}

- (void)splitRenderPass
{
    if (!_inner || !_cmdBuf || !_pass || !_origRenderEncoder) return;

    /* Ensure unknown (and deferred DontCare/MultisampleResolve) store actions
     * flush to memory before splitting so transient attachments such as
     * RenderBox's RG16Float coverage mask survive the pass boundary. */
    for (NSUInteger i = 0; i < 8; i++) {
        MTLRenderPassColorAttachmentDescriptor *a = _pass.colorAttachments[i];
        if (a.texture && a.texture.storageMode != MTLStorageModeMemoryless &&
            a.storeAction == MTLStoreActionUnknown) {
            MTLStoreAction flushAction = a.resolveTexture
                ? MTLStoreActionStoreAndMultisampleResolve : MTLStoreActionStore;
            [_inner setColorStoreAction:flushAction atIndex:i];
        }
    }
    if (_pass.depthAttachment.texture &&
        _pass.depthAttachment.texture.storageMode != MTLStorageModeMemoryless &&
        _pass.depthAttachment.storeAction == MTLStoreActionUnknown) {
        MTLStoreAction flushAction = _pass.depthAttachment.resolveTexture
            ? MTLStoreActionStoreAndMultisampleResolve : MTLStoreActionStore;
        [_inner setDepthStoreAction:flushAction];
    }
    if (_pass.stencilAttachment.texture &&
        _pass.stencilAttachment.texture.storageMode != MTLStorageModeMemoryless &&
        _pass.stencilAttachment.storeAction == MTLStoreActionUnknown) {
        MTLStoreAction flushAction = _pass.stencilAttachment.resolveTexture
            ? MTLStoreActionStoreAndMultisampleResolve : MTLStoreActionStore;
        [_inner setStencilStoreAction:flushAction];
    }

    [_inner endEncoding];
    [_inner release];
    _inner = nil;

    MTLRenderPassDescriptor *resume = [_pass copy];
    for (NSUInteger i = 0; i < 8; i++) {
        MTLRenderPassColorAttachmentDescriptor *a = resume.colorAttachments[i];
        if (a.texture && a.texture.storageMode != MTLStorageModeMemoryless) {
            a.loadAction = MTLLoadActionLoad;
        }
    }
    if (resume.depthAttachment.texture &&
        resume.depthAttachment.texture.storageMode != MTLStorageModeMemoryless) {
        resume.depthAttachment.loadAction = MTLLoadActionLoad;
    }
    if (resume.stencilAttachment.texture &&
        resume.stencilAttachment.texture.storageMode != MTLStorageModeMemoryless) {
        resume.stencilAttachment.loadAction = MTLLoadActionLoad;
    }

    id newInner = ((id (*)(id, SEL, id))_origRenderEncoder)(
        _cmdBuf, @selector(renderCommandEncoderWithDescriptor:), resume);
    [resume release];
    _inner = [newInner retain];
    if (!_inner) return;

    /* Replay all tracked encoder state onto the reopened render encoder. */
    if (_rps) [_inner setRenderPipelineState:_rps];
    if (_dss) [_inner setDepthStencilState:_dss];
    if (_viewportCount == 1) {
        [_inner setViewport:_viewports[0]];
    } else if (_viewportCount > 1) {
        [_inner setViewports:_viewports count:_viewportCount];
    }
    if (_scissorCount == 1) {
        [_inner setScissorRect:_scissors[0]];
    } else if (_scissorCount > 1) {
        [_inner setScissorRects:_scissors count:_scissorCount];
    }
    if (_hasCullMode) [_inner setCullMode:_cullMode];
    if (_hasFrontFacing) [_inner setFrontFacingWinding:_frontFacing];
    if (_hasFillMode) [_inner setTriangleFillMode:_fillMode];
    if (_hasDepthClip) {
        if (_depthClipSPI) {
            ((void (*)(id, SEL, MTLDepthClipMode))objc_msgSend)(
                _inner, sel_registerName("setDepthClipModeSPI:"), _depthClip);
        } else {
            [_inner setDepthClipMode:_depthClip];
        }
    }
    if (_hasDepthBias) [_inner setDepthBias:_depthBias slopeScale:_slopeScale clamp:_depthClamp];
    if (_hasBlendColor) [_inner setBlendColorRed:_blendR green:_blendG blue:_blendB alpha:_blendA];
    if (_hasStencilRef) [_inner setStencilFrontReferenceValue:_stencilFront backReferenceValue:_stencilBack];
    if (_hasVisMode) [_inner setVisibilityResultMode:_visMode offset:_visOffset];
    if (_hasTessScale) [_inner setTessellationFactorScale:_tessScale];
    if (_hasTessBuf) {
        [_inner setTessellationFactorBuffer:_tessBuf offset:_tessOff instanceStride:_tessStride];
    }

    for (NSUInteger i = 0; i < 31; i++) {
        if (_vbuf[i].bound) {
            if (_vbuf[i].bytes) {
                [_inner setVertexBytes:_vbuf[i].bytes.bytes length:_vbuf[i].bytes.length atIndex:i];
            } else if (_vbuf[i].hasStride) {
                ((void (*)(id, SEL, id, NSUInteger, NSUInteger, NSUInteger))objc_msgSend)(
                    _inner, sel_registerName("setVertexBuffer:offset:attributeStride:atIndex:"),
                    _vbuf[i].buffer, _vbuf[i].offset, _vbuf[i].stride, i);
            } else {
                [_inner setVertexBuffer:_vbuf[i].buffer offset:_vbuf[i].offset atIndex:i];
            }
        }
        if (_fbuf[i].bound) {
            if (_fbuf[i].bytes) {
                [_inner setFragmentBytes:_fbuf[i].bytes.bytes length:_fbuf[i].bytes.length atIndex:i];
            } else {
                [_inner setFragmentBuffer:_fbuf[i].buffer offset:_fbuf[i].offset atIndex:i];
            }
        }
        if (_vtexBound[i]) [_inner setVertexTexture:_vtex[i] atIndex:i];
        if (_ftexBound[i]) [_inner setFragmentTexture:_ftex[i] atIndex:i];
    }
    for (NSUInteger i = 0; i < 16; i++) {
        if (_vsmp[i].bound) {
            if (_vsmp[i].hasBias) {
                ((void (*)(id, SEL, id, float, float, float, NSUInteger))objc_msgSend)(
                    _inner, sel_registerName("setVertexSamplerState:lodMinClamp:lodMaxClamp:lodBias:atIndex:"),
                    _vsmp[i].sampler, _vsmp[i].lodMin, _vsmp[i].lodMax, _vsmp[i].lodBias, i);
            } else if (_vsmp[i].hasLod) {
                [_inner setVertexSamplerState:_vsmp[i].sampler lodMinClamp:_vsmp[i].lodMin lodMaxClamp:_vsmp[i].lodMax atIndex:i];
            } else {
                [_inner setVertexSamplerState:_vsmp[i].sampler atIndex:i];
            }
        }
        if (_fsmp[i].bound) {
            if (_fsmp[i].hasBias) {
                ((void (*)(id, SEL, id, float, float, float, NSUInteger))objc_msgSend)(
                    _inner, sel_registerName("setFragmentSamplerState:lodMinClamp:lodMaxClamp:lodBias:atIndex:"),
                    _fsmp[i].sampler, _fsmp[i].lodMin, _fsmp[i].lodMax, _fsmp[i].lodBias, i);
            } else if (_fsmp[i].hasLod) {
                [_inner setFragmentSamplerState:_fsmp[i].sampler lodMinClamp:_fsmp[i].lodMin lodMaxClamp:_fsmp[i].lodMax atIndex:i];
            } else {
                [_inner setFragmentSamplerState:_fsmp[i].sampler atIndex:i];
            }
        }
    }
    for (const auto &e : _usedResources) {
        if (e.hasStages) {
            [_inner useResource:e.resource usage:e.usage stages:e.stages];
        } else {
            [_inner useResource:e.resource usage:e.usage];
        }
    }
    for (const auto &e : _usedHeaps) {
        if (e.hasStages) {
            [_inner useHeap:e.heap stages:e.stages];
        } else {
            [_inner useHeap:e.heap];
        }
    }
}

static bool textures_alias(id<MTLTexture> a, id<MTLResource> r)
{
    if (!a || !r) return false;
    if ((id<MTLResource>)a == r) return true;
    if (![r conformsToProtocol:@protocol(MTLTexture)]) return false;
    id<MTLTexture> b = (id<MTLTexture>)r;
    id<MTLTexture> rootA = a.parentTexture ?: a;
    id<MTLTexture> rootB = b.parentTexture ?: b;
    return rootA == rootB;
}

- (BOOL)resourcesContainAttachment:(const id<MTLResource> *)resources count:(NSUInteger)count
{
    if (!resources) return NO;
    for (NSUInteger i = 0; i < count; i++) {
        id<MTLResource> r = resources[i];
        if (!r) continue;
        for (NSUInteger c = 0; c < 8; c++) {
            if (textures_alias(_pass.colorAttachments[c].texture, r)) return YES;
        }
        if (textures_alias(_pass.depthAttachment.texture, r) ||
            textures_alias(_pass.stencilAttachment.texture, r)) return YES;
    }
    return NO;
}

/* --- Barrier entry points --- */

- (void)textureBarrier
{
    [self splitRenderPass];
}

- (void)memoryBarrierWithScope:(MTLBarrierScope)scope
                   afterStages:(MTLRenderStages)after
                  beforeStages:(MTLRenderStages)before
{
    if (scope & MTLBarrierScopeRenderTargets) {
        [self splitRenderPass];
        MTLBarrierScope rem = scope & ~MTLBarrierScopeRenderTargets;
        if (rem) {
            [_inner memoryBarrierWithScope:rem afterStages:after beforeStages:before];
        }
        return;
    }
    [_inner memoryBarrierWithScope:scope afterStages:after beforeStages:before];
}

- (void)memoryBarrierWithResources:(const id<MTLResource> *)resources
                             count:(NSUInteger)count
                       afterStages:(MTLRenderStages)after
                      beforeStages:(MTLRenderStages)before
{
    if ([self resourcesContainAttachment:resources count:count]) {
        [self splitRenderPass];
        return;
    }
    [_inner memoryBarrierWithResources:resources count:count afterStages:after beforeStages:before];
}

/* --- Lifecycle --- */

- (void)endEncoding
{
    /* Restore original guest storeAction for any deferred attachments before
     * finishing the final render pass. */
    for (NSUInteger i = 0; i < 8; i++) {
        if (_deferredColorStore[i] && _pass.colorAttachments[i].storeAction == MTLStoreActionUnknown) {
            [_inner setColorStoreAction:_origColorStore[i] atIndex:i];
        }
    }
    if (_deferredDepthStore && _pass.depthAttachment.storeAction == MTLStoreActionUnknown) {
        [_inner setDepthStoreAction:_origDepthStore];
    }
    if (_deferredStencilStore && _pass.stencilAttachment.storeAction == MTLStoreActionUnknown) {
        [_inner setStencilStoreAction:_origStencilStore];
    }
    [_inner endEncoding];
    [self releaseTrackedState];
}

/* --- State tracking --- */

- (void)setRenderPipelineState:(id<MTLRenderPipelineState>)pipelineState
{
    [pipelineState retain]; [_rps release]; _rps = pipelineState;
    [_inner setRenderPipelineState:pipelineState];
}

- (void)setDepthStencilState:(id<MTLDepthStencilState>)depthStencilState
{
    [depthStencilState retain]; [_dss release]; _dss = depthStencilState;
    [_inner setDepthStencilState:depthStencilState];
}

- (void)setViewport:(MTLViewport)viewport
{
    _viewports[0] = viewport; _viewportCount = 1;
    [_inner setViewport:viewport];
}

- (void)setViewports:(const MTLViewport *)viewports count:(NSUInteger)count
{
    NSUInteger n = count < 16 ? count : 16;
    if (viewports && n) memcpy(_viewports, viewports, n * sizeof(MTLViewport));
    _viewportCount = n;
    [_inner setViewports:viewports count:count];
}

- (void)setScissorRect:(MTLScissorRect)rect
{
    _scissors[0] = rect; _scissorCount = 1;
    [_inner setScissorRect:rect];
}

- (void)setScissorRects:(const MTLScissorRect *)scissorRects count:(NSUInteger)count
{
    NSUInteger n = count < 16 ? count : 16;
    if (scissorRects && n) memcpy(_scissors, scissorRects, n * sizeof(MTLScissorRect));
    _scissorCount = n;
    [_inner setScissorRects:scissorRects count:count];
}

- (void)setCullMode:(MTLCullMode)cullMode
{
    _cullMode = cullMode; _hasCullMode = true;
    [_inner setCullMode:cullMode];
}

- (void)setFrontFacingWinding:(MTLWinding)frontFacingWinding
{
    _frontFacing = frontFacingWinding; _hasFrontFacing = true;
    [_inner setFrontFacingWinding:frontFacingWinding];
}

- (void)setTriangleFillMode:(MTLTriangleFillMode)fillMode
{
    _fillMode = fillMode; _hasFillMode = true;
    [_inner setTriangleFillMode:fillMode];
}

- (void)setDepthClipMode:(MTLDepthClipMode)depthClipMode
{
    _depthClip = depthClipMode; _hasDepthClip = true; _depthClipSPI = false;
    [_inner setDepthClipMode:depthClipMode];
}

- (void)setDepthClipModeSPI:(MTLDepthClipMode)depthClipMode
{
    _depthClip = depthClipMode; _hasDepthClip = true; _depthClipSPI = true;
    ((void (*)(id, SEL, MTLDepthClipMode))objc_msgSend)(
        _inner, sel_registerName("setDepthClipModeSPI:"), depthClipMode);
}

- (void)setDepthBias:(float)depthBias slopeScale:(float)slopeScale clamp:(float)clamp
{
    _depthBias = depthBias; _slopeScale = slopeScale; _depthClamp = clamp; _hasDepthBias = true;
    [_inner setDepthBias:depthBias slopeScale:slopeScale clamp:clamp];
}

- (void)setBlendColorRed:(float)red green:(float)green blue:(float)blue alpha:(float)alpha
{
    _blendR = red; _blendG = green; _blendB = blue; _blendA = alpha; _hasBlendColor = true;
    [_inner setBlendColorRed:red green:green blue:blue alpha:alpha];
}

- (void)setStencilReferenceValue:(uint32_t)referenceValue
{
    _stencilFront = referenceValue; _stencilBack = referenceValue; _hasStencilRef = true;
    [_inner setStencilReferenceValue:referenceValue];
}

- (void)setStencilFrontReferenceValue:(uint32_t)frontReferenceValue backReferenceValue:(uint32_t)backReferenceValue
{
    _stencilFront = frontReferenceValue; _stencilBack = backReferenceValue; _hasStencilRef = true;
    [_inner setStencilFrontReferenceValue:frontReferenceValue backReferenceValue:backReferenceValue];
}

- (void)setVisibilityResultMode:(MTLVisibilityResultMode)mode offset:(NSUInteger)offset
{
    _visMode = mode; _visOffset = offset; _hasVisMode = true;
    [_inner setVisibilityResultMode:mode offset:offset];
}

- (void)setTessellationFactorScale:(float)scale
{
    _tessScale = scale; _hasTessScale = true;
    [_inner setTessellationFactorScale:scale];
}

- (void)setTessellationFactorBuffer:(id<MTLBuffer>)buffer offset:(NSUInteger)offset instanceStride:(NSUInteger)instanceStride
{
    [buffer retain]; [_tessBuf release]; _tessBuf = buffer;
    _tessOff = offset; _tessStride = instanceStride; _hasTessBuf = true;
    [_inner setTessellationFactorBuffer:buffer offset:offset instanceStride:instanceStride];
}

- (void)setColorStoreAction:(MTLStoreAction)storeAction atIndex:(NSUInteger)colorAttachmentIndex
{
    if (colorAttachmentIndex < 8) {
        _pass.colorAttachments[colorAttachmentIndex].storeAction = storeAction;
        _deferredColorStore[colorAttachmentIndex] = false;
    }
    [_inner setColorStoreAction:storeAction atIndex:colorAttachmentIndex];
}

- (void)setColorStoreActionOptions:(MTLStoreActionOptions)storeActionOptions atIndex:(NSUInteger)colorAttachmentIndex
{
    if (colorAttachmentIndex < 8) _pass.colorAttachments[colorAttachmentIndex].storeActionOptions = storeActionOptions;
    [_inner setColorStoreActionOptions:storeActionOptions atIndex:colorAttachmentIndex];
}

- (void)setDepthStoreAction:(MTLStoreAction)storeAction
{
    _pass.depthAttachment.storeAction = storeAction;
    _deferredDepthStore = false;
    [_inner setDepthStoreAction:storeAction];
}

- (void)setDepthStoreActionOptions:(MTLStoreActionOptions)storeActionOptions
{
    _pass.depthAttachment.storeActionOptions = storeActionOptions;
    [_inner setDepthStoreActionOptions:storeActionOptions];
}

- (void)setStencilStoreAction:(MTLStoreAction)storeAction
{
    _pass.stencilAttachment.storeAction = storeAction;
    _deferredStencilStore = false;
    [_inner setStencilStoreAction:storeAction];
}

- (void)setStencilStoreActionOptions:(MTLStoreActionOptions)storeActionOptions
{
    _pass.stencilAttachment.storeActionOptions = storeActionOptions;
    [_inner setStencilStoreActionOptions:storeActionOptions];
}

/* --- Vertex buffers --- */

- (void)setVertexBytes:(const void *)bytes length:(NSUInteger)length atIndex:(NSUInteger)index
{
    if (index < 31) {
        [_vbuf[index].buffer release]; _vbuf[index].buffer = nil;
        [_vbuf[index].bytes release]; _vbuf[index].bytes = bytes ? [[NSData alloc] initWithBytes:bytes length:length] : nil;
        _vbuf[index].offset = 0; _vbuf[index].hasStride = false; _vbuf[index].bound = true;
    }
    [_inner setVertexBytes:bytes length:length atIndex:index];
}

- (void)setVertexBuffer:(id<MTLBuffer>)buffer offset:(NSUInteger)offset atIndex:(NSUInteger)index
{
    if (index < 31) {
        [buffer retain]; [_vbuf[index].buffer release]; _vbuf[index].buffer = buffer;
        [_vbuf[index].bytes release]; _vbuf[index].bytes = nil;
        _vbuf[index].offset = offset; _vbuf[index].hasStride = false; _vbuf[index].bound = true;
    }
    [_inner setVertexBuffer:buffer offset:offset atIndex:index];
}

- (void)setVertexBuffer:(id<MTLBuffer>)buffer offset:(NSUInteger)offset attributeStride:(NSUInteger)stride atIndex:(NSUInteger)index
{
    if (index < 31) {
        [buffer retain]; [_vbuf[index].buffer release]; _vbuf[index].buffer = buffer;
        [_vbuf[index].bytes release]; _vbuf[index].bytes = nil;
        _vbuf[index].offset = offset; _vbuf[index].stride = stride; _vbuf[index].hasStride = true; _vbuf[index].bound = true;
    }
    ((void (*)(id, SEL, id, NSUInteger, NSUInteger, NSUInteger))objc_msgSend)(
        _inner, sel_registerName("setVertexBuffer:offset:attributeStride:atIndex:"),
        buffer, offset, stride, index);
}

- (void)setVertexBufferOffset:(NSUInteger)offset atIndex:(NSUInteger)index
{
    if (index < 31) _vbuf[index].offset = offset;
    [_inner setVertexBufferOffset:offset atIndex:index];
}

- (void)setVertexBufferOffset:(NSUInteger)offset attributeStride:(NSUInteger)stride atIndex:(NSUInteger)index
{
    if (index < 31) { _vbuf[index].offset = offset; _vbuf[index].stride = stride; _vbuf[index].hasStride = true; }
    ((void (*)(id, SEL, NSUInteger, NSUInteger, NSUInteger))objc_msgSend)(
        _inner, sel_registerName("setVertexBufferOffset:attributeStride:atIndex:"),
        offset, stride, index);
}

- (void)setVertexBuffers:(const id<MTLBuffer> *)buffers offsets:(const NSUInteger *)offsets withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 31) {
            id<MTLBuffer> b = buffers ? buffers[i] : nil;
            [b retain]; [_vbuf[idx].buffer release]; _vbuf[idx].buffer = b;
            [_vbuf[idx].bytes release]; _vbuf[idx].bytes = nil;
            _vbuf[idx].offset = offsets ? offsets[i] : 0;
            _vbuf[idx].hasStride = false; _vbuf[idx].bound = true;
        }
    }
    [_inner setVertexBuffers:buffers offsets:offsets withRange:range];
}

- (void)setVertexBuffers:(const id<MTLBuffer> *)buffers offsets:(const NSUInteger *)offsets attributeStrides:(const NSUInteger *)strides withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 31) {
            id<MTLBuffer> b = buffers ? buffers[i] : nil;
            [b retain]; [_vbuf[idx].buffer release]; _vbuf[idx].buffer = b;
            [_vbuf[idx].bytes release]; _vbuf[idx].bytes = nil;
            _vbuf[idx].offset = offsets ? offsets[i] : 0;
            _vbuf[idx].stride = strides ? strides[i] : 0;
            _vbuf[idx].hasStride = true; _vbuf[idx].bound = true;
        }
    }
    ((void (*)(id, SEL, const id *, const NSUInteger *, const NSUInteger *, NSRange))objc_msgSend)(
        _inner, sel_registerName("setVertexBuffers:offsets:attributeStrides:withRange:"),
        buffers, offsets, strides, range);
}

/* --- Fragment buffers --- */

- (void)setFragmentBytes:(const void *)bytes length:(NSUInteger)length atIndex:(NSUInteger)index
{
    if (index < 31) {
        [_fbuf[index].buffer release]; _fbuf[index].buffer = nil;
        [_fbuf[index].bytes release]; _fbuf[index].bytes = bytes ? [[NSData alloc] initWithBytes:bytes length:length] : nil;
        _fbuf[index].offset = 0; _fbuf[index].bound = true;
    }
    [_inner setFragmentBytes:bytes length:length atIndex:index];
}

- (void)setFragmentBuffer:(id<MTLBuffer>)buffer offset:(NSUInteger)offset atIndex:(NSUInteger)index
{
    if (index < 31) {
        [buffer retain]; [_fbuf[index].buffer release]; _fbuf[index].buffer = buffer;
        [_fbuf[index].bytes release]; _fbuf[index].bytes = nil;
        _fbuf[index].offset = offset; _fbuf[index].bound = true;
    }
    [_inner setFragmentBuffer:buffer offset:offset atIndex:index];
}

- (void)setFragmentBufferOffset:(NSUInteger)offset atIndex:(NSUInteger)index
{
    if (index < 31) _fbuf[index].offset = offset;
    [_inner setFragmentBufferOffset:offset atIndex:index];
}

- (void)setFragmentBuffers:(const id<MTLBuffer> *)buffers offsets:(const NSUInteger *)offsets withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 31) {
            id<MTLBuffer> b = buffers ? buffers[i] : nil;
            [b retain]; [_fbuf[idx].buffer release]; _fbuf[idx].buffer = b;
            [_fbuf[idx].bytes release]; _fbuf[idx].bytes = nil;
            _fbuf[idx].offset = offsets ? offsets[i] : 0; _fbuf[idx].bound = true;
        }
    }
    [_inner setFragmentBuffers:buffers offsets:offsets withRange:range];
}

/* --- Textures --- */

- (void)setVertexTexture:(id<MTLTexture>)texture atIndex:(NSUInteger)index
{
    if (index < 31) { [texture retain]; [_vtex[index] release]; _vtex[index] = texture; _vtexBound[index] = true; }
    [_inner setVertexTexture:texture atIndex:index];
}

- (void)setVertexTextures:(const id<MTLTexture> *)textures withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 31) {
            id<MTLTexture> t = textures ? textures[i] : nil;
            [t retain]; [_vtex[idx] release]; _vtex[idx] = t; _vtexBound[idx] = true;
        }
    }
    [_inner setVertexTextures:textures withRange:range];
}

- (void)setFragmentTexture:(id<MTLTexture>)texture atIndex:(NSUInteger)index
{
    if (index < 31) { [texture retain]; [_ftex[index] release]; _ftex[index] = texture; _ftexBound[index] = true; }
    [_inner setFragmentTexture:texture atIndex:index];
}

- (void)setFragmentTextures:(const id<MTLTexture> *)textures withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 31) {
            id<MTLTexture> t = textures ? textures[i] : nil;
            [t retain]; [_ftex[idx] release]; _ftex[idx] = t; _ftexBound[idx] = true;
        }
    }
    [_inner setFragmentTextures:textures withRange:range];
}

/* --- Samplers --- */

- (void)setVertexSamplerState:(id<MTLSamplerState>)sampler atIndex:(NSUInteger)index
{
    if (index < 16) {
        [sampler retain]; [_vsmp[index].sampler release]; _vsmp[index].sampler = sampler;
        _vsmp[index].hasLod = false; _vsmp[index].hasBias = false; _vsmp[index].bound = true;
    }
    [_inner setVertexSamplerState:sampler atIndex:index];
}

- (void)setVertexSamplerStates:(const id<MTLSamplerState> *)samplers withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 16) {
            id<MTLSamplerState> s = samplers ? samplers[i] : nil;
            [s retain]; [_vsmp[idx].sampler release]; _vsmp[idx].sampler = s;
            _vsmp[idx].hasLod = false; _vsmp[idx].hasBias = false; _vsmp[idx].bound = true;
        }
    }
    [_inner setVertexSamplerStates:samplers withRange:range];
}

- (void)setVertexSamplerState:(id<MTLSamplerState>)sampler lodMinClamp:(float)lodMinClamp lodMaxClamp:(float)lodMaxClamp atIndex:(NSUInteger)index
{
    if (index < 16) {
        [sampler retain]; [_vsmp[index].sampler release]; _vsmp[index].sampler = sampler;
        _vsmp[index].lodMin = lodMinClamp; _vsmp[index].lodMax = lodMaxClamp;
        _vsmp[index].hasLod = true; _vsmp[index].hasBias = false; _vsmp[index].bound = true;
    }
    [_inner setVertexSamplerState:sampler lodMinClamp:lodMinClamp lodMaxClamp:lodMaxClamp atIndex:index];
}

- (void)setVertexSamplerStates:(const id<MTLSamplerState> *)samplers lodMinClamps:(const float *)lodMinClamps lodMaxClamps:(const float *)lodMaxClamps withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 16) {
            id<MTLSamplerState> s = samplers ? samplers[i] : nil;
            [s retain]; [_vsmp[idx].sampler release]; _vsmp[idx].sampler = s;
            _vsmp[idx].lodMin = lodMinClamps ? lodMinClamps[i] : 0;
            _vsmp[idx].lodMax = lodMaxClamps ? lodMaxClamps[i] : FLT_MAX;
            _vsmp[idx].hasLod = true; _vsmp[idx].hasBias = false; _vsmp[idx].bound = true;
        }
    }
    [_inner setVertexSamplerStates:samplers lodMinClamps:lodMinClamps lodMaxClamps:lodMaxClamps withRange:range];
}

- (void)setVertexSamplerState:(id<MTLSamplerState>)sampler lodMinClamp:(float)lodMinClamp lodMaxClamp:(float)lodMaxClamp lodBias:(float)lodBias atIndex:(NSUInteger)index
{
    if (index < 16) {
        [sampler retain]; [_vsmp[index].sampler release]; _vsmp[index].sampler = sampler;
        _vsmp[index].lodMin = lodMinClamp; _vsmp[index].lodMax = lodMaxClamp; _vsmp[index].lodBias = lodBias;
        _vsmp[index].hasLod = true; _vsmp[index].hasBias = true; _vsmp[index].bound = true;
    }
    ((void (*)(id, SEL, id, float, float, float, NSUInteger))objc_msgSend)(
        _inner, sel_registerName("setVertexSamplerState:lodMinClamp:lodMaxClamp:lodBias:atIndex:"),
        sampler, lodMinClamp, lodMaxClamp, lodBias, index);
}

- (void)setFragmentSamplerState:(id<MTLSamplerState>)sampler atIndex:(NSUInteger)index
{
    if (index < 16) {
        [sampler retain]; [_fsmp[index].sampler release]; _fsmp[index].sampler = sampler;
        _fsmp[index].hasLod = false; _fsmp[index].hasBias = false; _fsmp[index].bound = true;
    }
    [_inner setFragmentSamplerState:sampler atIndex:index];
}

- (void)setFragmentSamplerStates:(const id<MTLSamplerState> *)samplers withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 16) {
            id<MTLSamplerState> s = samplers ? samplers[i] : nil;
            [s retain]; [_fsmp[idx].sampler release]; _fsmp[idx].sampler = s;
            _fsmp[idx].hasLod = false; _fsmp[idx].hasBias = false; _fsmp[idx].bound = true;
        }
    }
    [_inner setFragmentSamplerStates:samplers withRange:range];
}

- (void)setFragmentSamplerState:(id<MTLSamplerState>)sampler lodMinClamp:(float)lodMinClamp lodMaxClamp:(float)lodMaxClamp atIndex:(NSUInteger)index
{
    if (index < 16) {
        [sampler retain]; [_fsmp[index].sampler release]; _fsmp[index].sampler = sampler;
        _fsmp[index].lodMin = lodMinClamp; _fsmp[index].lodMax = lodMaxClamp;
        _fsmp[index].hasLod = true; _fsmp[index].hasBias = false; _fsmp[index].bound = true;
    }
    [_inner setFragmentSamplerState:sampler lodMinClamp:lodMinClamp lodMaxClamp:lodMaxClamp atIndex:index];
}

- (void)setFragmentSamplerStates:(const id<MTLSamplerState> *)samplers lodMinClamps:(const float *)lodMinClamps lodMaxClamps:(const float *)lodMaxClamps withRange:(NSRange)range
{
    for (NSUInteger i = 0; i < range.length; i++) {
        NSUInteger idx = range.location + i;
        if (idx < 16) {
            id<MTLSamplerState> s = samplers ? samplers[i] : nil;
            [s retain]; [_fsmp[idx].sampler release]; _fsmp[idx].sampler = s;
            _fsmp[idx].lodMin = lodMinClamps ? lodMinClamps[i] : 0;
            _fsmp[idx].lodMax = lodMaxClamps ? lodMaxClamps[i] : FLT_MAX;
            _fsmp[idx].hasLod = true; _fsmp[idx].hasBias = false; _fsmp[idx].bound = true;
        }
    }
    [_inner setFragmentSamplerStates:samplers lodMinClamps:lodMinClamps lodMaxClamps:lodMaxClamps withRange:range];
}

- (void)setFragmentSamplerState:(id<MTLSamplerState>)sampler lodMinClamp:(float)lodMinClamp lodMaxClamp:(float)lodMaxClamp lodBias:(float)lodBias atIndex:(NSUInteger)index
{
    if (index < 16) {
        [sampler retain]; [_fsmp[index].sampler release]; _fsmp[index].sampler = sampler;
        _fsmp[index].lodMin = lodMinClamp; _fsmp[index].lodMax = lodMaxClamp; _fsmp[index].lodBias = lodBias;
        _fsmp[index].hasLod = true; _fsmp[index].hasBias = true; _fsmp[index].bound = true;
    }
    ((void (*)(id, SEL, id, float, float, float, NSUInteger))objc_msgSend)(
        _inner, sel_registerName("setFragmentSamplerState:lodMinClamp:lodMaxClamp:lodBias:atIndex:"),
        sampler, lodMinClamp, lodMaxClamp, lodBias, index);
}

/* --- Residency --- */

- (void)useResource:(id<MTLResource>)resource usage:(MTLResourceUsage)usage
{
    if (resource) _usedResources.push_back({[resource retain], usage, 0, false});
    [_inner useResource:resource usage:usage];
}

- (void)useResource:(id<MTLResource>)resource usage:(MTLResourceUsage)usage stages:(MTLRenderStages)stages
{
    if (resource) _usedResources.push_back({[resource retain], usage, stages, true});
    [_inner useResource:resource usage:usage stages:stages];
}

- (void)useResources:(const id<MTLResource> *)resources count:(NSUInteger)count usage:(MTLResourceUsage)usage
{
    if (resources) {
        for (NSUInteger i = 0; i < count; i++) {
            if (resources[i]) _usedResources.push_back({[resources[i] retain], usage, 0, false});
        }
    }
    [_inner useResources:resources count:count usage:usage];
}

- (void)useResources:(const id<MTLResource> *)resources count:(NSUInteger)count usage:(MTLResourceUsage)usage stages:(MTLRenderStages)stages
{
    if (resources) {
        for (NSUInteger i = 0; i < count; i++) {
            if (resources[i]) _usedResources.push_back({[resources[i] retain], usage, stages, true});
        }
    }
    [_inner useResources:resources count:count usage:usage stages:stages];
}

- (void)useHeap:(id<MTLHeap>)heap
{
    if (heap) _usedHeaps.push_back({[heap retain], 0, false});
    [_inner useHeap:heap];
}

- (void)useHeap:(id<MTLHeap>)heap stages:(MTLRenderStages)stages
{
    if (heap) _usedHeaps.push_back({[heap retain], stages, true});
    [_inner useHeap:heap stages:stages];
}

- (void)useHeaps:(const id<MTLHeap> *)heaps count:(NSUInteger)count
{
    if (heaps) {
        for (NSUInteger i = 0; i < count; i++) {
            if (heaps[i]) _usedHeaps.push_back({[heaps[i] retain], 0, false});
        }
    }
    [_inner useHeaps:heaps count:count];
}

- (void)useHeaps:(const id<MTLHeap> *)heaps count:(NSUInteger)count stages:(MTLRenderStages)stages
{
    if (heaps) {
        for (NSUInteger i = 0; i < count; i++) {
            if (heaps[i]) _usedHeaps.push_back({[heaps[i] retain], stages, true});
        }
    }
    [_inner useHeaps:heaps count:count stages:stages];
}

@end

id apple_gfx_arm64_wrap_render_encoder(id cmdBuf,
                                       MTLRenderPassDescriptor *pass,
                                       MTLRenderPassDescriptor *origPass,
                                       id innerEncoder,
                                       IMP origRenderEncoder)
{
    if (!innerEncoder || !cmdBuf || !pass || !origRenderEncoder) return innerEncoder;
    VIMBarrierRenderEncoder *proxy = [[VIMBarrierRenderEncoder alloc]
        initWithCommandBuffer:cmdBuf
               passDescriptor:pass
               origDescriptor:origPass
                 innerEncoder:innerEncoder
            origRenderEncoder:origRenderEncoder];
    return [proxy autorelease];
}

static IMP replace_method(Class cls, const char *name, IMP replacement)
{
    SEL sel = sel_registerName(name);
    Method m = class_getInstanceMethod(cls, sel);
    if (!m) {
        fprintf(stderr, "PVG arm64 bridge: missing method -[%s %s]\n", class_getName(cls), name);
        _exit(62);
    }
    IMP old = method_getImplementation(m);
    class_replaceMethod(cls, sel, replacement, method_getTypeEncoding(m));
    return old;
}

static Ivar require_ivar(Class cls, const char *name)
{
    Ivar iv = class_getInstanceVariable(cls, name);
    if (!iv) {
        fprintf(stderr, "PVG arm64 bridge: missing ivar %s.%s\n", class_getName(cls), name);
        _exit(63);
    }
    return iv;
}

void apple_gfx_arm64_bridge_install(void)
{
    static bool installed = false;
    if (installed) {
        return;
    }
    installed = true;
    Class pti = NSClassFromString(@"PGPageTableIterator");
    Class device = NSClassFromString(@"_PGDevice");
    Class fifo = NSClassFromString(@"PGFIFO");
    Class cfifo = NSClassFromString(@"PGChildFIFO");
    Class task = NSClassFromString(@"PGLocalTask");
    if (!pti || !device || !fifo || !cfifo || !task) {
        fprintf(stderr, "PVG arm64 bridge: required PVG classes missing\n");
        _exit(60);
    }

    /* 1. Intel 4 KiB page table walker */
    g_pti_root_ivar = require_ivar(pti, "_root");
    g_pti_depth_ivar = require_ivar(pti, "_depth");
    g_pti_holes_ivar = require_ivar(pti, "_allowHoles");
    g_pti_read_ivar = require_ivar(pti, "_read");
    replace_method(pti, "visitPagesInRange:length:visitor:", (IMP)pti_visit_pages);

    /* 2. _PGDevice direct live mappings */
    replace_method(device, "newContiguousMapping:length:", (IMP)device_new_contiguous_mapping);
    replace_method(device, "newRangeMapping:rangeCount:totalLength:readOnly:", (IMP)device_new_range_mapping);

    /* 3. PGChildFIFO live 4 KiB page-pointer ring reader */
    g_fifo_mutex_ivar = require_ivar(fifo, "_fifoMutex");
    g_fifo_cond_ivar = require_ivar(fifo, "_fifoCond");
    g_fifo_cmdlen_ivar = require_ivar(fifo, "_commandLength");
    g_fifo_quiesced_ivar = require_ivar(fifo, "_quiesced");
    g_fifo_mapping_ivar = require_ivar(fifo, "_mapping");
    g_cfifo_read_off_ivar = require_ivar(cfifo, "_readOffset");
    g_cfifo_last_read_off_ivar = require_ivar(cfifo, "_lastReadOffset");
    g_cfifo_read_cnt_ivar = require_ivar(cfifo, "_readCount");
    g_cfifo_cache_written_ivar = require_ivar(cfifo, "_cacheWritten");
    g_cfifo_base_node_ivar = require_ivar(cfifo, "_baseNode");
    g_cfifo_base_ptr_ivar = require_ivar(cfifo, "_basePointer");
    g_cfifo_cmd_start_ivar = require_ivar(cfifo, "_cmdStart");
    replace_method(cfifo, "setupMapping", (IMP)child_fifo_setup_mapping);
    replace_method(cfifo, "teardownMapping", (IMP)child_fifo_teardown_mapping);
    replace_method(cfifo, "getFifoBytes:into:", (IMP)child_fifo_get_bytes);

    /* 4. PGLocalTask page shift, object list sync, and reply writeback */
    g_task_pti_ivar = require_ivar(task, "_pageTableIterator");
    g_task_info_ivar = require_ivar(task, "_taskInfo");
    g_task_root_ivar = require_ivar(task, "_taskRoot");
    orig_init_with_device = replace_method(task, "initWithDevice:taskRoot:length:taskID:",
        (IMP)hooked_init_with_device);
    orig_legacy_mapped_addr = replace_method(task, "legacyMappedAddressForOffset:length:",
        (IMP)hooked_legacy_mapped_addr);
    replace_method(task, "mappedAddressForPageNumber:length:", (IMP)task_mapped_page);
    orig_set_object_list = replace_method(task,
        "setObjectListOffset:objectListLength:placementListOffset:placementListLength:completionHandler:",
        (IMP)hooked_set_object_list);
    orig_do_exec = replace_method(task,
        "doExecIndirect:cmdBuffers:resourceList:fifoEvent:fifoEventValue:completionHandler:",
        (IMP)hooked_do_exec);
    orig_info_indirect = replace_method(task,
        "infoIndirectWithCmdBufCount:cmdBuffers:resourceCount:resources:stampIndex:fifoEvent:fifoEventValue:completionHandler:",
        (IMP)hooked_info_indirect);
    orig_delete_object = replace_method(task,
        "deleteObjectWithSerializedData:serializedDataSize:completionHandler:", (IMP)hooked_delete_object);
    orig_delete_resource = replace_method(task,
        "deleteResource:completionHandler:", (IMP)hooked_delete_resource);
    orig_invalidate_resources = replace_method(task,
        "invalidateResources:count:completionHandler:", (IMP)hooked_invalidate_resources);
    orig_discard_resources = replace_method(task,
        "discardResources:count:completionHandler:", (IMP)hooked_discard_resources);
    orig_replace_physical = replace_method(task,
        "replacePhysical:completionHandler:", (IMP)hooked_replace_physical);
    orig_delete_backing = replace_method(task,
        "deleteBacking:completionHandler:", (IMP)hooked_delete_backing);
    orig_new_shared_handle = replace_method(task,
        "newSharedTextureHandleForID:", (IMP)hooked_new_shared_handle);
    orig_backing_for_id = replace_method(task,
        "backingForID:", (IMP)hooked_backing_for_id);
    orig_prepared_backing_for_id = replace_method(task,
        "preparedBackingForID:", (IMP)hooked_prepared_backing_for_id);
    orig_get_compute_info = replace_method(task,
        "getComputeInfo:maxKey:count:offset:completionHandler:", (IMP)hooked_get_compute_info);
    orig_heap_size_and_align = replace_method(task,
        "heapTextureSizeAndAlign:serializerPayloadLength:replyVirtualOffset:replyLength:completionHandler:",
        (IMP)hooked_heap_size_and_align);

    fprintf(stderr, "PVG arm64 bridge installed (16 KiB host / 4 KiB Intel guest)\n");
}
