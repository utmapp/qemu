/*
 * H.264 decoding on the host for Mac OS X PowerPC guests: the guest's call
 * (an instruction that is invalid on every PowerPC, enabled by the mac99
 * machine's host-video property), the sessions with their queues of frames,
 * and the stub decoder for tests.
 *
 * Derived from Ptolemy (https://github.com/dadanobel/ptolemy,
 * GPL-2.0-or-later): src/video_guest.c (sessions, queue, stub) and the video
 * part of src/agent_guest.c (guest buffers, page by page). Ported to QEMU:
 * guest addresses are translated with ppc_xlate() and copied through
 * cpu_physical_memory_*(); locks are QemuMutex.
 *
 * Every guest buffer is checked page by page (RAM only, the caller's
 * translation, write permission for pictures) before a byte moves; a page
 * that is not mapped yet answers PTA_FAULT, and the guest touches it and
 * calls again.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "system/physmem.h"
#include "qemu/thread.h"
#include "qemu/timer.h"
#include "cpu.h"
#include "internal.h"
#include "exec/helper-proto.h"
#include "accel/tcg/getpc.h"
#include "hw/core/boards.h"
#include "host-video.h"

/* ---- sessions (Ptolemy src/video_guest.c) ---- */

enum {
    FREE,
    PENDING,
    READY,
    FAILED,
    DROPPED /* dropped while the decoder has it: free once the decoder is done */
};

typedef struct {
    uint32_t frame;
    int state;
    void *picture;
} Slot;

typedef struct {
    uint32_t id, width, height;
    const PPCHostVideoBackend *backend;
    void *decoder;
    uint64_t used;
    QemuMutex submitting; /* held around submit and close */
    Slot slot[PTV_QUEUE];
} Session;

/*
 * The lock guards the table and every slot. It is never held around submit
 * or close: the decoder's completions (ppc_host_video_done) take it, and may
 * come from inside submit.
 */
static QemuMutex lock;
static Session *table[PTV_SESSIONS];
static const PPCHostVideoBackend *backend;
static bool chosen;
static uint32_t last_id;

static void __attribute__((constructor)) host_video_init_lock(void)
{
    qemu_mutex_init(&lock);
}

static uint64_t now_ms(void)
{
    return qemu_clock_get_ms(QEMU_CLOCK_REALTIME);
}

extern const PPCHostVideoBackend host_video_stub;

/* Under the lock. PPC_HOST_VIDEO=stub: barcode pictures (tests); =0: none. */
static const PPCHostVideoBackend *choose(void)
{
    if (!chosen) {
        const char *v = getenv("PPC_HOST_VIDEO");

        chosen = true;
        if (v && !strcmp(v, "stub")) {
            backend = &host_video_stub;
        } else if (!v || strcmp(v, "0")) {
            backend = ppc_host_video_vt();
        }
    }
    return backend;
}

int ppc_host_video_enabled(void)
{
    int on;

    qemu_mutex_lock(&lock);
    on = choose() != NULL;
    qemu_mutex_unlock(&lock);
    return on;
}

/*
 * Under the lock: sessions idle for too long leave the table into gone[], for
 * end() after the lock; then the session of this id, or NULL.
 */
static Session *find(uint32_t id, Session *gone[PTV_SESSIONS])
{
    Session *s = NULL;
    uint64_t t = now_ms();

    for (unsigned i = 0; i < PTV_SESSIONS; i++) {
        if (table[i] && t - table[i]->used >= PTV_IDLE_MS) {
            gone[i] = table[i];
            table[i] = NULL;
        }
        if (table[i] && table[i]->id == id) {
            s = table[i];
            s->used = t;
        }
    }
    return s;
}

/*
 * Sessions already out of the table: each waits for a submission in flight
 * and for its decoder's last picture, then frees the pictures nobody fetched.
 */
static void end(Session *gone[PTV_SESSIONS])
{
    for (unsigned i = 0; i < PTV_SESSIONS; i++) {
        Session *s = gone[i];

        if (!s) {
            continue;
        }
        qemu_mutex_lock(&s->submitting);
        s->backend->close(s->decoder);
        qemu_mutex_unlock(&s->submitting);
        for (unsigned k = 0; k < PTV_QUEUE; k++) {
            if (s->slot[k].state == READY) {
                s->backend->release(s->slot[k].picture);
            }
        }
        qemu_mutex_destroy(&s->submitting);
        g_free(s);
    }
}

/* Under the lock: the slot that holds this frame, or NULL. */
static Slot *slot_of(Session *s, uint32_t frame)
{
    for (unsigned k = 0; k < PTV_QUEUE; k++) {
        if (s->slot[k].state != FREE && s->slot[k].frame == frame) {
            return &s->slot[k];
        }
    }
    return NULL;
}

static void vacate(Session *s, Slot *q)
{
    if (q->state == READY) {
        s->backend->release(q->picture);
    }
    q->state = FREE;
}

int ppc_host_video_open(const uint8_t *avcc, uint32_t n, uint32_t width,
                        uint32_t height, uint32_t *session)
{
    Session *gone[PTV_SESSIONS] = { 0 }, *s;
    const PPCHostVideoBackend *b;
    int rc = PTA_BUSY;

    if (!avcc || !n || !session || !width || !height ||
        width > PTV_MAX_WIDTH || height > PTV_MAX_HEIGHT || (width & 1)) {
        return PTA_INVALID; /* 2vuy pairs: an odd width stays in the guest */
    }
    qemu_mutex_lock(&lock);
    (void)find(0, gone);
    b = choose();
    for (unsigned i = 0; b && i < PTV_SESSIONS && rc == PTA_BUSY; i++) {
        if (table[i]) {
            continue;
        }
        s = g_new0(Session, 1);
        /* open makes no pictures, so it may run under the lock */
        s->decoder = b->open(avcc, n, width, height, s);
        if (!s->decoder) {
            g_free(s);
            rc = PTA_DENIED;
            break;
        }
        if (!last_id) {
            /* an id of an earlier QEMU is unlikely to name a session */
            last_id = (uint32_t)time(NULL) << 4;
        }
        if (!++last_id) {
            ++last_id;
        }
        *session = s->id = last_id;
        s->width = width;
        s->height = height;
        s->backend = b;
        s->used = now_ms();
        qemu_mutex_init(&s->submitting);
        table[i] = s;
        rc = PTA_OK;
    }
    if (!b) {
        rc = PTA_DENIED;
    }
    qemu_mutex_unlock(&lock);
    end(gone);
    return rc;
}

/* Queues one compressed frame and hands it to the decoder. PTA_AGAIN while
 * the queue is full or another thread submits. */
int ppc_host_video_decode(uint32_t session, uint32_t frame,
                          const uint8_t *data, uint32_t n)
{
    Session *gone[PTV_SESSIONS] = { 0 }, *s;
    Slot *q = NULL;
    int rc = PTA_CANCELLED;

    if (!data || !n || n > PTV_MAX_FRAME || frame == PTV_ALL) {
        return PTA_INVALID;
    }
    qemu_mutex_lock(&lock);
    s = find(session, gone);
    if (s) {
        for (unsigned k = 0; k < PTV_QUEUE && !q; k++) {
            if (s->slot[k].state == FREE) {
                q = &s->slot[k];
            }
        }
        if (slot_of(s, frame)) {
            rc = PTA_INVALID;
        } else if (!q || qemu_mutex_trylock(&s->submitting)) {
            rc = PTA_AGAIN; /* queue full, or another thread is submitting */
        } else {
            q->frame = frame;
            q->state = PENDING;
            q->picture = NULL;
            rc = PTA_OK;
        }
    }
    qemu_mutex_unlock(&lock);
    if (rc == PTA_OK) { /* s cannot end while its submitting lock is held */
        if (s->backend->submit(s->decoder, frame, data, n)) {
            qemu_mutex_lock(&lock);
            q = slot_of(s, frame);
            if (q) {
                vacate(s, q);
            }
            qemu_mutex_unlock(&lock);
            rc = PTA_DENIED;
        }
        qemu_mutex_unlock(&s->submitting);
    }
    end(gone);
    return rc;
}

/* The decoder's answer for one frame, from any thread: the picture waits in
 * its slot for ppc_host_video_fetch. */
void ppc_host_video_done(void *owner, uint32_t frame, void *picture)
{
    Session *s = owner; /* alive: its decoder is not closed yet */
    Slot *q;

    qemu_mutex_lock(&lock);
    q = slot_of(s, frame);
    if (q && q->state == PENDING) {
        q->state = picture ? READY : FAILED;
        q->picture = picture;
        picture = NULL;
    } else if (q && q->state == DROPPED) {
        q->state = FREE;
    }
    qemu_mutex_unlock(&lock);
    if (picture) {
        s->backend->release(picture); /* dropped meanwhile */
    }
}

/* Gives a decoded picture to write() and frees its slot; PTA_AGAIN while the
 * decoder still has the frame. */
int ppc_host_video_fetch(uint32_t session, uint32_t frame,
                         PPCHostVideoWrite write, void *context)
{
    Session *gone[PTV_SESSIONS] = { 0 }, *s;
    int rc = PTA_CANCELLED;

    qemu_mutex_lock(&lock);
    s = find(session, gone);
    if (s) {
        Slot *q = slot_of(s, frame);

        if (!q || q->state == DROPPED || !write) {
            rc = PTA_INVALID;
        } else if (q->state == PENDING) {
            rc = PTA_AGAIN;
        } else if (q->state == FAILED) {
            q->state = FREE;
            rc = PTA_DENIED;
        } else {
            uint32_t stride = 0;
            const uint8_t *rows = s->backend->pixels(q->picture, &stride);

            rc = rows && stride >= 2 * s->width ?
                 write(context, rows, stride, s->width, s->height) :
                 PTA_DENIED;
            if (rc == PTA_OK || rc == PTA_DENIED) {
                vacate(s, q);
            }
        }
    }
    qemu_mutex_unlock(&lock);
    end(gone);
    return rc;
}

/* Forgets a frame (or every frame, PTV_ALL) the guest will not fetch; one
 * still decoding is freed when it is done. */
int ppc_host_video_drop(uint32_t session, uint32_t frame)
{
    Session *gone[PTV_SESSIONS] = { 0 }, *s;

    qemu_mutex_lock(&lock);
    s = find(session, gone);
    for (unsigned k = 0; s && k < PTV_QUEUE; k++) {
        Slot *q = &s->slot[k];

        if (q->state == FREE || (frame != PTV_ALL && q->frame != frame)) {
            continue;
        }
        if (q->state == PENDING) {
            q->state = DROPPED;
        } else if (q->state != DROPPED) {
            vacate(s, q);
        }
    }
    qemu_mutex_unlock(&lock);
    end(gone);
    return s ? PTA_OK : PTA_CANCELLED;
}

/* Ends a session: its decoder is closed outside the lock. */
int ppc_host_video_close(uint32_t session)
{
    Session *gone[PTV_SESSIONS] = { 0 };
    int rc = PTA_CANCELLED;

    qemu_mutex_lock(&lock);
    if (find(session, gone)) {
        for (unsigned i = 0; i < PTV_SESSIONS; i++) {
            if (table[i] && table[i]->id == session) {
                gone[i] = table[i];
                table[i] = NULL;
                rc = PTA_OK;
            }
        }
    }
    qemu_mutex_unlock(&lock);
    end(gone);
    return rc;
}

/* ---- stub decoder: a picture that shows which frame it is ---- */

typedef struct {
    uint32_t width, height;
    void *owner;
} Stub;

typedef struct {
    uint32_t stride;
    uint8_t rows[];
} StubPicture;

static void *stub_open(const uint8_t *avcc, uint32_t n, uint32_t width,
                       uint32_t height, void *owner)
{
    Stub *d;

    if (n < 7 || avcc[0] != 1) { /* configurationVersion */
        return NULL;
    }
    d = g_new(Stub, 1);
    *d = (Stub){ width, height, owner };
    return d;
}

/* 32 vertical bars, the frame's number in binary, highest bit on the left. */
static int stub_submit(void *o, uint32_t frame, const uint8_t *data,
                       uint32_t n)
{
    Stub *d = o;
    StubPicture *p = g_malloc(sizeof(*p) + (size_t)d->width * 2 * d->height);

    p->stride = d->width * 2;
    for (uint32_t x = 0; x < d->width; x++) { /* 2vuy: Cb Y Cr Y */
        p->rows[2 * x] = 128;
        p->rows[2 * x + 1] =
            frame >> (31 - x * 32 / d->width) & 1 ? 235 : 16;
    }
    for (uint32_t y = 1; y < d->height; y++) {
        memcpy(p->rows + (size_t)y * p->stride, p->rows, p->stride);
    }
    ppc_host_video_done(d->owner, frame, p);
    return 0;
}

static const uint8_t *stub_pixels(void *picture, uint32_t *stride)
{
    StubPicture *p = picture;

    *stride = p->stride;
    return p->rows;
}

const PPCHostVideoBackend host_video_stub = {
    stub_open, stub_submit, stub_pixels, g_free, g_free
};

#ifndef __APPLE__
const PPCHostVideoBackend *ppc_host_video_vt(void)
{
    return NULL;
}
#endif

/* ---- the guest's call (Ptolemy src/agent_guest.c, video part) ---- */

/*
 * Validates every page of [ea, ea + n) under the caller's data translation:
 * RAM only (mac99's RAM starts at 0), and writable for a picture. physical[]
 * gets each page's address (the first one with ea's offset). Translating a
 * store also sets the guest PTE's changed bit, as the guest's own store would.
 */
static int guest_pages(PowerPCCPU *cpu, uint32_t ea, uint32_t n, bool write,
                       hwaddr *physical)
{
    CPUPPCState *env = &cpu->env;
    int mmu_idx = ppc_env_mmu_index(env, false);
    uint64_t ram = current_machine->ram_size;
    unsigned i = 0;

    if (!n || (uint64_t)ea + n > 0x100000000ull) {
        return PTA_FAULT;
    }
    while (n) {
        uint32_t k = MIN(4096 - (ea & 4095), n);
        hwaddr ra;
        int psize, prot;

        if (!ppc_xlate(cpu, ea, write ? MMU_DATA_STORE : MMU_DATA_LOAD,
                       &ra, &psize, &prot, mmu_idx, false) ||
            ra + k > ram) {
            return PTA_FAULT;
        }
        physical[i++] = ra;
        ea += k;
        n -= k;
    }
    return PTA_OK;
}

/* Reads [ea, ea + n) through the pages guest_pages() validated. */
static void guest_read(uint32_t ea, void *b, uint32_t n,
                       const hwaddr *physical)
{
    unsigned i = 0;

    while (n) {
        uint32_t k = MIN(4096 - (ea & 4095), n);

        physical_memory_read(physical[i++], b, k);
        b = (uint8_t *)b + k;
        ea += k;
        n -= k;
    }
}

typedef struct {
    PowerPCCPU *cpu;
    uint32_t ea, row_bytes;
} VideoTarget;

enum { VIDEO_ROW_SLACK = 4096 }; /* a row's padding: bounds the span */

static int video_write(void *o, const uint8_t *rows, uint32_t stride,
                       uint32_t width, uint32_t height)
{
    VideoTarget *t = o;
    uint32_t row = 2 * width, span;
    g_autofree hwaddr *physical = NULL;
    int rc;

    if (t->row_bytes < row || t->row_bytes > row + VIDEO_ROW_SLACK) {
        return PTA_INVALID;
    }
    span = (height - 1) * t->row_bytes + row; /* < 2304 rows of 12288 bytes */
    physical = g_new(hwaddr, span / 4096 + 2);
    rc = guest_pages(t->cpu, t->ea, span, true, physical);
    if (rc) {
        return rc;
    }
    /* a host store invalidates a guest reservation */
    t->cpu->env.reserve_addr = (target_ulong)-1;
    for (uint32_t y = 0; y < height; y++) {
        const uint8_t *from = rows + (size_t)y * stride;
        uint32_t ea = t->ea + y * t->row_bytes, left = row, k;

        for (; left; from += k, ea += k, left -= k) {
            hwaddr page = physical[(ea >> 12) - (t->ea >> 12)] & ~4095ull;

            k = MIN(4096 - (ea & 4095), left);
            physical_memory_write(page | (ea & 4095), from, k);
        }
    }
    return PTA_OK;
}

static int video(PowerPCCPU *cpu, uint32_t op)
{
    CPUPPCState *env = &cpu->env;
    uint32_t session = env->gpr[4], frame = env->gpr[5];
    uint32_t ea = env->gpr[6], n = env->gpr[7];

    switch (op) {
    case PTA_VIDEO_PROBE:
        env->gpr[4] = PTV_VERSION;
        env->gpr[5] = (uint32_t)ppc_host_video_enabled();
        return PTA_OK;
    case PTA_VIDEO_OPEN:
    case PTA_VIDEO_DECODE: {
        uint32_t limit = op == PTA_VIDEO_OPEN ? PTA_MAX_REQUEST : PTV_MAX_FRAME;
        g_autofree hwaddr *physical = NULL;
        g_autofree uint8_t *b = NULL;
        int rc;

        if (!n || n > limit) {
            return PTA_INVALID;
        }
        physical = g_new(hwaddr, n / 4096 + 2);
        rc = guest_pages(cpu, ea, n, false, physical);
        if (rc) {
            return rc;
        }
        b = g_malloc(n);
        guest_read(ea, b, n, physical);
        if (op == PTA_VIDEO_DECODE) {
            return ppc_host_video_decode(session, frame, b, n);
        }
        rc = ppc_host_video_open(b, n, frame >> 16, frame & 0xffff, &session);
        if (!rc) {
            env->gpr[4] = session;
        }
        return rc;
    }
    case PTA_VIDEO_FETCH: {
        VideoTarget t = { cpu, ea, n };

        return ppc_host_video_fetch(session, frame, video_write, &t);
    }
    case PTA_VIDEO_DROP:
        return ppc_host_video_drop(session, frame);
    default:
        return ppc_host_video_close(session);
    }
}

/*
 * The instruction PTA_INSN, translated only when the machine enables
 * host-video. With r0 = PTA_MAGIC and a video operation in r3 it is the call;
 * anything else stays the invalid instruction it is on a real Mac, so the
 * guest component's probe falls back to Apple's decoder there.
 */
void HELPER(host_video)(CPUPPCState *env)
{
    PowerPCCPU *cpu = env_archcpu(env);
    uint32_t op = env->gpr[3];
    target_ulong need = (1ull << MSR_PR) | (1ull << MSR_IR) | (1ull << MSR_DR);

    if ((uint32_t)env->gpr[0] != PTA_MAGIC ||
        op < PTA_VIDEO_PROBE || op > PTA_VIDEO_CLOSE) {
        raise_exception_err_ra(env, POWERPC_EXCP_HV_EMU,
                               POWERPC_EXCP_INVAL | POWERPC_EXCP_INVAL_INVAL,
                               GETPC());
    }
    /* user processes only, with their own translation */
    if ((env->msr & need) != need) {
        env->gpr[3] = PTA_DENIED;
        return;
    }
    env->gpr[3] = (uint32_t)video(cpu, op);
}
