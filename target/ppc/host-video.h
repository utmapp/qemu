/*
 * H.264 decoding on the host for Mac OS X PowerPC guests (QuickTime 7).
 *
 * Derived from Ptolemy (https://github.com/dadanobel/ptolemy, GPL-2.0-or-later):
 * include/pt_video.h and the video part of include/pt_agent.h. Ported to QEMU:
 * QEMU's thread and memory APIs, a machine property instead of PT_VIDEO's
 * default; the guest ABI (instruction, registers, results) is unchanged, so
 * Ptolemy's guest component works as it is.
 *
 * The guest's QuickTime component hands over a stream's description (avcC)
 * and its compressed frames in decoding order, each under a number of its own,
 * and takes the pictures back by number, in any order, as 2vuy. The decoder is
 * the host's (VideoToolbox): nothing of H.264 is parsed here or in the guest.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef PPC_HOST_VIDEO_H
#define PPC_HOST_VIDEO_H

/*
 * The call: r0 = PTA_MAGIC, then this word (primary opcode 0, invalid on every
 * PowerPC). r3 the operation; r4 session, r5 frame, r6 address, r7 length
 * unless noted; results in r3 and, where noted, r4 and r5.
 * PROBE: -> r4 PTV_VERSION, r5 1 when a decoder is there.
 * OPEN: r5 width << 16 | height, r6/r7 the avcC -> r4 session.
 * DECODE: r6/r7 the compressed frame (up to PTV_MAX_FRAME).
 * FETCH: r6 the 2vuy buffer, r7 its bytes per row.
 * DROP: r5 a frame or PTV_ALL. CLOSE.
 * Any other operation, or another r0, is the invalid instruction it always was.
 */
#define PTA_INSN 0x00005041u
#define PTA_MAGIC 0x50544147u
#define PTA_MAX_REQUEST 65536u

enum {
    PTA_OK,
    PTA_AGAIN,      /* not ready, or the queue is full: ask again */
    PTA_BUSY,       /* no session left */
    PTA_INVALID,    /* arguments, an unknown or repeated frame */
    PTA_FAULT,      /* a guest page is not mapped (or not writable) yet */
    PTA_DENIED,     /* video is off, or the decoder refused the stream/frame */
    PTA_CANCELLED   /* no such session (idle, or a new QEMU): open it again */
};

enum {
    PTA_VIDEO_PROBE = 32,
    PTA_VIDEO_OPEN,
    PTA_VIDEO_DECODE,
    PTA_VIDEO_FETCH,
    PTA_VIDEO_DROP,
    PTA_VIDEO_CLOSE
};

enum {
    PTV_VERSION = 1,
    PTV_SESSIONS = 4,
    PTV_QUEUE = 24,       /* frames submitted and not yet fetched or dropped */
    PTV_MAX_WIDTH = 4096,
    PTV_MAX_HEIGHT = 2304,
    PTV_IDLE_MS = 30000   /* a session nobody called for this long is closed */
};
#define PTV_MAX_FRAME (8u << 20)  /* a compressed frame */
#define PTV_ALL 0xffffffffu       /* drop: every frame of the session */

/*
 * A decoder. open: NULL refuses the stream. submit: 0 - ppc_host_video_done()
 * follows, once, from any thread, also from inside submit, with picture NULL
 * for a frame that failed; nonzero - the frame is refused. pixels: the
 * picture's 2vuy rows until release. close returns after the last done.
 */
typedef struct {
    void *(*open)(const uint8_t *avcc, uint32_t n, uint32_t width,
                  uint32_t height, void *owner);
    int (*submit)(void *decoder, uint32_t frame, const uint8_t *data,
                  uint32_t n);
    const uint8_t *(*pixels)(void *picture, uint32_t *stride);
    void (*release)(void *picture);
    void (*close)(void *decoder);
} PPCHostVideoBackend;

void ppc_host_video_done(void *owner, uint32_t frame, void *picture);
/* VideoToolbox (host-video-vt.c); NULL where there is none */
const PPCHostVideoBackend *ppc_host_video_vt(void);

int ppc_host_video_enabled(void);
int ppc_host_video_open(const uint8_t *avcc, uint32_t n, uint32_t width,
                        uint32_t height, uint32_t *session);
int ppc_host_video_decode(uint32_t session, uint32_t frame,
                          const uint8_t *data, uint32_t n);
/*
 * A ready picture goes to write (rows of 2 * width bytes, stride apart) and
 * leaves the queue when write answers PTA_OK or PTA_DENIED; any other answer
 * is returned and the picture stays.
 */
typedef int (*PPCHostVideoWrite)(void *context, const uint8_t *rows,
                                 uint32_t stride, uint32_t width,
                                 uint32_t height);
int ppc_host_video_fetch(uint32_t session, uint32_t frame,
                         PPCHostVideoWrite write, void *context);
int ppc_host_video_drop(uint32_t session, uint32_t frame);
int ppc_host_video_close(uint32_t session);

#endif
