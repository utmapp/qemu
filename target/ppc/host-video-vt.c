/*
 * VideoToolbox decoder behind host-video.h: one VTDecompressionSession for a
 * stream, made from the stream's avcC as it is. Frames go in as the file has
 * them (NAL units with lengths) and come out as 2vuy pictures, one for each
 * frame, in decoding order: showing them in the right order is the guest
 * QuickTime's work.
 *
 * Derived from Ptolemy (https://github.com/dadanobel/ptolemy,
 * GPL-2.0-or-later): src/video_macos.c. Only the names and the logging differ.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#include "qemu/osdep.h"
#include "qemu/error-report.h"
#include "host-video.h"

#include <VideoToolbox/VideoToolbox.h>

typedef struct {
    VTDecompressionSessionRef session;
    CMVideoFormatDescriptionRef format;
    void *owner;
    uint32_t width, height;
} Decoder;

/* VideoToolbox's thread, or the submitting one. The picture is handed over
 * locked for reading. */
static void output(void *o, void *frame, OSStatus status,
                   VTDecodeInfoFlags flags, CVImageBufferRef image,
                   CMTime time, CMTime duration)
{
    Decoder *d = o;

    if (status || !image || (flags & kVTDecodeInfo_FrameDropped) ||
        CVPixelBufferGetPixelFormatType(image) !=
            kCVPixelFormatType_422YpCbCr8 ||
        CVPixelBufferGetWidth(image) < d->width ||
        CVPixelBufferGetHeight(image) < d->height ||
        CVPixelBufferLockBaseAddress(image, kCVPixelBufferLock_ReadOnly)) {
        image = NULL;
    } else {
        CFRetain(image);
    }
    ppc_host_video_done(d->owner, (uint32_t)(uintptr_t)frame, image);
}

static CFDictionaryRef dictionary(const void *key, const void *value)
{
    return CFDictionaryCreate(NULL, &key, &value, 1,
                              &kCFTypeDictionaryKeyCallBacks,
                              &kCFTypeDictionaryValueCallBacks);
}

/* The session for a stream from its avcC, asking for 2vuy pictures. NULL:
 * VideoToolbox refused it, and the guest's own decoder plays the film. */
static void *vt_open(const uint8_t *avcc, uint32_t n, uint32_t width,
                     uint32_t height, void *owner)
{
    Decoder *d = g_new0(Decoder, 1);
    SInt32 fourcc = kCVPixelFormatType_422YpCbCr8;
    CFDataRef data = CFDataCreate(NULL, avcc, (CFIndex)n);
    CFNumberRef number = CFNumberCreate(NULL, kCFNumberSInt32Type, &fourcc);
    CFDictionaryRef atoms = dictionary(CFSTR("avcC"), data);
    /*
     * Beside the avcC, what AVFoundation reads from such a file and the
     * guest's description does not carry: H.264's chroma sites
     * (chroma_sample_loc_type 0: left) and video range. Without them
     * VideoToolbox drew 2vuy with other chroma than the system's (Ptolemy:
     * luma equal, chroma up to 18 off in 5 % of the pixels).
     */
    const void *keys[] = {
        kCMFormatDescriptionExtension_SampleDescriptionExtensionAtoms,
        kCMFormatDescriptionExtension_ChromaLocationTopField,
        kCMFormatDescriptionExtension_ChromaLocationBottomField,
        kCMFormatDescriptionExtension_FullRangeVideo,
    };
    const void *values[] = {
        atoms, kCMFormatDescriptionChromaLocation_Left,
        kCMFormatDescriptionChromaLocation_Left, kCFBooleanFalse,
    };
    CFDictionaryRef extensions =
        CFDictionaryCreate(NULL, keys, values, 4,
                           &kCFTypeDictionaryKeyCallBacks,
                           &kCFTypeDictionaryValueCallBacks);
    CFDictionaryRef pixels = dictionary(kCVPixelBufferPixelFormatTypeKey,
                                        number);
    VTDecompressionOutputCallbackRecord record = { output, d };
    CFBooleanRef hardware = NULL;
    OSStatus s;

    d->owner = owner;
    d->width = width;
    d->height = height;
    s = CMVideoFormatDescriptionCreate(NULL, kCMVideoCodecType_H264,
                                       (int32_t)width, (int32_t)height,
                                       extensions, &d->format);
    if (!s) {
        s = VTDecompressionSessionCreate(NULL, d->format, NULL, pixels,
                                         &record, &d->session);
    }
    CFRelease(pixels);
    CFRelease(extensions);
    CFRelease(atoms);
    CFRelease(number);
    CFRelease(data);
    if (s) {
        warn_report("host-video: VideoToolbox refused a %ux%u H.264 stream "
                    "(%d); the guest's own decoder plays it",
                    width, height, (int)s);
        if (d->format) {
            CFRelease(d->format);
        }
        g_free(d);
        return NULL;
    }
    (void)VTSessionCopyProperty(
        d->session,
        kVTDecompressionPropertyKey_UsingHardwareAcceleratedVideoDecoder,
        NULL, &hardware);
    info_report("host-video: %ux%u H.264, %s decoder", width, height,
                hardware == kCFBooleanTrue ? "hardware" :
                hardware ? "software" : "unknown");
    if (hardware) {
        CFRelease(hardware);
    }
    return d;
}

/* One frame (NAL units with their lengths, as in the file) to VideoToolbox,
 * decoded asynchronously; output() reports it. Nonzero: refused. */
static int vt_submit(void *o, uint32_t frame, const uint8_t *bytes,
                     uint32_t n)
{
    Decoder *d = o;
    CMBlockBufferRef block = NULL;
    CMSampleBufferRef sample = NULL;
    size_t size = n;
    OSStatus s;

    s = CMBlockBufferCreateWithMemoryBlock(NULL, NULL, n, NULL, NULL, 0, n,
                                           kCMBlockBufferAssureMemoryNowFlag,
                                           &block);
    if (!s) {
        s = CMBlockBufferReplaceDataBytes(bytes, block, 0, n);
    }
    if (!s) {
        s = CMSampleBufferCreateReady(NULL, block, d->format, 1, 0, NULL, 1,
                                      &size, &sample);
    }
    /* An error here: whether output() ran for this frame or not,
     * host-video.c frees its place. */
    if (!s) {
        s = VTDecompressionSessionDecodeFrame(
            d->session, sample, kVTDecodeFrame_EnableAsynchronousDecompression,
            (void *)(uintptr_t)frame, NULL);
    }
    if (sample) {
        CFRelease(sample);
    }
    if (block) {
        CFRelease(block);
    }
    return s != 0;
}

static const uint8_t *vt_pixels(void *picture, uint32_t *stride)
{
    *stride = (uint32_t)CVPixelBufferGetBytesPerRow(picture);
    return CVPixelBufferGetBaseAddress(picture);
}

static void vt_release(void *picture)
{
    CVPixelBufferUnlockBaseAddress(picture, kCVPixelBufferLock_ReadOnly);
    CFRelease(picture);
}

/* Waits for the frames in flight, then ends the session. */
static void vt_close(void *o)
{
    Decoder *d = o;

    (void)VTDecompressionSessionWaitForAsynchronousFrames(d->session);
    VTDecompressionSessionInvalidate(d->session);
    CFRelease(d->session);
    CFRelease(d->format);
    g_free(d);
}

const PPCHostVideoBackend *ppc_host_video_vt(void)
{
    static const PPCHostVideoBackend b = {
        vt_open, vt_submit, vt_pixels, vt_release, vt_close
    };
    return &b;
}
