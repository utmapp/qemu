/*
 * Speed of the FP and AltiVec paths inside Mac OS X on PowerPC.  Prints, per
 * kernel, the best of three wall times with one and with two processes, and
 * a checksum of the results, which must not depend on the QEMU build.
 * Built by .github/workflows/ppc-bench.yml.
 */
#include <altivec.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <sys/time.h>
#include <sys/wait.h>
#include <unistd.h>

#define N 4096
static float x[N] __attribute__((aligned(16)));
static float y[N] __attribute__((aligned(16)));
static unsigned char big[2][1 << 20] __attribute__((aligned(16)));

static double now(void)
{
    struct timeval t;

    gettimeofday(&t, 0);
    return t.tv_sec + t.tv_usec * 1e-6;
}

static void init(void)
{
    int i;

    for (i = 0; i < N; i++) {
        x[i] = 1.0f + (i % 97) * 0.03125f;
        y[i] = 0.5f + (i % 31) * 0.0625f;
    }
    for (i = 0; i < (int)sizeof(big[0]); i++) {
        big[0][i] = i * 7;
    }
}

/* y = y * 0.5 + x: load, load, vmaddfp, store */
static void k_vsaxpy(void)
{
    vector float h = { 0.5f, 0.5f, 0.5f, 0.5f };
    int r, i;

    for (r = 0; r < 12000; r++) {
        for (i = 0; i < N * 4; i += 16) {
            vec_st(vec_madd(vec_ld(i, y), h, vec_ld(i, x)), i, y);
        }
    }
}

/* the usual mix of image code: convert, scale, clamp, convert back */
static void k_vpixel(void)
{
    vector float lo = { 0, 0, 0, 0 }, hi = { 255, 255, 255, 255 };
    vector float g = { 1.1f, 0.9f, 1.05f, 1.0f }, o = { 3, 3, 3, 3 };
    vector unsigned char z = vec_splat_u8(0);
    int r, i;

    for (r = 0; r < 300; r++) {
        for (i = 0; i < 1 << 18; i += 16) {
            vector unsigned char p = vec_ld(i, big[0]);
            vector unsigned short a = (vector unsigned short)vec_mergeh(z, p);
            vector unsigned int b = (vector unsigned int)
                vec_mergeh((vector unsigned short)z, a);
            vector float f = vec_madd(vec_ctf(b, 0), g, o);

            f = vec_min(vec_max(f, lo), hi);
            b = vec_ctu(f, 0);
            a = vec_pack(b, b);
            vec_st(vec_pack(a, a), i, big[1]);
        }
    }
}

/* scalar single precision through memory: lfs, fmadds, stfs */
static void k_saxpy(void)
{
    volatile float hv = 0.5f;
    float h = hv;
    int r, i;

    for (r = 0; r < 6000; r++) {
        for (i = 0; i < N; i++) {
            y[i] = y[i] * h + x[i];
        }
        asm volatile("" : : : "memory");
    }
}

static void k_double(void)
{
    double a = 0.5, b = 0.25, c = 1.0;
    int i;

    for (i = 0; i < 30000000; i++) {
        a = a * 0.75 + b;
        b = b * 0.5 + c * 0.125;
        c = (a + b) * 0.25;
    }
    y[0] = a + b + c;
}

static void k_memcpy(void)
{
    int r;

    for (r = 0; r < 4000; r++) {
        memcpy(big[1], big[0] + (r & 1) * 16, sizeof(big[0]) - 16);
        asm volatile("" : : : "memory");
    }
}

static void k_int(void)
{
    uint32_t a = 1, b = 7;
    int i;

    for (i = 0; i < 100000000; i++) {
        a = (a << 5 | a >> 27) ^ b;
        b += a;
    }
    y[0] = a & 0xffff;
}

static const struct {
    const char *name;
    void (*fn)(void);
} k[] = {
    { "altivec madd", k_vsaxpy }, { "altivec pixel", k_vpixel },
    { "float saxpy", k_saxpy }, { "double", k_double },
    { "memcpy", k_memcpy }, { "integer", k_int },
};

static uint32_t sum(void)
{
    const unsigned char *p = (const unsigned char *)y;
    uint32_t s = 0;
    unsigned i;

    for (i = 0; i < sizeof(y); i++) {
        s = s * 31 + p[i];
    }
    for (i = 0; i < sizeof(big[1]); i += 5) {
        s = s * 31 + big[1][i];
    }
    return s;
}

int main(void)
{
    unsigned i, r;

    for (i = 0; i < sizeof(k) / sizeof(k[0]); i++) {
        double one = 1e9, two = 1e9, t;
        uint32_t s = 0;

        for (r = 0; r < 3; r++) {
            init();
            t = now();
            k[i].fn();
            t = now() - t;
            one = t < one ? t : one;
            s = sum();
        }
        for (r = 0; r < 2; r++) {
            int p;

            t = now();
            for (p = 0; p < 2; p++) {
                if (fork() == 0) {
                    k[i].fn();
                    _exit(0);
                }
            }
            while (wait(0) > 0) {
            }
            t = now() - t;
            two = t < two ? t : two;
        }
        printf("%-14s 1x %6.3f s   2x %6.3f s   sum %08x\n",
               k[i].name, one, two, s);
        fflush(stdout);
    }
    return 0;
}
