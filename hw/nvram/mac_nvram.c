/*
 * PowerMac NVRAM emulation
 *
 * Copyright (c) 2005-2007 Fabrice Bellard
 * Copyright (c) 2007 Jocelyn Mayer
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
 * THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include "qemu/osdep.h"
#include "qapi/error.h"
#include "hw/nvram/chrp_nvram.h"
#include "hw/nvram/mac_nvram.h"
#include "hw/core/qdev-properties.h"
#include "hw/core/qdev-properties-system.h"
#include "system/block-backend.h"
#include "block/block_int.h"
#include "migration/vmstate.h"
#include "qemu/cutils.h"
#include "qemu/module.h"
#include "qemu/error-report.h"
#include "system/system.h"
#include "qobject/qdict.h"
#include "trace.h"
#include <zlib.h> /* for adler32 */

#define DEF_SYSTEM_SIZE 0xc10

/*
 * Flash NVRAM, Intel command set as used by Apple firmware and by the
 * Sharp/Micron parts Linux drives:
 *   erase: 20, d0 to the block, poll status bit 0x80, ff
 *   write: 40, data to the byte, poll status, ff
 * Erase granularity is 8 KB.
 */
#define NVRAM_FLASH_SECTOR   0x2000
#define NVRAM_FLASH_READY    0x80

enum {
    NVRAM_FLASH_CMD_NONE        = 0x00,
    NVRAM_FLASH_CMD_ERASE_SETUP = 0x20,
    NVRAM_FLASH_CMD_PROGRAM     = 0x40,
    NVRAM_FLASH_CMD_ERASE_CONF  = 0xd0,
    NVRAM_FLASH_CMD_READ_ARRAY  = 0xff,
};

static void macio_nvram_flush(MacIONVRAMState *s, hwaddr addr, int len)
{
    if (s->blk) {
        if (blk_pwrite(s->blk, addr, len, &s->data[addr], 0) < 0) {
            error_report("%s: write of NVRAM data to backing store failed",
                         blk_name(s->blk));
        }
    }
}

/* Returns true if the write was a command rather than plain data */
static bool macio_nvram_flash_write(MacIONVRAMState *s, hwaddr addr,
                                    uint8_t value)
{
    if (!s->flash) {
        return false;
    }

    switch (s->flash_cmd) {
    case NVRAM_FLASH_CMD_ERASE_SETUP:
        s->flash_cmd = NVRAM_FLASH_CMD_NONE;
        if (value == NVRAM_FLASH_CMD_ERASE_CONF) {
            hwaddr base = addr & ~(hwaddr)(NVRAM_FLASH_SECTOR - 1);

            memset(&s->data[base], 0xff, NVRAM_FLASH_SECTOR);
            macio_nvram_flush(s, base, NVRAM_FLASH_SECTOR);
            s->flash_status = NVRAM_FLASH_READY;
        }
        return true;

    case NVRAM_FLASH_CMD_PROGRAM:
        /* programming can only clear bits */
        s->flash_cmd = NVRAM_FLASH_CMD_NONE;
        s->data[addr] &= value;
        macio_nvram_flush(s, addr, 1);
        s->flash_status = NVRAM_FLASH_READY;
        return true;

    default:
        break;
    }

    switch (value) {
    case NVRAM_FLASH_CMD_ERASE_SETUP:
    case NVRAM_FLASH_CMD_PROGRAM:
        s->flash_cmd = value;
        s->flash_status = 0;
        break;
    case NVRAM_FLASH_CMD_READ_ARRAY:
        s->flash_cmd = NVRAM_FLASH_CMD_NONE;
        s->flash_status = 0;
        break;
    default:
        /* status and other commands leave the array untouched */
        break;
    }
    return true;
}

/* macio style NVRAM device */
static void macio_nvram_writeb(void *opaque, hwaddr addr,
                               uint64_t value, unsigned size)
{
    MacIONVRAMState *s = opaque;

    addr = (addr >> s->it_shift) & (s->size - 1);
    trace_macio_nvram_write(addr, value);
    if (macio_nvram_flash_write(s, addr, value)) {
        return;
    }
    s->data[addr] = value;
    if (s->blk) {
        if (blk_pwrite(s->blk, addr, 1, &s->data[addr], 0) < 0) {
            error_report("%s: write of NVRAM data to backing store failed",
                         blk_name(s->blk));
        }
    }
}

static uint64_t macio_nvram_readb(void *opaque, hwaddr addr,
                                  unsigned size)
{
    MacIONVRAMState *s = opaque;
    uint32_t value;

    addr = (addr >> s->it_shift) & (s->size - 1);
    value = s->data[addr];
    /* while a command is in flight the part answers with its status */
    if (s->flash && s->flash_status) {
        value = s->flash_status;
    }
    trace_macio_nvram_read(addr, value);

    return value;
}

static const MemoryRegionOps macio_nvram_ops = {
    .read = macio_nvram_readb,
    .write = macio_nvram_writeb,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
    .impl.min_access_size = 1,
    .impl.max_access_size = 1,
    .endianness = DEVICE_BIG_ENDIAN,
};

static const VMStateDescription vmstate_macio_nvram = {
    .name = "macio_nvram",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_VBUFFER_UINT32(data, MacIONVRAMState, 0, NULL, size),
        VMSTATE_END_OF_LIST()
    }
};


static void macio_nvram_reset(DeviceState *dev)
{
}

static void macio_nvram_realizefn(DeviceState *dev, Error **errp)
{
    SysBusDevice *d = SYS_BUS_DEVICE(dev);
    MacIONVRAMState *s = MACIO_NVRAM(dev);

    s->data = g_malloc0(s->size);

    if (s->blk) {
        int64_t len = blk_getlength(s->blk);
        if (len < 0) {
            error_setg_errno(errp, -len,
                             "could not get length of nvram backing image");
            return;
        } else if (len != s->size) {
            error_setg_errno(errp, -len,
                             "invalid size nvram backing image");
            return;
        }
        if (blk_set_perm(s->blk, BLK_PERM_CONSISTENT_READ | BLK_PERM_WRITE,
                         BLK_PERM_ALL, errp) < 0) {
            return;
        }
        if (blk_pread(s->blk, 0, s->size, s->data, 0) < 0) {
            error_setg(errp, "can't read-nvram contents");
            return;
        }
    }

    memory_region_init_io(&s->mem, OBJECT(s), &macio_nvram_ops, s,
                          "macio-nvram", s->size << s->it_shift);
    sysbus_init_mmio(d, &s->mem);
}

static void macio_nvram_unrealizefn(DeviceState *dev)
{
    MacIONVRAMState *s = MACIO_NVRAM(dev);

    g_free(s->data);
}

static const Property macio_nvram_properties[] = {
    DEFINE_PROP_UINT32("size", MacIONVRAMState, size, 0),
    DEFINE_PROP_UINT32("it_shift", MacIONVRAMState, it_shift, 0),
    DEFINE_PROP_BOOL("flash", MacIONVRAMState, flash, false),
    DEFINE_PROP_DRIVE("drive", MacIONVRAMState, blk),
};

static void macio_nvram_class_init(ObjectClass *oc, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(oc);

    dc->realize = macio_nvram_realizefn;
    dc->unrealize = macio_nvram_unrealizefn;
    device_class_set_legacy_reset(dc, macio_nvram_reset);
    dc->vmsd = &vmstate_macio_nvram;
    device_class_set_props(dc, macio_nvram_properties);
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo macio_nvram_type_info = {
    .name = TYPE_MACIO_NVRAM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(MacIONVRAMState),
    .class_init = macio_nvram_class_init,
};

static void macio_nvram_register_types(void)
{
    type_register_static(&macio_nvram_type_info);
}

/* Set up a system OpenBIOS NVRAM partition */
static void pmac_format_nvram_partition_of(uint8_t *data, int len)
{
    int sysp_end;

    /* OpenBIOS nvram variables partition */
    sysp_end = chrp_nvram_create_system_partition(data, DEF_SYSTEM_SIZE, len);

    /*
     * Free space partition.  It is made to reach the end of the bank so
     * that whoever walks these partitions stops here: on a NewWorld Mac
     * the bytes past it are read by somebody else (see
     * pmac_format_nvram_partition below).
     */
    chrp_nvram_create_free_partition(&data[sysp_end], len - sysp_end);
}

#define OSX_NVRAM_SIGNATURE     (0x5A)

/*
 * Mac OS X finds its Open Firmware variables by walking the bank for a
 * partition called "common" -- it matches on the name, not the signature.
 * Without one, IODTNVRAM comes up with no variables at all: the "options"
 * node exists but has no properties, /usr/sbin/nvram fails, and everything
 * that reads a variable through it fails with it.  bless --setBoot dies on
 * that error, and bless --setBoot is the last step of every Mac OS X
 * install, so the install ends in "could not make the computer start up
 * from the volume" over a system that is complete and correct.
 *
 * These are only the values the bank starts out with; the guest writes
 * whatever it likes over them, and nothing here reads them back.  Open
 * Firmware keeps its own variables in its own bank.
 */
static const char * const osx_of_variables[] = {
    "little-endian?=false",
    "real-mode?=false",
    "auto-boot?=true",
    "diag-switch?=false",
    "use-nvramrc?=false",
    "boot-command=mac-boot",
    "boot-args=",
    "boot-device=hd:,\\\\:tbxi",
    "boot-file=",
    "boot-screen=",
    "console-screen=",
    "diag-device=enet",
    "diag-file=",
    "input-device=keyboard",
    "output-device=screen",
};

#define OSX_COMMON_SIZE     0x800
#define OSX_XPRAM_SIZE      0x100

/* Set up the Mac OS X bank: "common", parameter RAM, and free space */
static void pmac_format_nvram_partition_osx(uint8_t *bank, int len)
{
    ChrpNvramPartHdr *part_header;
    unsigned char *data;
    unsigned int i;
    int at = 0, end, free_len;

    /* The variables partition, which is the one Mac OS X is looking for. */
    data = &bank[at];
    part_header = (ChrpNvramPartHdr *)data;
    part_header->signature = CHRP_NVPART_SYSTEM;
    pstrcpy(part_header->name, sizeof(part_header->name), "common");
    end = sizeof(*part_header);
    for (i = 0; i < ARRAY_SIZE(osx_of_variables); i++) {
        int l = strlen(osx_of_variables[i]) + 1;
        if (end + l + 1 > OSX_COMMON_SIZE) {
            break;
        }
        memcpy(&data[end], osx_of_variables[i], l);
        end += l;
    }
    data[end] = '\0';                          /* end of the variable list */
    chrp_nvram_finish_partition(part_header, OSX_COMMON_SIZE);
    at += OSX_COMMON_SIZE;

    /* Where a real Mac keeps its parameter RAM.  Empty is fine. */
    data = &bank[at];
    part_header = (ChrpNvramPartHdr *)data;
    part_header->signature = OSX_NVRAM_SIGNATURE;
    pstrcpy(part_header->name, sizeof(part_header->name), "APL,MacOS75");
    chrp_nvram_finish_partition(part_header, OSX_XPRAM_SIZE);
    at += OSX_XPRAM_SIZE;

    /* The rest is free, and carries this bank's generation and checksum. */
    free_len = len - at;
    data = &bank[at];
    part_header = (ChrpNvramPartHdr *)data;
    part_header->signature = OSX_NVRAM_SIGNATURE;
    pstrcpy(part_header->name, sizeof(part_header->name), "wwwwwwwwwwww");

    chrp_nvram_finish_partition(part_header, free_len);

    /* Generation */
    stl_be_p(&data[20], 2);

    /* Adler32 checksum */
    stl_be_p(&data[16], adler32(0, &data[20], free_len - 20));
}

/*
 * A G5's flash NVRAM, as its firmware, Mac OS X and Linux keep it: two
 * 8 KB banks, the live one being the valid bank with the higher
 * generation. Each starts with a header partition (0x5a "nvram": Adler-32
 * of the bank from byte 20, then the generation), followed by the Open
 * Firmware variables in "common" and free space. Bank A is written,
 * bank B left erased.
 */
void pmac_format_nvram_core99(MacIONVRAMState *nvr)
{
    uint8_t *bank = nvr->data;
    ChrpNvramPartHdr *hdr = (ChrpNvramPartHdr *)bank;
    ChrpNvramPartHdr *common;
    int end;

    memset(nvr->data, 0xff, nvr->size);

    memset(bank, 0, 32);
    hdr->signature = OSX_NVRAM_SIGNATURE;
    pstrcpy(hdr->name, sizeof(hdr->name), "nvram");
    chrp_nvram_finish_partition(hdr, 32);

    common = (ChrpNvramPartHdr *)&bank[32];
    end = chrp_nvram_create_system_partition(&bank[32], DEF_SYSTEM_SIZE,
                                             MACIO_NVRAM_SIZE - 32);
    pstrcpy(common->name, sizeof(common->name), "common");
    chrp_nvram_finish_partition(common, end);
    chrp_nvram_create_free_partition(&bank[32 + end],
                                     MACIO_NVRAM_SIZE - 32 - end);

    stl_be_p(&bank[20], 1);
    stl_be_p(&bank[16], adler32(1, &bank[20], MACIO_NVRAM_SIZE - 20));

    if (nvr->blk &&
        blk_pwrite(nvr->blk, 0, nvr->size, nvr->data, 0) < 0) {
        error_report("%s: write of default NVRAM failed", blk_name(nvr->blk));
    }
}

/* Length of the CHRP partition at p, 0 if its header is not valid */
static uint32_t chrp_partition_len(const uint8_t *p)
{
    ChrpNvramPartHdr hdr;
    uint32_t len;

    memcpy(&hdr, p, sizeof(hdr));
    len = be16_to_cpu(hdr.len) << 4;
    chrp_nvram_finish_partition(&hdr, len);
    return hdr.checksum == p[1] ? len : 0;
}

/* Generation of a valid Core99 bank, 0 if it is not one */
static uint32_t core99_bank_generation(const uint8_t *bank)
{
    if (bank[0] != OSX_NVRAM_SIGNATURE || chrp_partition_len(bank) == 0 ||
        (uint32_t)ldl_be_p(&bank[16]) !=
        adler32(1, &bank[20], MACIO_NVRAM_SIZE - 20)) {
        return 0;
    }
    return ldl_be_p(&bank[20]);
}

/*
 * True if the bank the firmware will pick (the valid one with the higher
 * generation, B on a tie) is a valid bank whose partitions tile it and
 * include the Open Firmware "common" partition.
 */
bool pmac_nvram_core99_valid(MacIONVRAMState *nvr)
{
    uint32_t gen_a, gen_b, off, len;
    const uint8_t *bank;
    bool common = false;

    if (nvr->size != MACIO_NVRAM_FLASH_SIZE) {
        return false;
    }
    gen_a = core99_bank_generation(nvr->data);
    gen_b = core99_bank_generation(nvr->data + MACIO_NVRAM_SIZE);
    if (MAX(gen_a, gen_b) == 0) {
        return false;
    }
    bank = nvr->data + (gen_a > gen_b ? 0 : MACIO_NVRAM_SIZE);
    for (off = 0; off < MACIO_NVRAM_SIZE; off += len) {
        len = chrp_partition_len(&bank[off]);
        if (len == 0 || len > MACIO_NVRAM_SIZE - off) {
            return false;
        }
        if (bank[off] == CHRP_NVPART_SYSTEM &&
            !strncmp((const char *)&bank[off + 4], "common", 12)) {
            common = true;
        }
    }
    return common;
}

/* True if the -prom-env list sets the variable of the "name=value" var */
static bool prom_env_sets(const char *var)
{
    const char *eq = strchr(var, '=');
    unsigned int i;

    for (i = 0; eq && i < nb_prom_envs; i++) {
        if (!strncmp(prom_envs[i], var, eq - var + 1)) {
            return true;
        }
    }
    return false;
}

#define PANIC_INFO_VAR "aapl,panic-info="

/*
 * Undo the IODTNVRAM escaping of a data value: 0xff, then a byte whose
 * low 7 bits count a run of 0x00 (bit 7 clear) or 0xff (bit 7 set).
 * Returns the length of the result, at most n.
 */
static size_t nvram_unescape_data(uint8_t *out, const uint8_t *in, size_t n)
{
    size_t i, o = 0;
    unsigned int run;

    for (i = 0; i < n; i++) {
        if (in[i] != 0xff) {
            out[o++] = in[i];
            continue;
        }
        if (++i == n) {
            break;
        }
        for (run = in[i] & 0x7f; run && o < n; run--) {
            out[o++] = (in[i] & 0x80) ? 0xff : 0x00;
        }
    }
    return o;
}

/*
 * Unpack text stored as 7-bit characters, 8 in 7 bytes, most significant
 * bit first. Returns a g_malloc'd string.
 */
static char *nvram_unpack7(const uint8_t *in, size_t n)
{
    size_t chars = n * 8 / 7, i;
    char *out = g_malloc(chars + 1);

    for (i = 0; i < chars; i++) {
        size_t bit = i * 7, b = bit >> 3, sh = bit & 7;
        unsigned int v = in[b] << 8 | (b + 1 < n ? in[b + 1] : 0);

        out[i] = (v >> (9 - sh)) & 0x7f;
    }
    out[chars] = 0;
    return out;
}

static bool nvram_text_ok(const char *t)
{
    size_t i, good = 0;

    for (i = 0; t[i]; i++) {
        good += (t[i] >= 0x20 && t[i] < 0x7f) || t[i] == '\n' ||
                t[i] == '\r' || t[i] == '\t';
    }
    return i >= 8 && good * 10 >= i * 9;
}

/*
 * The panic log of an aapl,panic-info value as text: unescaped, then
 * unpacked from the 7-bit stream after the best-fitting header length
 * if that reads as text, else a hex dump of the unescaped bytes.
 */
static char *nvram_panic_text(const uint8_t *val, size_t n)
{
    g_autofree uint8_t *raw = g_malloc(n + 1);
    size_t len = nvram_unescape_data(raw, val, n), hdr, i;
    GString *str;

    for (hdr = 0; hdr <= 16 && hdr < len; hdr += 4) {
        char *t = nvram_unpack7(raw + hdr, len - hdr);

        if (nvram_text_ok(t)) {
            return t;
        }
        g_free(t);
    }
    str = g_string_new(NULL);
    for (i = 0; i < len; i++) {
        g_string_append_printf(str, "%02x%c", raw[i],
                               (i & 15) == 15 || i + 1 == len ? '\n' : ' ');
    }
    return g_string_free(str, false);
}

/* Save the panic log in val next to the NVRAM image; its path, or NULL */
static char *nvram_save_panic(MacIONVRAMState *nvr, const uint8_t *val,
                              size_t n)
{
    g_autofree char *dir = NULL;
    g_autofree char *text = NULL;
    const char *name;
    char *path;

    if (!nvr->blk || !blk_bs(nvr->blk)) {
        return NULL;
    }
    name = blk_bs(nvr->blk)->filename;
    if (!name[0] || strstart(name, "json:", NULL)) {
        return NULL;
    }
    dir = g_path_get_dirname(name);
    path = g_build_filename(dir, "last-panic.txt", NULL);
    text = nvram_panic_text(val, n);
    if (!g_file_set_contents(path, text, -1, NULL)) {
        g_free(path);
        return NULL;
    }
    return path;
}

/*
 * Set the -prom-env variables in the "common" partition of the live bank
 * of a valid Core99 NVRAM, in place of any of the same name.
 */
void pmac_nvram_core99_set_prom_env(MacIONVRAMState *nvr)
{
    g_autofree uint8_t *buf = NULL;
    g_autofree char *panic_path = NULL;
    uint32_t gen_a, gen_b, off, len, size, pos, p, n;
    uint8_t *bank, *vars;
    unsigned int i;
    bool drop_panic = false;

    if (!nb_prom_envs || !pmac_nvram_core99_valid(nvr)) {
        return;
    }
    gen_a = core99_bank_generation(nvr->data);
    gen_b = core99_bank_generation(nvr->data + MACIO_NVRAM_SIZE);
    bank = nvr->data + (gen_a > gen_b ? 0 : MACIO_NVRAM_SIZE);
    for (off = 0; ; off += len) {
        len = chrp_partition_len(&bank[off]);
        if (bank[off] == CHRP_NVPART_SYSTEM &&
            !strncmp((const char *)&bank[off + 4], "common", 12)) {
            break;
        }
    }
    vars = &bank[off + sizeof(ChrpNvramPartHdr)];
    size = len - sizeof(ChrpNvramPartHdr);
    buf = g_malloc0(size);

retry:
    memset(buf, 0, size);
    pos = 0;
    for (p = 0; p < size && vars[p]; p += n + 1) {
        n = strnlen((const char *)&vars[p], size - p);
        if (n == size - p) {
            break;
        }
        if (prom_env_sets((const char *)&vars[p]) ||
            (drop_panic && strstart((const char *)&vars[p], PANIC_INFO_VAR,
                                    NULL))) {
            continue;
        }
        if (pos + n + 1 >= size) {
            goto full;
        }
        memcpy(&buf[pos], &vars[p], n + 1);
        pos += n + 1;
    }
    for (i = 0; i < nb_prom_envs; i++) {
        n = strlen(prom_envs[i]);
        if (pos + n + 1 >= size) {
            goto full;
        }
        memcpy(&buf[pos], prom_envs[i], n + 1);
        pos += n + 1;
    }

    memcpy(vars, buf, size);
    if (drop_panic) {
        if (panic_path) {
            warn_report("NVRAM was full: saved the last panic log to %s",
                        panic_path);
        } else {
            warn_report("NVRAM was full: dropped the last panic log");
        }
    }
    stl_be_p(&bank[16], adler32(1, &bank[20], MACIO_NVRAM_SIZE - 20));
    if (nvr->blk && blk_pwrite(nvr->blk, bank - nvr->data, MACIO_NVRAM_SIZE,
                               bank, 0) < 0) {
        error_report("%s: write of NVRAM failed", blk_name(nvr->blk));
    }
    return;

full:
    if (!drop_panic) {
        for (p = 0; p < size && vars[p]; p += n + 1) {
            n = strnlen((const char *)&vars[p], size - p);
            if (n == size - p) {
                break;
            }
            if (strstart((const char *)&vars[p], PANIC_INFO_VAR, NULL)) {
                char *path = nvram_save_panic(nvr,
                    &vars[p + strlen(PANIC_INFO_VAR)],
                    n - strlen(PANIC_INFO_VAR));

                if (path || !nvr->blk || !blk_bs(nvr->blk)) {
                    panic_path = path;
                    drop_panic = true;
                    goto retry;
                }
                break;
            }
        }
    }
    warn_report("NVRAM has no room for the -prom-env variables");
}

/*
 * Open, creating it erased if absent or empty, a default NVRAM backing
 * file. A file of any other size is left alone and NULL returned.
 */
BlockBackend *macio_nvram_default_blk(const char *filename, uint32_t size,
                                      uint8_t fill)
{
    BlockBackend *blk;
    Error *local_err = NULL;
    QDict *options;
    struct stat st;
    int fd;

    fd = qemu_open_old(filename, O_RDWR | O_CREAT, 0644);
    if (fd < 0) {
        warn_report("could not open NVRAM image '%s': %s",
                    filename, strerror(errno));
        return NULL;
    }
    if (fstat(fd, &st) < 0) {
        st.st_size = -1;
    }
    if (st.st_size == 0) {
        g_autofree uint8_t *blank = g_malloc(size);

        memset(blank, fill, size);
        if (write(fd, blank, size) != size) {
            st.st_size = -1;
        } else {
            st.st_size = size;
        }
    }
    close(fd);
    if (st.st_size != size) {
        warn_report("NVRAM image '%s' is not %u bytes, not using it",
                    filename, size);
        return NULL;
    }

    options = qdict_new();
    qdict_put_str(options, "driver", "raw");
    blk = blk_new_open(filename, NULL, options, BDRV_O_RDWR, &local_err);
    if (!blk) {
        warn_report_err(local_err);
        return NULL;
    }
    return blk;
}

/*
 * Set up NVRAM with an Open Firmware bank and a Mac OS X bank.
 *
 * The two readers do not agree about this chip, and both are hard to
 * argue with:
 *
 *   - OpenBIOS reads it the way a NewWorld Mac's device tree describes
 *     it, 8 KB of storage in 16 KB of address space, one byte every
 *     other address.  Its variables have to be there or it ignores them
 *     -- including the boot-command PowerEmu uses to set up the AGP
 *     bridge.  Measured: with the chip mapped one byte per address,
 *     auto-boot?=false is not obeyed.
 *
 *   - Mac OS X reads the second 8 KB of that address space byte by byte
 *     and takes it for a whole bank.  Measured: two sweeps, both one
 *     byte per address, 0x0000-0x3fff and then 0x2000-0x3fff.  Give it
 *     every other byte and it finds no partitions at all.
 *
 * So the chip is 16 KB of plain, byte-addressed storage, and Open
 * Firmware's bank is written into the first half twice over -- each byte
 * at both of the addresses OpenBIOS's stride would read it from -- while
 * Mac OS X's bank sits in the second half where Mac OS X looks for it.
 * Each reader then finds what it expects at the address it expects.
 *
 * The one place they overlap is Open Firmware's free space, which in its
 * view covers the bytes Mac OS X's bank occupies.  OpenBIOS does not
 * write there: it cannot grow a partition, which is why the system
 * partition is created with room to spare.
 */
void pmac_format_nvram_banks(MacIONVRAMState *nvr, int bank)
{
    g_autofree uint8_t *of = g_malloc0(bank);
    int i;

    /*
     * Open Firmware's partitions are laid out over the whole of its
     * storage, so that its free partition reaches the end and it never
     * looks at what is beyond -- but only the first half of them is
     * written out, because the second half of its storage is the other
     * bank, and it is only ever free space to Open Firmware.
     */
    pmac_format_nvram_partition_of(of, bank);
    for (i = 0; i < bank / 2; i++) {
        nvr->data[i * 2] = of[i];
        nvr->data[i * 2 + 1] = of[i];
    }

    pmac_format_nvram_partition_osx(&nvr->data[bank], bank);
}

/*
 * The original layout, byte for byte: Open Firmware's partitions in the
 * first half, one empty Mac OS X partition in the second. OldWorld Macs use
 * it, and so does mac99 unless osx-nvram is set, so existing VMs and their
 * saved states are unchanged.
 */
void pmac_format_nvram_partition(MacIONVRAMState *nvr, int len)
{
    ChrpNvramPartHdr *part_header;
    unsigned char *data = &nvr->data[len / 2];
    int half = len / 2;

    pmac_format_nvram_partition_of(nvr->data, half);

    part_header = (ChrpNvramPartHdr *)data;
    part_header->signature = OSX_NVRAM_SIGNATURE;
    pstrcpy(part_header->name, sizeof(part_header->name), "wwwwwwwwwwww");
    chrp_nvram_finish_partition(part_header, half);
    stl_be_p(&data[20], 2);                                 /* generation */
    stl_be_p(&data[16], adler32(0, &data[20], half - 20));  /* checksum */
}
type_init(macio_nvram_register_types)
