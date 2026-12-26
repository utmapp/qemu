/*
 * QEMU Uninorth PCI host (for all Mac99 and newer machines)
 *
 * Copyright (c) 2006 Fabrice Bellard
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
#include "hw/core/irq.h"
#include "hw/core/qdev-properties.h"
#include "qemu/module.h"
#include "qemu/units.h"
#include "hw/pci/pci_device.h"
#include "hw/pci/pci_host.h"
#include "hw/pci-host/uninorth.h"
#include "qemu/range.h"
#include "system/address-spaces.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "migration/vmstate.h"
#include "trace.h"

/*
 * UniNorth AGP GART table base.
 *
 * Mac OS X's AGP driver programs the physical address of the GART page
 * table into the AGP bridge's PCI config space at UNI_N_CFG_GART_BASE.
 * The ppc-mac-gpu device needs it to translate AGP aperture addresses,
 * because the bridge's GART is often programmed to a different table than
 * the GPU's own AIC_PT_BASE.
 */
#define UNI_N_CFG_GART_BASE 0x8c

/*
 * Real Uni-North AGP bridge layout (see Linux drivers/char/agp/uninorth-agp.c):
 * the AGP capability sits at 0x80 and fills 0x80-0x8b, and the GART
 * registers follow immediately after it.
 */
#define UNI_N_AGP_CAP_OFFSET   0x80
#define UNI_N_CFG_AGP_BASE     0x90
#define UNI_N_CFG_GART_CTRL    0x94
#define UNI_N_CFG_INTERNAL_STATUS 0x98

/*
 * Advertise an AGP capability on a host bridge and make its GART registers
 * writable.  Apple's AppleMacRiscAGP::configure() looks for capability 2 on
 * the host bridge itself and refuses the whole bus without it; only then
 * will it create IOAGPDevice nubs for AGP-capable cards behind it.
 *
 * QEMU drops config writes outside the write mask, so the command and GART
 * registers must be marked writable or the guest's programming is lost.
 */
static void unin_add_agp_capability(PCIDevice *d, Error **errp)
{
    int cap = pci_add_capability(d, PCI_CAP_ID_AGP, UNI_N_AGP_CAP_OFFSET,
                                 12, errp);
    if (cap < 0) {
        return;
    }
    d->config[cap + 2] = 0x20;                      /* AGP revision 2.0 */
    /* Status: RQ depth 0x1f, sideband addressing, 4x/2x/1x rates. */
    pci_set_long(d->config + cap + 4, 0x1f000207);
    pci_set_long(d->wmask + cap + 8, 0xffffffff);   /* AGP command */
    pci_set_long(d->wmask + UNI_N_CFG_GART_BASE, 0xffffffff);
    pci_set_long(d->wmask + UNI_N_CFG_AGP_BASE, 0xffffffff);
    pci_set_long(d->wmask + UNI_N_CFG_GART_CTRL, 0xffffffff);

    /*
     * Internal status, bit 0: AGP state machine idle/ready.  After enabling
     * AGP, AppleMacRiscAGP::setAGPEnable() spins on this bit with no
     * timeout; left at 0 it hangs the boot in a tight config-read loop.
     * An emulated link is always ready, so report it permanently set.
     */
    pci_set_long(d->config + UNI_N_CFG_INTERNAL_STATUS, 0x00000001);
}

static hwaddr unin_agp_gart_base;
static uint32_t unin_agp_gart_gen;     /* bumped on any GART register write */
static bool unin_agp_gart_u3;          /* the table is the U3's (G5) format */

/*
 * Whether the published GART table is the U3's: big-endian entries, bit 31
 * valid, the page number below.  UniNorth's (G4) are little-endian, the
 * page address in bits 31:12.
 */
bool uninorth_agp_gart_is_u3(void)
{
    return unin_agp_gart_u3;
}

uint32_t uninorth_get_agp_gart_gen(void)
{
    return qatomic_read(&unin_agp_gart_gen);
}

hwaddr uninorth_get_agp_gart_base(void)
{
    return unin_agp_gart_base;
}

/*
 * U3 AGP GART, in the AGP host's config space. GART_BASE holds the
 * table's physical address with the aperture size in 4 MB units in its
 * low bits; AGP_BASE holds the aperture's 256 MB index on the bus in
 * its top nibble and bits 35:32 of the table address in its low bits.
 * Entries are big-endian: bit 31 valid, the page number below.
 * It translates AGP transactions only; PCI transactions from an AGP
 * master, and AGP ones outside a live aperture, go to the DART.
 */
#define TYPE_U3_AGP_IOMMU_MEMORY_REGION "u3-agp-iommu-memory-region"

#define U3_AGP_CAP              0x80
#define U3_CFG_GART_BASE        0x8c
#define U3_CFG_AGP_BASE         0x90
#define U3_CFG_GART_CTRL        0x94
#define U3_CFG_INTERNAL_STATUS  0x98
#define U3_CFG_DUMMY_PAGE       0xa4

#define U3_GART_CTRL_INV        0x00000001
#define U3_GART_CTRL_EN         0x00000100
#define U3_GART_CTRL_2XRESET    0x00010000

#define U3_INTERNAL_STATUS_IDLE 0x00000001

#define U3_GART_ENTRY_VALID     0x80000000
#define U3_GART_PAGE_SHIFT      12
#define U3_GART_PAGE_MASK       ((1ULL << U3_GART_PAGE_SHIFT) - 1)
#define U3_GART_BYTES_PER_UNIT  (4 * MiB)

static IOMMUTLBEntry u3_agp_translate(IOMMUMemoryRegion *iommu, hwaddr addr,
                                      IOMMUAccessFlags flag, int iommu_idx)
{
    UNINHostState *s = container_of(iommu, UNINHostState, agp_iommu);
    uint64_t size = (uint64_t)(s->gart_base & U3_GART_PAGE_MASK) *
                    U3_GART_BYTES_PER_UNIT;
    uint64_t base = s->agp_base & 0xf0000000;
    uint64_t table, page;
    uint32_t entry;
    IOMMUTLBEntry ret = {
        .target_as = s->agp_dma_down ? s->agp_dma_down : &address_space_memory,
        .iova = addr & ~U3_GART_PAGE_MASK,
        .translated_addr = addr & ~U3_GART_PAGE_MASK,
        .addr_mask = U3_GART_PAGE_MASK,
        .perm = IOMMU_RW,
    };

    if (!(s->gart_ctrl & U3_GART_CTRL_EN) || addr < base ||
        addr - base >= size) {
        return ret;
    }

    table = (s->gart_base & ~U3_GART_PAGE_MASK) |
            ((uint64_t)(s->agp_base & 0xf) << 32);
    page = (addr - base) >> U3_GART_PAGE_SHIFT;
    entry = ldl_be_phys(&address_space_memory, table + page * 4);
    trace_u3_agp_gart_translate(addr, entry);
    ret.target_as = &address_space_memory;
    if (entry & U3_GART_ENTRY_VALID) {
        ret.translated_addr = (uint64_t)(entry & ~U3_GART_ENTRY_VALID)
                              << U3_GART_PAGE_SHIFT;
    } else if (s->gart_dummy) {
        ret.translated_addr = (uint64_t)s->gart_dummy << U3_GART_PAGE_SHIFT;
    } else {
        ret.perm = IOMMU_NONE;
    }
    return ret;
}

static AddressSpace *unin_agp_pci_dma_as;   /* the U3's DART; NULL on the G4 */

void u3_agp_set_dma_as(UNINHostState *s, AddressSpace *as)
{
    s->agp_dma_down = as;
    unin_agp_pci_dma_as = as;
}

/*
 * Where a PCI (not AGP) transaction of the AGP card at @bus ends up in
 * system memory: the same address on UniNorth, through the DART on the U3.
 * The card's own address space will not do on the U3: the GART aperture,
 * which only AGP transactions see, usually sits at bus address 0 there.
 */
bool uninorth_agp_pci_dma_translate(hwaddr bus, hwaddr *phys)
{
    IOMMUTLBEntry e;

    if (!unin_agp_pci_dma_as) {
        *phys = bus;
        return true;
    }

    RCU_READ_LOCK_GUARD();
    e = address_space_get_iotlb_entry(unin_agp_pci_dma_as, bus, false,
                                      MEMTXATTRS_UNSPECIFIED);
    if (e.perm == IOMMU_NONE) {
        return false;
    }
    *phys = e.translated_addr | (bus & e.addr_mask);
    return true;
}

static int pci_unin_map_irq(PCIDevice *pci_dev, int irq_num)
{
    return (irq_num + (pci_dev->devfn >> 3)) & 3;
}

/* The U3 AGP slot, device 0x10, has an interrupt line of its own */
static int pci_u3_agp_map_irq(PCIDevice *pci_dev, int irq_num)
{
    if (PCI_SLOT(pci_dev->devfn) == U3_AGP_SLOT) {
        return U3_AGP_SLOT_IRQ_LINE;
    }
    return pci_unin_map_irq(pci_dev, irq_num);
}

static void pci_unin_set_irq(void *opaque, int irq_num, int level)
{
    UNINHostState *s = opaque;

    trace_unin_set_irq(irq_num, level);
    qemu_set_irq(s->irqs[irq_num], level);
}

static uint32_t unin_get_config_reg(uint32_t reg, uint32_t addr)
{
    uint32_t retval;

    if (reg & (1u << 31)) {
        /* XXX OpenBIOS compatibility hack */
        retval = reg | (addr & 3);
    } else if (reg & 1) {
        /* CFA1 style */
        retval = (reg & ~7u) | (addr & 7);
    } else {
        uint32_t slot, func;

        /* Grab CFA0 style values */
        slot = ctz32(reg & 0xfffff800);
        if (slot == 32) {
            slot = -1; /* XXX: should this be 0? */
        }
        func = PCI_FUNC(reg >> 8);

        /* ... and then convert them to x86 format */
        /* config pointer */
        retval = (reg & (0xff - 7)) | (addr & 7);
        /* slot, fn */
        retval |= PCI_DEVFN(slot, func) << 8;
    }

    trace_unin_get_config_reg(reg, addr, retval);

    return retval;
}

static void unin_data_write(void *opaque, hwaddr addr,
                            uint64_t val, unsigned len)
{
    UNINHostState *s = opaque;
    PCIHostState *phb = PCI_HOST_BRIDGE(s);
    trace_unin_data_write(addr, len, val);
    pci_data_write(phb->bus,
                   unin_get_config_reg(phb->config_reg, addr),
                   val, len);
}

static uint64_t unin_data_read(void *opaque, hwaddr addr,
                               unsigned len)
{
    UNINHostState *s = opaque;
    PCIHostState *phb = PCI_HOST_BRIDGE(s);
    uint32_t val;

    val = pci_data_read(phb->bus,
                        unin_get_config_reg(phb->config_reg, addr),
                        len);
    trace_unin_data_read(addr, len, val);
    return val;
}

static const MemoryRegionOps unin_data_ops = {
    .read = unin_data_read,
    .write = unin_data_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
};

static char *pci_unin_main_ofw_unit_address(const SysBusDevice *dev)
{
    UNINHostState *s = UNI_NORTH_PCI_HOST_BRIDGE(dev);

    return g_strdup_printf("%x", s->ofw_addr);
}

static void pci_unin_main_realize(DeviceState *dev, Error **errp)
{
    UNINHostState *s = UNI_NORTH_PCI_HOST_BRIDGE(dev);
    PCIHostState *h = PCI_HOST_BRIDGE(dev);

    h->bus = pci_register_root_bus(dev, NULL,
                                   pci_unin_set_irq, pci_unin_map_irq,
                                   s,
                                   &s->pci_mmio,
                                   &s->pci_io,
                                   PCI_DEVFN(11, 0), 4, TYPE_PCI_BUS);

    pci_create_simple(h->bus, PCI_DEVFN(11, 0), "uni-north-pci");

    /*
     * DEC 21154 bridge was unused for many years, this comment is
     * a placeholder for whoever wishes to resurrect it
     */
}

static void pci_unin_main_init(Object *obj)
{
    UNINHostState *s = UNI_NORTH_PCI_HOST_BRIDGE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    PCIHostState *h = PCI_HOST_BRIDGE(obj);

    /* Use values found on a real PowerMac */
    /* Uninorth main bus */
    memory_region_init_io(&h->conf_mem, OBJECT(h), &pci_host_conf_le_ops,
                          obj, "unin-pci-conf-idx", 0x1000);
    memory_region_init_io(&h->data_mem, OBJECT(h), &unin_data_ops, obj,
                          "unin-pci-conf-data", 0x1000);

    memory_region_init(&s->pci_mmio, OBJECT(s), "unin-pci-mmio",
                       0x100000000ULL);
    memory_region_init_io(&s->pci_io, OBJECT(s), &unassigned_io_ops, obj,
                          "unin-pci-isa-mmio", 0x00800000);

    memory_region_init_alias(&s->pci_hole, OBJECT(s),
                             "unin-pci-hole", &s->pci_mmio,
                             0x80000000ULL, 0x10000000ULL);

    sysbus_init_mmio(sbd, &h->conf_mem);
    sysbus_init_mmio(sbd, &h->data_mem);
    sysbus_init_mmio(sbd, &s->pci_hole);
    sysbus_init_mmio(sbd, &s->pci_io);

    qdev_init_gpio_out(DEVICE(obj), s->irqs, ARRAY_SIZE(s->irqs));
}

static void pci_u3_agp_realize(DeviceState *dev, Error **errp)
{
    UNINHostState *s = U3_AGP_HOST_BRIDGE(dev);
    PCIHostState *h = PCI_HOST_BRIDGE(dev);

    h->bus = pci_register_root_bus(dev, NULL,
                                   pci_unin_set_irq, pci_u3_agp_map_irq,
                                   s,
                                   &s->pci_mmio,
                                   &s->pci_io,
                                   PCI_DEVFN(11, 0), U3_AGP_NUM_IRQS,
                                   TYPE_PCI_BUS);

    /* AGP transactions; a card finds this as its host's "agp-gart" */
    memory_region_init_iommu(&s->agp_iommu, sizeof(s->agp_iommu),
                             TYPE_U3_AGP_IOMMU_MEMORY_REGION, OBJECT(s),
                             "agp-gart", UINT64_MAX);

    pci_create_simple(h->bus, PCI_DEVFN(11, 0), "u3-agp");
}

static void pci_u3_agp_init(Object *obj)
{
    UNINHostState *s = U3_AGP_HOST_BRIDGE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    PCIHostState *h = PCI_HOST_BRIDGE(obj);

    /* Uninorth U3 AGP bus */
    memory_region_init_io(&h->conf_mem, OBJECT(h), &pci_host_conf_le_ops,
                          obj, "unin-pci-conf-idx", 0x1000);
    memory_region_init_io(&h->data_mem, OBJECT(h), &unin_data_ops, obj,
                          "unin-pci-conf-data", 0x1000);

    memory_region_init(&s->pci_mmio, OBJECT(s), "unin-pci-mmio",
                       0x100000000ULL);
    memory_region_init_io(&s->pci_io, OBJECT(s), &unassigned_io_ops, obj,
                          "unin-pci-isa-mmio", 0x00800000);

    memory_region_init_alias(&s->pci_hole, OBJECT(s),
                             "unin-pci-hole", &s->pci_mmio,
                             0x90000000ULL, 0x10000000ULL);
    memory_region_init_alias(&s->pci_hole2, OBJECT(s),
                             "unin-pci-hole2", &s->pci_mmio,
                             0xf1000000ULL, 0x01000000ULL);

    sysbus_init_mmio(sbd, &h->conf_mem);
    sysbus_init_mmio(sbd, &h->data_mem);
    sysbus_init_mmio(sbd, &s->pci_hole);
    sysbus_init_mmio(sbd, &s->pci_io);
    sysbus_init_mmio(sbd, &s->pci_hole2);

    qdev_init_gpio_out(DEVICE(obj), s->irqs, ARRAY_SIZE(s->irqs));
}

/*
 * HyperTransport configuration window: type 0 cycles at devfn << 8 | reg,
 * type 1 cycles at 0x01000000 + (bus << 16 | devfn << 8 | reg).
 */
static uint32_t u3_ht_cfg_addr(hwaddr addr)
{
    if (addr & 0x01000000) {
        return addr & 0x00ffffff;
    }
    return addr & 0xffff;
}

static uint64_t u3_ht_cfg_read(void *opaque, hwaddr addr, unsigned len)
{
    PCIHostState *h = opaque;

    return pci_data_read(h->bus, u3_ht_cfg_addr(addr), len);
}

static void u3_ht_cfg_write(void *opaque, hwaddr addr, uint64_t val,
                            unsigned len)
{
    PCIHostState *h = opaque;

    pci_data_write(h->bus, u3_ht_cfg_addr(addr), val, len);
}

static const MemoryRegionOps u3_ht_cfg_ops = {
    .read = u3_ht_cfg_read,
    .write = u3_ht_cfg_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/* The host's own configuration space, one register every four bytes */
static uint64_t u3_ht_self_read(void *opaque, hwaddr addr, unsigned len)
{
    PCIDevice *d = opaque;

    return pci_host_config_read_common(d, addr >> 2, PCI_CONFIG_SPACE_SIZE,
                                       len);
}

static void u3_ht_self_write(void *opaque, hwaddr addr, uint64_t val,
                             unsigned len)
{
    PCIDevice *d = opaque;

    pci_host_config_write_common(d, addr >> 2, PCI_CONFIG_SPACE_SIZE,
                                 val, len);
}

static const MemoryRegionOps u3_ht_self_ops = {
    .read = u3_ht_self_read,
    .write = u3_ht_self_write,
    .endianness = DEVICE_BIG_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 4 },
};

/*
 * HyperTransport interrupts reach the MPIC input named by the device's
 * bridge; a root bus interrupt number is an MPIC input.
 */
static int u3_ht_map_irq(PCIDevice *pci_dev, int irq_num)
{
    return irq_num;
}

static void u3_ht_set_irq(void *opaque, int irq_num, int level)
{
    U3HTHostState *s = opaque;

    qemu_set_irq(s->irqs[irq_num], level);
}

/* MPIC inputs of the slots behind each HT bridge */
static const struct {
    int ht_slot;
    int slot;
    int irq;
} u3_ht_pci_irqs[] = {
    { 1, 2, 0x34 }, { 1, 3, 0x35 },         /* PCI-X SLOT-2, SLOT-3 */
    { 2, 4, 0x36 },                         /* PCI-X SLOT-4 */
    { 3, 8, 0x1b }, { 3, 9, 0x1c },         /* USB0, USB1 */
    { 4, 11, 0x3f },                        /* USB2 */
    { 5, 13, 0x27 }, { 5, 14, 0x28 },       /* ATA-100, FireWire */
    { 6, 15, 0x29 },                        /* GMAC */
    { 7, 12, 0x00 },                        /* SATA */
};

static int u3_ht_pci_map_irq(PCIDevice *pci_dev, int irq_num)
{
    PCIDevice *br = pci_bridge_get_device(pci_get_bus(pci_dev));
    int ht_slot = PCI_SLOT(br->devfn);
    int slot = PCI_SLOT(pci_dev->devfn);
    int i;

    for (i = 0; i < ARRAY_SIZE(u3_ht_pci_irqs); i++) {
        if (u3_ht_pci_irqs[i].ht_slot == ht_slot &&
            u3_ht_pci_irqs[i].slot == slot) {
            return u3_ht_pci_irqs[i].irq;
        }
    }
    qemu_log_mask(LOG_GUEST_ERROR, "U3 HT: no interrupt for %d:%d\n",
                  ht_slot, slot);
    return 0;
}

static PCIBridge *u3_ht_add_bridge(PCIBus *bus, int ht_slot, uint16_t vendor,
                                   uint16_t device, uint8_t revision,
                                   const char *name)
{
    PCIDevice *d = pci_new(PCI_DEVFN(ht_slot, 0), TYPE_U3_HT_PCI_BRIDGE);
    PCIBridge *br = PCI_BRIDGE(d);

    qdev_prop_set_uint16(DEVICE(d), "vendor-id", vendor);
    qdev_prop_set_uint16(DEVICE(d), "device-id", device);
    qdev_prop_set_uint8(DEVICE(d), "revision", revision);
    pci_bridge_map_irq(br, name, u3_ht_pci_map_irq);
    pci_realize_and_unref(d, bus, &error_fatal);
    return br;
}

/* Memory decoded to HyperTransport, as in the host's decode register */
static const struct {
    hwaddr base;
    hwaddr size;
} u3_ht_mem_windows[3] = {
    { 0x80000000, 0x10000000 },
    { 0xa0000000, 0x50000000 },
    { 0xfa000000, 0x05000000 },
};

static void pci_u3_ht_realize(DeviceState *dev, Error **errp)
{
    U3HTHostState *s = U3_HT_HOST_BRIDGE(dev);
    PCIHostState *h = PCI_HOST_BRIDGE(dev);
    PCIDevice *d;
    int i;

    h->bus = pci_register_root_bus(dev, NULL,
                                   u3_ht_set_irq, u3_ht_map_irq,
                                   s,
                                   &s->pci_mmio,
                                   &s->pci_io,
                                   PCI_DEVFN(0, 0), U3_HT_NUM_IRQS,
                                   TYPE_PCI_BUS);

    d = pci_create_simple(h->bus, PCI_DEVFN(0, 0), "u3-ht");
    memory_region_init_io(&s->self, OBJECT(s), &u3_ht_self_ops, d,
                          "u3-ht-self", U3_HT_SELF_SIZE);

    for (i = 0; i < AMD8131_NUM; i++) {
        g_autofree char *name = g_strdup_printf("pcix%d", i + 1);

        s->pcix[i] = u3_ht_add_bridge(h->bus, AMD8131_FIRST_SLOT + i,
                                      PCI_VENDOR_ID_AMD,
                                      PCI_DEVICE_ID_AMD_8131_BRIDGE, 0x12,
                                      name);
    }
    for (i = 0; i < K2_HT_PCI_NUM; i++) {
        g_autofree char *name = g_strdup_printf("k2-pci%d", i + 1);

        s->k2[i] = u3_ht_add_bridge(h->bus, K2_HT_PCI_FIRST_SLOT + i,
                                    PCI_VENDOR_ID_APPLE,
                                    PCI_DEVICE_ID_APPLE_K2_HT_PCI_1 + i, 0,
                                    name);
    }
}

static void pci_u3_ht_init(Object *obj)
{
    U3HTHostState *s = U3_HT_HOST_BRIDGE(obj);
    int i;

    memory_region_init_io(&s->cfg, obj, &u3_ht_cfg_ops, obj,
                          "u3-ht-cfg", U3_HT_CFG_SIZE);
    memory_region_init(&s->pci_mmio, obj, "u3-ht-mmio", 0x100000000ULL);
    memory_region_init_io(&s->pci_io, obj, &unassigned_io_ops, obj,
                          "u3-ht-io", U3_HT_IO_SIZE);
    for (i = 0; i < ARRAY_SIZE(u3_ht_mem_windows); i++) {
        memory_region_init_alias(&s->mem_win[i], obj, "u3-ht-mem",
                                 &s->pci_mmio, u3_ht_mem_windows[i].base,
                                 u3_ht_mem_windows[i].size);
    }

    qdev_init_gpio_out(DEVICE(obj), s->irqs, ARRAY_SIZE(s->irqs));
}

void u3_ht_map(SysBusDevice *sbd)
{
    U3HTHostState *s = U3_HT_HOST_BRIDGE(sbd);
    MemoryRegion *sysmem = get_system_memory();
    int i;

    memory_region_add_subregion(sysmem, U3_HT_CFG_BASE, &s->cfg);
    memory_region_add_subregion(sysmem, U3_HT_SELF_BASE, &s->self);
    memory_region_add_subregion(sysmem, U3_HT_IO_BASE, &s->pci_io);
    for (i = 0; i < ARRAY_SIZE(u3_ht_mem_windows); i++) {
        memory_region_add_subregion(sysmem, u3_ht_mem_windows[i].base,
                                    &s->mem_win[i]);
    }
}

static void pci_unin_agp_realize(DeviceState *dev, Error **errp)
{
    UNINHostState *s = UNI_NORTH_AGP_HOST_BRIDGE(dev);
    PCIHostState *h = PCI_HOST_BRIDGE(dev);

    h->bus = pci_register_root_bus(dev, NULL,
                                   pci_unin_set_irq, pci_unin_map_irq,
                                   s,
                                   &s->pci_mmio,
                                   &s->pci_io,
                                   PCI_DEVFN(11, 0), 4, TYPE_PCI_BUS);

    pci_create_simple(h->bus, PCI_DEVFN(11, 0), "uni-north-agp");
}

static void pci_unin_agp_init(Object *obj)
{
    UNINHostState *s = UNI_NORTH_AGP_HOST_BRIDGE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    PCIHostState *h = PCI_HOST_BRIDGE(obj);

    /* Uninorth AGP bus */
    memory_region_init_io(&h->conf_mem, OBJECT(h), &pci_host_conf_le_ops,
                          obj, "unin-agp-conf-idx", 0x1000);
    memory_region_init_io(&h->data_mem, OBJECT(h), &pci_host_data_le_ops,
                          obj, "unin-agp-conf-data", 0x1000);

    sysbus_init_mmio(sbd, &h->conf_mem);
    sysbus_init_mmio(sbd, &h->data_mem);

    qdev_init_gpio_out(DEVICE(obj), s->irqs, ARRAY_SIZE(s->irqs));
}

static void pci_unin_internal_realize(DeviceState *dev, Error **errp)
{
    UNINHostState *s = UNI_NORTH_INTERNAL_PCI_HOST_BRIDGE(dev);
    PCIHostState *h = PCI_HOST_BRIDGE(dev);

    h->bus = pci_register_root_bus(dev, NULL,
                                   pci_unin_set_irq, pci_unin_map_irq,
                                   s,
                                   &s->pci_mmio,
                                   &s->pci_io,
                                   PCI_DEVFN(14, 0), 4, TYPE_PCI_BUS);

    pci_create_simple(h->bus, PCI_DEVFN(14, 0), "uni-north-internal-pci");
}

static void pci_unin_internal_init(Object *obj)
{
    UNINHostState *s = UNI_NORTH_INTERNAL_PCI_HOST_BRIDGE(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);
    PCIHostState *h = PCI_HOST_BRIDGE(obj);

    /* Uninorth internal bus */
    memory_region_init_io(&h->conf_mem, OBJECT(h), &pci_host_conf_le_ops,
                          obj, "unin-pci-conf-idx", 0x1000);
    memory_region_init_io(&h->data_mem, OBJECT(h), &pci_host_data_le_ops,
                          obj, "unin-pci-conf-data", 0x1000);

    sysbus_init_mmio(sbd, &h->conf_mem);
    sysbus_init_mmio(sbd, &h->data_mem);

    qdev_init_gpio_out(DEVICE(obj), s->irqs, ARRAY_SIZE(s->irqs));
}

/*
 * The main PCI host bridge (0xf2000000) carries the boot disk, USB and
 * mac-io, so presenting it as AGP-capable is opt-in:
 *   -global uni-north-pci.agp-capable=on
 * The same switch widens the PCI memory window (see realize below); with
 * it off the bridge is exactly the stock one.
 */
typedef struct UNINMainPCIHost {
    PCIDevice parent_obj;
    bool agp_capable;
} UNINMainPCIHost;

static void unin_main_pci_host_realize(PCIDevice *d, Error **errp)
{
    d->config[PCI_CACHE_LINE_SIZE] = 0x08;
    d->config[PCI_LATENCY_TIMER] = 0x10;
    d->config[PCI_CAPABILITY_LIST] = 0x00;

    /*
     * Set kMacRISCPCIAddressSelect (0x48) register to indicate PCI
     * memory space with base 0x80000000, size 0x10000000 for Apple's
     * AppleMacRiscPCI driver
     */
    d->config[0x48] = 0x0;
    d->config[0x49] = 0x0;
    d->config[0x4a] = 0x0;
    d->config[0x4b] = 0x1;

    if (((UNINMainPCIHost *)d)->agp_capable) {
        BusState *bus = BUS(pci_get_bus(d));
        UNINHostState *s = UNI_NORTH_PCI_HOST_BRIDGE(bus->parent);

        /*
         * 1.75 GB (0x80000000-0xefffffff) rather than the 256 MB of the
         * stock machine: a graphics card's VRAM BAR is aligned to its size,
         * and the R300's BAR holds two apertures (2 x VRAM).  With 128 MB
         * of VRAM the 256 MB BAR lands at 0x90000000 and the register BAR
         * at 0xa0000000; with 256 MB the 512 MB BAR lands at 0xa0000000 and
         * the register BAR at 0xc0000000, where the CPU could not reach it
         * through a 1 GB hole.  Nothing else lives at 0x9xxxxxxx-0xexxxxxxx
         * on mac99.  The alias is not mapped yet, so it can be resized.
         *
         * kMacRISCPCIAddressSelect: the upper 16 bits select 256 MB
         * regions, bit n for n * 256 MB; bits 8-14 are 0x80000000-0xefffffff.
         */
        memory_region_set_size(&s->pci_hole, 0x70000000ULL);
        d->config[0x4b] = 0x7f;
        unin_add_agp_capability(d, errp);
    }
}

static void unin_agp_pci_host_realize(PCIDevice *d, Error **errp)
{
    d->config[PCI_CACHE_LINE_SIZE] = 0x08;
    d->config[PCI_LATENCY_TIMER] = 0x10;
    /* d->config[PCI_CAPABILITY_LIST] = 0x80; */
}

static void unin_agp_pci_host_config_write(PCIDevice *d, uint32_t addr,
                                           uint32_t val, int len)
{
    pci_default_write_config(d, addr, val, len);

    /* GART base / aperture / control (invalidate) - drop cached translations */
    if (ranges_overlap(addr, len, UNI_N_CFG_GART_BASE, 12)) {
        qatomic_inc(&unin_agp_gart_gen);
    }
    if (ranges_overlap(addr, len, UNI_N_CFG_GART_BASE, 4)) {
        uint32_t base = pci_get_long(d->config + UNI_N_CFG_GART_BASE);
        /*
         * The low bits carry control flags (bit 0 enables the GART); the
         * table itself is page aligned.
         */
        unin_agp_gart_base = (hwaddr)(base & ~0xFFFU);
    }
}

static void u3_agp_pci_host_realize(PCIDevice *d, Error **errp)
{
    int cap;

    d->config[PCI_CACHE_LINE_SIZE] = 0x08;
    d->config[PCI_LATENCY_TIMER] = 0x10;

    /* AGP 3.0 at 0x80, as the U3 reports; Mac OS X's AGP driver needs it */
    cap = pci_add_capability(d, PCI_CAP_ID_AGP, 0x80, PCI_AGP_SIZEOF, errp);
    if (cap < 0) {
        return;
    }
    d->config[cap + PCI_AGP_VERSION] = 0x30;
    /* 32 requests, sideband, AGP 3.0 mode (bit 3) where RATE1/2 are 4x/8x */
    pci_set_long(d->config + cap + PCI_AGP_STATUS,
                 0x1f000000 | PCI_AGP_STATUS_SBA | (1 << 3) |
                 PCI_AGP_STATUS_RATE2 | PCI_AGP_STATUS_RATE1);

    pci_set_long(d->wmask + cap + PCI_AGP_COMMAND,
                 0xff000000 | PCI_AGP_COMMAND_SBA | PCI_AGP_COMMAND_AGP |
                 PCI_AGP_COMMAND_FW | PCI_AGP_COMMAND_RATE4 |
                 PCI_AGP_COMMAND_RATE2 | PCI_AGP_COMMAND_RATE1);

    /* address select: one bit per 256 MB region decoded to AGP */
    pci_set_long(d->config + 0x48, 1u << (16 + 9));
    pci_set_long(d->wmask + 0x48, 0);

    memset(d->wmask + U3_CFG_GART_BASE, 0xff,
           U3_CFG_GART_CTRL + 4 - U3_CFG_GART_BASE);
    pci_set_long(d->wmask + U3_CFG_DUMMY_PAGE, 0xffffffff);
    pci_set_long(d->config + U3_CFG_INTERNAL_STATUS, U3_INTERNAL_STATUS_IDLE);
}

static void u3_agp_find_agp2(PCIBus *bus, PCIDevice *dev, void *opaque)
{
    uint8_t cap = pci_find_capability(dev, PCI_CAP_ID_AGP);

    if (PCI_SLOT(dev->devfn) != 11 && cap &&
        !(pci_get_long(dev->config + cap + PCI_AGP_STATUS) & (1 << 3))) {
        *(bool *)opaque = true;
    }
}

/*
 * The port runs in AGP 2.0 mode for an AGP 2.0 card, where the rate
 * bits mean 1x/2x/4x.
 */
static uint32_t u3_agp_status(PCIDevice *d)
{
    bool agp2 = false;

    pci_for_each_device(pci_get_bus(d), pci_dev_bus_num(d),
                        u3_agp_find_agp2, &agp2);
    if (agp2) {
        return 0x1f000000 | PCI_AGP_STATUS_SBA | PCI_AGP_STATUS_RATE4 |
               PCI_AGP_STATUS_RATE2 | PCI_AGP_STATUS_RATE1;
    }
    return 0x1f000000 | PCI_AGP_STATUS_SBA | (1 << 3) |
           PCI_AGP_STATUS_RATE2 | PCI_AGP_STATUS_RATE1;
}

static uint32_t u3_agp_pci_host_config_read(PCIDevice *d, uint32_t addr,
                                            int len)
{
    if (ranges_overlap(addr, len, U3_AGP_CAP + PCI_AGP_STATUS, 4)) {
        pci_set_long(d->config + U3_AGP_CAP + PCI_AGP_STATUS,
                     u3_agp_status(d));
    }
    return pci_default_read_config(d, addr, len);
}

static void u3_agp_pci_host_config_write(PCIDevice *d, uint32_t addr,
                                         uint32_t val, int len)
{
    UNINHostState *s = U3_AGP_HOST_BRIDGE(pci_get_bus(d)->qbus.parent);

    pci_default_write_config(d, addr, val, len);
    if (!ranges_overlap(addr, len, U3_CFG_GART_BASE,
                        U3_CFG_DUMMY_PAGE + 4 - U3_CFG_GART_BASE)) {
        return;
    }
    s->gart_base = pci_get_long(d->config + U3_CFG_GART_BASE);
    s->agp_base = pci_get_long(d->config + U3_CFG_AGP_BASE);
    s->gart_ctrl = pci_get_long(d->config + U3_CFG_GART_CTRL);
    s->gart_dummy = pci_get_long(d->config + U3_CFG_DUMMY_PAGE);
    trace_u3_agp_gart_cfg(s->gart_base, s->agp_base, s->gart_ctrl,
                          s->gart_dummy);
    /* Nothing caches translations, so an invalidate completes at once */
    d->config[U3_CFG_GART_CTRL] &= ~U3_GART_CTRL_INV;

    /*
     * Publish the table to the card models that walk the GART themselves
     * (ati-radeon-9700), as the UniNorth AGP bridge does on the G4.
     */
    unin_agp_gart_u3 = true;
    unin_agp_gart_base = (s->gart_ctrl & U3_GART_CTRL_EN) ?
        ((hwaddr)(s->gart_base & ~U3_GART_PAGE_MASK) |
         ((hwaddr)(s->agp_base & 0xf) << 32)) : 0;
    qatomic_inc(&unin_agp_gart_gen);
}

/* Decode register: 16M at 0xfa000000-0xfeffffff, 256M at 0x8 and 0xa-0xe */
#define U3_HT_DECODE    0x003f00be

static void u3_ht_pci_host_realize(PCIDevice *d, Error **errp)
{
    pci_set_long(d->config + 0x80, U3_HT_DECODE);
    pci_set_long(d->wmask + 0x80, 0);
}

static void unin_internal_pci_host_realize(PCIDevice *d, Error **errp)
{
    d->config[PCI_CACHE_LINE_SIZE] = 0x08;
    d->config[PCI_LATENCY_TIMER] = 0x10;
    d->config[PCI_CAPABILITY_LIST] = 0x00;
}

static const Property unin_main_pci_host_props[] = {
    DEFINE_PROP_BOOL("agp-capable", UNINMainPCIHost, agp_capable, false),
};

static void unin_main_pci_host_class_init(ObjectClass *klass, const void *data)
{
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->realize   = unin_main_pci_host_realize;
    k->config_write = unin_agp_pci_host_config_write;
    k->vendor_id = PCI_VENDOR_ID_APPLE;
    k->device_id = PCI_DEVICE_ID_APPLE_UNI_N_PCI;
    device_class_set_props(dc, unin_main_pci_host_props);
    k->revision  = 0x00;
    k->class_id  = PCI_CLASS_BRIDGE_HOST;
    /*
     * PCI-facing part of the host bridge, not usable without the
     * host-facing part, which can't be device_add'ed, yet.
     */
    dc->user_creatable = false;
}

static const TypeInfo unin_main_pci_host_info = {
    .name = "uni-north-pci",
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(UNINMainPCIHost),
    .class_init = unin_main_pci_host_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void u3_agp_pci_host_class_init(ObjectClass *klass, const void *data)
{
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->realize   = u3_agp_pci_host_realize;
    k->config_read = u3_agp_pci_host_config_read;
    k->config_write = u3_agp_pci_host_config_write;
    k->vendor_id = PCI_VENDOR_ID_APPLE;
    k->device_id = PCI_DEVICE_ID_APPLE_U3_AGP;
    k->revision  = 0x00;
    k->class_id  = PCI_CLASS_BRIDGE_HOST;
    /*
     * PCI-facing part of the host bridge, not usable without the
     * host-facing part, which can't be device_add'ed, yet.
     */
    dc->user_creatable = false;
}

static const TypeInfo u3_agp_pci_host_info = {
    .name = "u3-agp",
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(PCIDevice),
    .class_init = u3_agp_pci_host_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void u3_ht_pci_host_class_init(ObjectClass *klass, const void *data)
{
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->realize   = u3_ht_pci_host_realize;
    k->vendor_id = PCI_VENDOR_ID_APPLE;
    k->device_id = PCI_DEVICE_ID_APPLE_U3_HT;
    k->revision  = 0x00;
    k->class_id  = PCI_CLASS_BRIDGE_HOST;
    dc->user_creatable = false;
}

static const TypeInfo u3_ht_pci_host_info = {
    .name = "u3-ht",
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(PCIDevice),
    .class_init = u3_ht_pci_host_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

/* A PCI-PCI bridge on the U3's HyperTransport: K2 HT-PCI or AMD-8131 */
typedef struct U3HTPCIBridge {
    PCIBridge parent_obj;

    uint16_t vendor_id;
    uint16_t device_id;
    uint8_t revision;
} U3HTPCIBridge;

OBJECT_DECLARE_SIMPLE_TYPE(U3HTPCIBridge, U3_HT_PCI_BRIDGE)

static void u3_ht_pci_bridge_realize(PCIDevice *d, Error **errp)
{
    U3HTPCIBridge *br = U3_HT_PCI_BRIDGE(d);

    pci_bridge_initfn(d, TYPE_PCI_BUS);
    pci_config_set_vendor_id(d->config, br->vendor_id);
    pci_config_set_device_id(d->config, br->device_id);
    pci_config_set_revision(d->config, br->revision);
}

static const Property u3_ht_pci_bridge_properties[] = {
    DEFINE_PROP_UINT16("vendor-id", U3HTPCIBridge, vendor_id,
                       PCI_VENDOR_ID_APPLE),
    DEFINE_PROP_UINT16("device-id", U3HTPCIBridge, device_id,
                       PCI_DEVICE_ID_APPLE_K2_HT_PCI_1),
    DEFINE_PROP_UINT8("revision", U3HTPCIBridge, revision, 0),
};

static void u3_ht_pci_bridge_class_init(ObjectClass *klass, const void *data)
{
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->realize = u3_ht_pci_bridge_realize;
    k->exit = pci_bridge_exitfn;
    k->vendor_id = PCI_VENDOR_ID_APPLE;
    k->device_id = PCI_DEVICE_ID_APPLE_K2_HT_PCI_1;
    k->config_write = pci_bridge_write_config;
    device_class_set_legacy_reset(dc, pci_bridge_reset);
    device_class_set_props(dc, u3_ht_pci_bridge_properties);
    dc->vmsd = &vmstate_pci_device;
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
}

static const TypeInfo u3_ht_pci_bridge_info = {
    .name          = TYPE_U3_HT_PCI_BRIDGE,
    .parent        = TYPE_PCI_BRIDGE,
    .instance_size = sizeof(U3HTPCIBridge),
    .class_init    = u3_ht_pci_bridge_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void unin_agp_pci_host_class_init(ObjectClass *klass, const void *data)
{
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->realize   = unin_agp_pci_host_realize;
    k->config_write = unin_agp_pci_host_config_write;
    k->vendor_id = PCI_VENDOR_ID_APPLE;
    k->device_id = PCI_DEVICE_ID_APPLE_UNI_N_AGP;
    k->revision  = 0x00;
    k->class_id  = PCI_CLASS_BRIDGE_HOST;
    /*
     * PCI-facing part of the host bridge, not usable without the
     * host-facing part, which can't be device_add'ed, yet.
     */
    dc->user_creatable = false;
}

static const TypeInfo unin_agp_pci_host_info = {
    .name = "uni-north-agp",
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(PCIDevice),
    .class_init = unin_agp_pci_host_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static void unin_internal_pci_host_class_init(ObjectClass *klass,
                                              const void *data)
{
    PCIDeviceClass *k = PCI_DEVICE_CLASS(klass);
    DeviceClass *dc = DEVICE_CLASS(klass);

    k->realize   = unin_internal_pci_host_realize;
    k->vendor_id = PCI_VENDOR_ID_APPLE;
    k->device_id = PCI_DEVICE_ID_APPLE_UNI_N_I_PCI;
    k->revision  = 0x00;
    k->class_id  = PCI_CLASS_BRIDGE_HOST;
    /*
     * PCI-facing part of the host bridge, not usable without the
     * host-facing part, which can't be device_add'ed, yet.
     */
    dc->user_creatable = false;
}

static const TypeInfo unin_internal_pci_host_info = {
    .name = "uni-north-internal-pci",
    .parent = TYPE_PCI_DEVICE,
    .instance_size = sizeof(PCIDevice),
    .class_init = unin_internal_pci_host_class_init,
    .interfaces = (const InterfaceInfo[]) {
        { INTERFACE_CONVENTIONAL_PCI_DEVICE },
        { },
    },
};

static const Property pci_unin_main_pci_host_props[] = {
    DEFINE_PROP_UINT32("ofw-addr", UNINHostState, ofw_addr, -1),
};

static void pci_unin_main_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    SysBusDeviceClass *sbc = SYS_BUS_DEVICE_CLASS(klass);

    dc->realize = pci_unin_main_realize;
    device_class_set_props(dc, pci_unin_main_pci_host_props);
    dc->fw_name = "pci";
    sbc->explicit_ofw_unit_address = pci_unin_main_ofw_unit_address;
}

static const TypeInfo pci_unin_main_info = {
    .name          = TYPE_UNI_NORTH_PCI_HOST_BRIDGE,
    .parent        = TYPE_PCI_HOST_BRIDGE,
    .instance_size = sizeof(UNINHostState),
    .instance_init = pci_unin_main_init,
    .class_init    = pci_unin_main_class_init,
};

static void pci_u3_agp_reset(DeviceState *dev)
{
    UNINHostState *s = U3_AGP_HOST_BRIDGE(dev);

    s->gart_base = 0;
    s->agp_base = 0;
    s->gart_ctrl = 0;
    s->gart_dummy = 0;
    unin_agp_gart_base = 0;
    qatomic_inc(&unin_agp_gart_gen);
}

static void pci_u3_agp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = pci_u3_agp_realize;
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
    device_class_set_legacy_reset(dc, pci_u3_agp_reset);
}

static void pci_u3_ht_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = pci_u3_ht_realize;
}

static const TypeInfo pci_u3_ht_info = {
    .name          = TYPE_U3_HT_HOST_BRIDGE,
    .parent        = TYPE_PCI_HOST_BRIDGE,
    .instance_size = sizeof(U3HTHostState),
    .instance_init = pci_u3_ht_init,
    .class_init    = pci_u3_ht_class_init,
};

static const TypeInfo pci_u3_agp_info = {
    .name          = TYPE_U3_AGP_HOST_BRIDGE,
    .parent        = TYPE_PCI_HOST_BRIDGE,
    .instance_size = sizeof(UNINHostState),
    .instance_init = pci_u3_agp_init,
    .class_init    = pci_u3_agp_class_init,
};

static void pci_unin_agp_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = pci_unin_agp_realize;
}

static const TypeInfo pci_unin_agp_info = {
    .name          = TYPE_UNI_NORTH_AGP_HOST_BRIDGE,
    .parent        = TYPE_PCI_HOST_BRIDGE,
    .instance_size = sizeof(UNINHostState),
    .instance_init = pci_unin_agp_init,
    .class_init    = pci_unin_agp_class_init,
};

static void pci_unin_internal_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = pci_unin_internal_realize;
}

static const TypeInfo pci_unin_internal_info = {
    .name          = TYPE_UNI_NORTH_INTERNAL_PCI_HOST_BRIDGE,
    .parent        = TYPE_PCI_HOST_BRIDGE,
    .instance_size = sizeof(UNINHostState),
    .instance_init = pci_unin_internal_init,
    .class_init    = pci_unin_internal_class_init,
};

/* UniN device */
static void unin_write(void *opaque, hwaddr addr, uint64_t value,
                       unsigned size)
{
    trace_unin_write(addr, value);
}

static uint64_t unin_read(void *opaque, hwaddr addr, unsigned size)
{
    UNINState *s = opaque;
    uint32_t value;

    switch (addr) {
    case 0:
        value = s->version;
        break;
    default:
        value = 0;
    }

    trace_unin_read(addr, value);

    return value;
}

static const MemoryRegionOps unin_ops = {
    .read = unin_read,
    .write = unin_write,
    .endianness = DEVICE_BIG_ENDIAN,
};

static void unin_init(Object *obj)
{
    UNINState *s = UNI_NORTH(obj);
    SysBusDevice *sbd = SYS_BUS_DEVICE(obj);

    memory_region_init_io(&s->mem, obj, &unin_ops, s, "unin", 0x1000);
    keywest_i2c_init(&s->i2c, DEVICE(obj), "unin-i2c", 0x1000);

    sysbus_init_mmio(sbd, &s->mem);
    sysbus_init_mmio(sbd, &s->i2c.mem);
}

static const Property unin_properties[] = {
    DEFINE_PROP_UINT32("version", UNINState, version, UNINORTH_VERSION_10A),
};

static void unin_reset(DeviceState *dev)
{
    keywest_i2c_reset(&UNI_NORTH(dev)->i2c);
}

static void unin_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    device_class_set_legacy_reset(dc, unin_reset);
    set_bit(DEVICE_CATEGORY_BRIDGE, dc->categories);
    device_class_set_props(dc, unin_properties);
}

static const TypeInfo unin_info = {
    .name          = TYPE_UNI_NORTH,
    .parent        = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(UNINState),
    .instance_init = unin_init,
    .class_init    = unin_class_init,
};

static void u3_agp_iommu_class_init(ObjectClass *oc, const void *data)
{
    IOMMUMemoryRegionClass *imrc = IOMMU_MEMORY_REGION_CLASS(oc);

    imrc->translate = u3_agp_translate;
}

static const TypeInfo u3_agp_iommu_info = {
    .name          = TYPE_U3_AGP_IOMMU_MEMORY_REGION,
    .parent        = TYPE_IOMMU_MEMORY_REGION,
    .class_init    = u3_agp_iommu_class_init,
};

static void unin_register_types(void)
{
    type_register_static(&u3_agp_iommu_info);
    type_register_static(&unin_main_pci_host_info);
    type_register_static(&u3_agp_pci_host_info);
    type_register_static(&u3_ht_pci_host_info);
    type_register_static(&u3_ht_pci_bridge_info);
    type_register_static(&unin_agp_pci_host_info);
    type_register_static(&unin_internal_pci_host_info);

    type_register_static(&pci_unin_main_info);
    type_register_static(&pci_u3_agp_info);
    type_register_static(&pci_u3_ht_info);
    type_register_static(&pci_unin_agp_info);
    type_register_static(&pci_unin_internal_info);

    type_register_static(&unin_info);
}

type_init(unin_register_types)
