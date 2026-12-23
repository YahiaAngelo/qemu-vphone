/*
 * Apple "vresearch101" research VM machine emulation
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 *
 * vresearch101 is the Virtualization.framework platform (PV=3) that Apple's
 * Private Cloud Compute research VMs and vphone-cli's virtual iPhones
 * (vphone600) run on. Its device tree (DeviceTree.vresearch101ap /
 * DeviceTree.vphone600ap, arm-io compatible "arm-io,vmapple1") places every
 * device the vmapple machine has at the same address, and adds:
 *
 *   avp-rtc   0x30240000  SPI 0x13
 *   sep       0x30250000  SPI 0x14, 0x15  (iop-sep,vpiop)
 *   avp-ctrr  0x30260000
 *
 * The SEP is a second core with a private address space (from
 * AVPSEPBooter's page tables): ROM at 0x2000000, SRAM at 0x4000000, and the
 * rest of the system address space (the vpiop mailbox, AP RAM) shared.
 *
 * Unlike vmapple this machine does not depend on HVF: the guest runs under
 * TCG on the apple-gxf CPU (GXF/SPRR for SPTM and TXM). It shares the vmapple
 * cfg, bdif, aes and virtio-blk devices. Nothing here uses code from
 * Virtualization.framework.
 */

#include "qemu/osdep.h"
#include "qemu/datadir.h"
#include "qemu/error-report.h"
#include "qemu/guest-random.h"
#include "qemu/log.h"
#include "qemu/units.h"
#include "qapi/qapi-types-virtio.h"
#include "hw/boards.h"
#include "hw/irq.h"
#include "hw/loader.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "hw/usb.h"
#include "hw/arm/boot.h"
#include "hw/arm/apple-silicon/a13_gxf.h"
#include "system/kvm.h"
#include "target/arm/apple-virt.h"
#include "hw/arm/apple_virt_hvc.h"
#include "target/arm/kvm_arm.h"
#include "hw/arm/apple-silicon/virt_patches.h"
#include "qemu/cacheflush.h"
#include "hw/char/pl011.h"
#include "hw/intc/arm_gicv3_common.h"
#include "hw/misc/pvpanic.h"
#include "hw/misc/unimp.h"
#include "hw/pci-host/gpex.h"
#include "hw/usb/hcd-xhci-pci.h"
#include "hw/virtio/virtio-pci.h"
#include "hw/vmapple/vmapple.h"
#include "net/net.h"
#include "qapi/error.h"
#include "cpu.h"
#include "cpregs.h"
#include "qemu/bitmap.h"
#include "qobject/qlist.h"
#include "system/reset.h"
#include "system/runstate.h"
#include "system/system.h"
#include "system/block-backend-global-state.h"

struct VResearchMachineState {
    MachineState parent;

    struct arm_boot_info bootinfo;
    const MemMapEntry *memmap;
    const int *irqmap;
    DeviceState *gic;
    DeviceState *cfg;
    DeviceState *pvpanic;
    DeviceState *gpio_key;
    DeviceState *vpiop;
    DeviceState *vusb;
    Notifier powerdown_notifier;
    PCIBus *bus;
    MemoryRegion fw_mr;
    MemoryRegion scratch_mr;
    MemoryRegion ecam_alias;
    uint64_t ecid;
    char *gfx_device;
    char *gfx_modes;
    char *sep_rom;
    char *serial;

    /* SEP coprocessor: its own core and address space */
    ARMCPU *sep_cpu;
    MemoryRegion sep_mem;
    MemoryRegion sep_sys_alias;
    MemoryRegion sep_rom_mr;
    MemoryRegion sep_sram_mr;
    MemoryRegion sep_tz0_mr;
    MemoryRegion sep_vstd_mr;
    MemoryRegion cfg_rnd;
    DeviceState *sep_gic;
};

#define TYPE_VRESEARCH_MACHINE   MACHINE_TYPE_NAME("vresearch101")
OBJECT_DECLARE_SIMPLE_TYPE(VResearchMachineState, VRESEARCH_MACHINE)

/* Number of external interrupt lines to configure the GIC with */
#define NUM_IRQS 256

enum {
    VR_FIRMWARE,
    VR_CONFIG,
    VR_SCRATCH,
    VR_MEM,
    VR_GIC_DIST,
    VR_GIC_REDIST,
    VR_GIC_MSI,
    VR_UART,
    VR_RTC,
    VR_PCIE,
    VR_PCIE_MMIO,
    VR_PCIE_ECAM,
    VR_GPIO,
    VR_PVPANIC,
    VR_BDOOR,
    VR_APV_GFX,
    VR_APV_IOSFC,
    VR_AES_1,
    VR_AES_2,
    VR_AVP_RTC,
    VR_SEP,
    VR_AVP_CTRR,
    VR_MEMMAP_LAST,
};

static const MemMapEntry memmap[] = {
    [VR_FIRMWARE] =           { 0x00100000, 0x00100000 },
    [VR_CONFIG] =             { 0x00400000, 0x00010000 },
    /*
     * RAM above the cfg page, not in vmapple: AVPBooter keeps state at
     * 0x600000 (tables at +0x90, +0xd8), iBoot works in 0x4fc000-0x504000.
     */
    [VR_SCRATCH] =            { 0x00410000, 0x002f0000 },

    [VR_GIC_DIST] =           { 0x10000000, 0x00010000 },
    [VR_GIC_REDIST] =         { 0x10010000, 0x00400000 },
    [VR_GIC_MSI] =            { 0x1fff0000, 0x00010000 },

    [VR_UART] =               { 0x20010000, 0x00010000 },
    [VR_RTC] =                { 0x20050000, 0x00001000 },
    [VR_GPIO] =               { 0x20060000, 0x00001000 },
    [VR_PVPANIC] =            { 0x20070000, 0x00000002 },
    [VR_BDOOR] =              { 0x30000000, 0x00200000 },
    [VR_APV_GFX] =            { 0x30200000, 0x00010000 },
    [VR_APV_IOSFC] =          { 0x30210000, 0x00010000 },
    [VR_AES_1] =              { 0x30220000, 0x00004000 },
    [VR_AES_2] =              { 0x30230000, 0x00004000 },
    [VR_AVP_RTC] =            { 0x30240000, 0x00001000 },
    [VR_SEP] =                { 0x30250000, 0x00001000 },
    [VR_AVP_CTRR] =           { 0x30260000, 0x00010000 },
    [VR_PCIE_ECAM] =          { 0x40000000, 0x10000000 },
    [VR_PCIE_MMIO] =          { 0x50000000, 0x1fff0000 },

    /* Actual RAM size depends on configuration */
    [VR_MEM] =                { 0x70000000ULL, GiB },
};

/* GIC SPI numbers; the ADT lists them as INTID (SPI + 32) */
static const int irqmap[] = {
    [VR_UART] = 1,
    [VR_RTC] = 2,
    [VR_GPIO] = 0x5,
    [VR_APV_IOSFC] = 0x10,
    [VR_APV_GFX] = 0x11,
    [VR_AES_1] = 0x12,
    [VR_AVP_RTC] = 0x13,
    [VR_SEP] = 0x14,
    [VR_PCIE] = 0x20,
};

#define GPEX_NUM_IRQS 16

static void create_bdif(VResearchMachineState *vms)
{
    DeviceState *bdif;
    SysBusDevice *bdif_sb;
    DriveInfo *di_aux = drive_get(IF_PFLASH, 0, 0);
    DriveInfo *di_root = drive_get(IF_PFLASH, 0, 1);

    if (!di_aux) {
        error_report("No AUX device. Please specify one as pflash drive.");
        exit(1);
    }

    if (!di_root) {
        /* Fall back to the first IF_VIRTIO device as root device */
        di_root = drive_get(IF_VIRTIO, 0, 0);
    }

    if (!di_root) {
        error_report("No root device. Please specify one as virtio drive.");
        exit(1);
    }
    /* PV backdoor device */
    bdif = qdev_new(TYPE_VMAPPLE_BDIF);
    bdif_sb = SYS_BUS_DEVICE(bdif);
    sysbus_mmio_map(bdif_sb, 0, vms->memmap[VR_BDOOR].base);

    qdev_prop_set_drive(DEVICE(bdif), "aux", blk_by_legacy_dinfo(di_aux));
    qdev_prop_set_drive(DEVICE(bdif), "root", blk_by_legacy_dinfo(di_root));

    sysbus_realize_and_unref(bdif_sb, &error_fatal);

    /*
     * The backdoor interface's USB slot (device 0x10 at 0x30100000) is the
     * virtual USB device controller AVPBooter's DFU mode uses.
     */
    vms->vusb = DEVICE(sysbus_create_simple(TYPE_VMAPPLE_VUSB, -1, NULL));
    sysbus_mmio_map_overlap(SYS_BUS_DEVICE(vms->vusb), 0,
                            vms->memmap[VR_BDOOR].base + 0x100000, 1);
}

static void create_pvpanic(VResearchMachineState *vms)
{
    SysBusDevice *pvpanic;

    vms->pvpanic = qdev_new(TYPE_PVPANIC_MMIO_DEVICE);
    pvpanic = SYS_BUS_DEVICE(vms->pvpanic);
    sysbus_mmio_map(pvpanic, 0, vms->memmap[VR_PVPANIC].base);

    sysbus_realize_and_unref(pvpanic, &error_fatal);
}

/*
 * cfg+0x38 ("rnd") is an entropy source: sepOS's TRNG app reads it over and
 * over (through its ACFG object at 0x400000), so a fixed value fails its
 * health checks and everything that needs SEP entropy stalls. Return fresh
 * random bits on every read.
 */
static uint64_t cfg_rnd_read(void *opaque, hwaddr addr, unsigned size)
{
    uint64_t val = 0;

    qemu_guest_getrandom_nofail(&val, size);
    return val;
}

static void cfg_rnd_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
}

static const MemoryRegionOps cfg_rnd_ops = {
    .read = cfg_rnd_read,
    .write = cfg_rnd_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid.min_access_size = 1,
    .valid.max_access_size = 8,
};

static void create_cfg(VResearchMachineState *vms)
{
    SysBusDevice *cfg;
    MachineState *machine = MACHINE(vms);
    uint32_t rnd = 1;

    vms->cfg = qdev_new(TYPE_VMAPPLE_CFG);
    cfg = SYS_BUS_DEVICE(vms->cfg);
    sysbus_mmio_map(cfg, 0, vms->memmap[VR_CONFIG].base);

    qemu_guest_getrandom_nofail(&rnd, sizeof(rnd));

    qdev_prop_set_uint32(vms->cfg, "nr-cpus", machine->smp.cpus);
    qdev_prop_set_uint64(vms->cfg, "ecid", vms->ecid);
    qdev_prop_set_uint64(vms->cfg, "ram-size", machine->ram_size);
    qdev_prop_set_uint32(vms->cfg, "rnd", rnd);
    /* BDID 0x90 (vresearch101ap), as the DFU identity and iBoot report it */
    qdev_prop_set_uint32(vms->cfg, "board-id", 0x90);
    if (vms->serial) {
        qdev_prop_set_string(vms->cfg, "serial", vms->serial);
    }

    sysbus_realize_and_unref(cfg, &error_fatal);

    memory_region_init_io(&vms->cfg_rnd, OBJECT(vms), &cfg_rnd_ops, NULL,
                          "cfg-rnd", 8);
    memory_region_add_subregion_overlap(get_system_memory(),
                                        vms->memmap[VR_CONFIG].base + 0x38,
                                        &vms->cfg_rnd, 1);
}

static void create_gfx(VResearchMachineState *vms)
{
    int irq_gfx = vms->irqmap[VR_APV_GFX];
    int irq_iosfc = vms->irqmap[VR_APV_IOSFC];
    SysBusDevice *gfx;

    if (!vms->gfx_device || !strcmp(vms->gfx_device, "none")) {
        create_unimplemented_device("apv-gfx", vms->memmap[VR_APV_GFX].base,
                                    vms->memmap[VR_APV_GFX].size);
        create_unimplemented_device("apv-iosfc",
                                    vms->memmap[VR_APV_IOSFC].base,
                                    vms->memmap[VR_APV_IOSFC].size);
        return;
    }

    if (!object_class_by_name(vms->gfx_device)) {
        error_report("gfx-device '%s' is not available in this build",
                     vms->gfx_device);
        exit(1);
    }

    /* mmio/irq 0 = gfx window, mmio/irq 1 = IOSurface mapper window */
    gfx = SYS_BUS_DEVICE(qdev_new(vms->gfx_device));
    if (vms->gfx_modes && *vms->gfx_modes) {
        /* "1290x2796@60" or several, '/'-separated: the device's display-modes */
        g_auto(GStrv) modes = g_strsplit(vms->gfx_modes, "/", -1);
        QList *list = qlist_new();

        for (int i = 0; modes[i]; i++) {
            qlist_append_str(list, modes[i]);
        }
        qdev_prop_set_array(DEVICE(gfx), "display-modes", list);
    }
    sysbus_mmio_map(gfx, 0, vms->memmap[VR_APV_GFX].base);
    sysbus_mmio_map(gfx, 1, vms->memmap[VR_APV_IOSFC].base);
    sysbus_connect_irq(gfx, 0, qdev_get_gpio_in(vms->gic, irq_gfx));
    sysbus_connect_irq(gfx, 1, qdev_get_gpio_in(vms->gic, irq_iosfc));
    sysbus_realize_and_unref(gfx, &error_fatal);
}

static void create_aes(VResearchMachineState *vms)
{
    int irq = vms->irqmap[VR_AES_1];
    SysBusDevice *aes;

    aes = SYS_BUS_DEVICE(qdev_new(TYPE_VMAPPLE_AES));
    sysbus_mmio_map(aes, 0, vms->memmap[VR_AES_1].base);
    sysbus_mmio_map(aes, 1, vms->memmap[VR_AES_2].base);
    sysbus_connect_irq(aes, 0, qdev_get_gpio_in(vms->gic, irq));
    sysbus_realize_and_unref(aes, &error_fatal);
}




/* avp-rtc ("avp,rtc"): the clock XNU's AppleVirtualPlatformRTC reads */
static void create_avp_rtc(VResearchMachineState *vms)
{
    sysbus_create_simple(TYPE_VMAPPLE_AVP_RTC, vms->memmap[VR_AVP_RTC].base,
                         qdev_get_gpio_in(vms->gic, vms->irqmap[VR_AVP_RTC]));
}

/*
 * Devices vresearch101 has and vmapple does not, whose register interfaces
 * are not known yet: logged holes (-d unimp) so the guest's accesses show
 * what they need.
 */
static void create_avp_stubs(VResearchMachineState *vms)
{
    create_unimplemented_device("avp-ctrr", vms->memmap[VR_AVP_CTRR].base,
                                vms->memmap[VR_AVP_CTRR].size);
}


/*
 * SEP mailbox: mmio 0 is the AP's bank, mmio 1 the SEP's, both at the same
 * physical address in their own address spaces. The ADT lists INTIDs 0x35
 * and 0x34 (edge); XNU's AppleSEPManager enables only 0x34 and takes SEP
 * replies there, so 0x34 is inbox not empty and 0x35 outbox empty.
 */
static void create_vpiop(VResearchMachineState *vms)
{
    SysBusDevice *sbd;

    vms->vpiop = qdev_new(TYPE_VMAPPLE_VPIOP);
    sbd = SYS_BUS_DEVICE(vms->vpiop);
    sysbus_realize_and_unref(sbd, &error_fatal);
    sysbus_mmio_map(sbd, 0, vms->memmap[VR_SEP].base);
    sysbus_connect_irq(sbd, 0,
                       qdev_get_gpio_in(vms->gic, vms->irqmap[VR_SEP]));
    sysbus_connect_irq(sbd, 1,
                       qdev_get_gpio_in(vms->gic, vms->irqmap[VR_SEP] + 1));
}

/*
 * Apple's implementation-defined system registers (S3_<op1>_C15_<crm>_<op2>)
 * that neither QEMU nor the GXF/SPRR set defines. A Virtualization.framework
 * guest sees whatever the hypervisor exposes there; until each is known,
 * keep what the guest writes, read it back (0 at first), and log the first
 * access to each register so the log shows which ones matter.
 */
#define IMPDEF_MAX_CPUS 64

static uint64_t impdef_val[IMPDEF_MAX_CPUS][8][16][8];

static const VMStateDescription vmstate_impdef = {
    .name = "vresearch101/impdef-registers",
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        {
            .name = "impdef_val",
            .version_id = 1,
            .size = sizeof(impdef_val),
            .info = &vmstate_info_buffer,
            .flags = VMS_BUFFER,
            .offset = 0,
        },
        VMSTATE_END_OF_LIST()
    },
};
static DECLARE_BITMAP(impdef_seen, 8 * 16 * 8);

static uint64_t *impdef_slot(CPUARMState *env, const ARMCPRegInfo *ri)
{
    int idx = MIN(env_cpu(env)->cpu_index, IMPDEF_MAX_CPUS - 1);
    int bit = (ri->opc1 * 16 + ri->crm) * 8 + ri->opc2;
    unsigned long *word = &impdef_seen[BIT_WORD(bit)];
    unsigned long mask = BIT_MASK(bit);

    if (unlikely(!(qatomic_read(word) & mask))) {
        if (!(qatomic_fetch_or(word, mask) & mask)) {
            qemu_log_mask(LOG_UNIMP, "vresearch101: impdef sysreg S3_%d_C15_C%d_%d"
                          " first used by cpu%d at pc 0x%" PRIx64 "\n",
                          ri->opc1, ri->crm, ri->opc2, idx, env->pc);
        }
    }
    return &impdef_val[idx][ri->opc1][ri->crm][ri->opc2];
}

static uint64_t impdef_read(CPUARMState *env, const ARMCPRegInfo *ri)
{
    return *impdef_slot(env, ri);
}

static void impdef_write(CPUARMState *env, const ARMCPRegInfo *ri,
                         uint64_t value)
{
    *impdef_slot(env, ri) = value;
}

/* Reset values of the ones that matter (names as in Asahi Linux / m1n1) */
static const struct {
    int op1, crm, op2;
    uint64_t value;
} impdef_reset[] = {
    /* APSTS_EL1.MKEYVld: the pointer-auth master key is valid (pauth no-op) */
    { 6, 12, 4, 1 },
};

static void define_impdef_sink(ARMCPU *cpu)
{
    int idx = MIN(CPU(cpu)->cpu_index, IMPDEF_MAX_CPUS - 1);

    for (int i = 0; i < ARRAY_SIZE(impdef_reset); i++) {
        impdef_val[idx][impdef_reset[i].op1][impdef_reset[i].crm]
                  [impdef_reset[i].op2] = impdef_reset[i].value;
    }
    for (int op1 = 0; op1 < 8; op1++) {
        for (int crm = 0; crm < 16; crm++) {
            for (int op2 = 0; op2 < 8; op2++) {
                uint32_t key = ENCODE_AA64_CP_REG(CP_REG_ARM64_SYSREG_CP, 15,
                                                  crm, 3, op1, op2);
                ARMCPRegInfo ri = {
                    .state = ARM_CP_STATE_AA64,
                    .opc0 = 3, .opc1 = op1, .crn = 15, .crm = crm,
                    .opc2 = op2,
                    .access = PL1_RW,
                    .type = ARM_CP_NO_RAW | ARM_CP_SUPPRESS_TB_END,
                    .readfn = impdef_read,
                    .writefn = impdef_write,
                };

                if (ARMCPRegTable_cget(cpu->cp_regs, key)) {
                    continue;
                }
                ri.name = g_strdup_printf("IMPDEF_S3_%d_C15_C%d_%d",
                                          op1, crm, op2);
                define_one_arm_cp_reg(cpu, &ri);
            }
        }
    }
}

/* timebase-frequency in the ADT's cpu nodes */
#define VR_TIMEBASE_HZ 24000000

#define SEP_ROM_BASE   0x02000000
#define SEP_ROM_SIZE   0x00080000
#define SEP_SRAM_BASE  0x04000000
#define SEP_SRAM_SIZE  0x00800000
/* TZ0: the SEP's private DRAM, where AVPSEPBooter loads sepOS */
#define SEP_TZ0_BASE   0x06000000
#define SEP_TZ0_SIZE   0x02000000
/*
 * SEPD's resource table (in the sepOS image) names its storage endpoint's
 * register window VSTR at 0x30020000 and its request buffer VSTD at
 * 0x8000000, 16 KiB each.
 */
#define SEP_VSTR_BASE  0x30020000
#define SEP_VSTD_BASE  0x08000000
#define SEP_VSTD_SIZE  0x00004000

/*
 * The SEP core. AVPSEPBooter is position independent; its page tables put
 * the ROM at 0x2000000 (read-only) and its working memory at 0x4000000,
 * and map the mailbox at the AP's physical 0x30250000 and AP memory at its
 * own physical addresses. Its region table puts TZ0, 32 MiB the platform
 * provides for sepOS (the AP's "boot TZ0" message carries no address), at
 * 0x6000000. Model that as a container holding the private ROM, SRAM and
 * TZ0 over an alias of the whole system address space.
 */
/*
 * Under KVM the AP cores run SPTM, TXM and XNU natively, so their GXF
 * transitions, exception entries and returns and SPRR/MMU register accesses
 * must be rewritten to `hvc` for GXF/PAC emulation (target/arm/apple-virt.c)
 * before they run. iBoot loads all three and jumps to SPTM, whose first act is
 * to program SPRR and GXF: Apple registers, which trap. On that first trap
 * QEMU finds the images in guest RAM and rewrites them once.
 */
#define MH_MAGIC_64      0xfeedfacfU
#define MH_CPU_ARM64     0x0100000cU
#define MH_FT_EXECUTE    0x2U
#define MH_FT_FILESET    0xcU
/* iBoot places images on 4 KiB boundaries; load commands fit in 16 KiB */
#define VR_KVM_SCAN_STEP (4 * KiB)
#define VR_KVM_MAX_CMDS_SIZE (16 * KiB)

static VResearchMachineState *vr_kvm_machine;
static bool vr_kvm_patched_sptm, vr_kvm_patched_txm, vr_kvm_patched_kernel;
static bool vr_kvm_managed;

static bool vr_kvm_image_has(const uint8_t *img, size_t len, const char *s)
{
    return memmem(img, len, s, strlen(s)) != NULL;
}

/*
 * The span of the Mach-O image at `hdr`, or 0 if it isn't a complete one
 * (load commands within `avail` bytes, a text segment at file offset 0 and a
 * read-only one): RAM holds stray headers too, such as an image's copy in a
 * load buffer, and apple_boot_get_kc_bounds() asserts on those.
 */
static uint64_t vr_kvm_macho_span(MachoHeader64 *hdr, uint64_t avail)
{
    uint64_t lo = UINT64_MAX, hi = 0, off = sizeof(*hdr);
    uint64_t end = sizeof(*hdr) + (uint64_t)hdr->size_of_cmds;
    bool text = false, ro = false;

    if (end > avail) {
        return 0;
    }
    for (uint32_t i = 0; i < hdr->n_cmds; i++) {
        MachoLoadCommand *cmd = (MachoLoadCommand *)((uint8_t *)hdr + off);
        MachoSegmentCommand64 *seg = (MachoSegmentCommand64 *)cmd;

        if (off + sizeof(*cmd) > end || cmd->cmd_size < sizeof(*cmd) ||
            off + cmd->cmd_size > end) {
            return 0;
        }
        off += cmd->cmd_size;
        if (cmd->cmd != LC_SEGMENT_64 || cmd->cmd_size < sizeof(*seg) ||
            seg->vmsize == 0 || !strncmp(seg->segname, "__PAGEZERO", 10)) {
            continue;
        }
        if (seg->vmaddr + seg->vmsize < seg->vmaddr) {
            return 0;
        }
        text |= seg->filesize != 0 && seg->fileoff == 0;
        ro |= !(seg->maxprot & VM_PROT_WRITE) &&
              strncmp(seg->segname, "__LINKEDIT", 10);
        lo = MIN(lo, seg->vmaddr);
        hi = MAX(hi, seg->vmaddr + seg->vmsize);
    }
    return text && ro && hi > lo ? hi - lo : 0;
}

/*
 * What runs isn't laid out like the header-bearing copies the scan finds:
 * iBoot packs SPTM's, TXM's and the kernel's segments into physical memory
 * its own way, and the code that runs has no Mach-O header to find. So after
 * an image is patched, every 4 KiB page of it that changed is written to
 * every RAM page that still holds its original contents. RAM pages are
 * indexed by their first 16 bytes (pages starting with zeros are left out).
 */
#define VR_KVM_PAGE (4 * KiB)

static GHashTable *vr_kvm_page_index;

static uint64_t vr_kvm_page_key(const uint8_t *p)
{
    return ldq_le_p(p) * 0x9e3779b97f4a7c15ULL ^ ldq_le_p(p + 8);
}

static void vr_kvm_index_ram(uint8_t *ram, uint64_t size)
{
    vr_kvm_page_index = g_hash_table_new_full(g_int64_hash, g_int64_equal,
                                              g_free,
                                              (GDestroyNotify)g_array_unref);
    for (uint64_t off = 0; off + VR_KVM_PAGE <= size; off += VR_KVM_PAGE) {
        uint64_t key;
        GArray *pages;

        if (ldq_le_p(ram + off) == 0 && ldq_le_p(ram + off + 8) == 0) {
            continue;
        }
        key = vr_kvm_page_key(ram + off);
        pages = g_hash_table_lookup(vr_kvm_page_index, &key);
        if (pages == NULL) {
            pages = g_array_new(false, false, sizeof(uint32_t));
            g_hash_table_insert(vr_kvm_page_index, g_memdup2(&key, 8), pages);
        }
        g_array_append_val(pages, (uint32_t){ off / VR_KVM_PAGE });
    }
}

/* Writes the changes `buf` has over `orig` (`len` bytes) to RAM's other copies */
static unsigned vr_kvm_propagate(uint8_t *ram, uint64_t size,
                                 const uint8_t *orig, uint8_t *buf,
                                 uint64_t len)
{
    unsigned copies = 0, changed = 0, hits = 0, cands = 0;

    for (uint64_t k = 0; k < len; k += VR_KVM_PAGE) {
        uint64_t n = MIN(VR_KVM_PAGE, len - k), key;
        GArray *pages;

        if (memcmp(orig + k, buf + k, n) == 0 || n < 16) {
            continue;
        }
        key = vr_kvm_page_key(orig + k);
        pages = g_hash_table_lookup(vr_kvm_page_index, &key);
        changed++;
        hits += pages != NULL;
        cands += pages ? pages->len : 0;
        for (guint i = 0; pages != NULL && i < pages->len; i++) {
            uint64_t off = (uint64_t)g_array_index(pages, uint32_t, i) *
                           VR_KVM_PAGE;
            uint8_t *page = ram + off;

            if (page == buf + k || off + n > size ||
                memcmp(page, orig + k, n) != 0) {
                continue;
            }
            memcpy(page, buf + k, n);
            flush_idcache_range((uintptr_t)page, (uintptr_t)page, n);
            copies++;
        }
    }
    info_report("  propagate: %u changed pages, %u with candidates (%u), "
                "index %u keys", changed, hits, cands,
                g_hash_table_size(vr_kvm_page_index));
    return copies;
}

/* Patches the image at `hdr` (`len` bytes) and every other copy of its code */
static void vr_kvm_patch_image(uint8_t *ram, uint64_t size,
                               MachoHeader64 *hdr, uint64_t len, bool kernel)
{
    /*
     * The image starts at its header (its text segment is its lowest); the
     * patcher's own base, apple_boot_get_macho_buffer(), is rounded down.
     */
    uint8_t *buf = (uint8_t *)hdr;
    g_autofree uint8_t *orig = NULL;
    unsigned copies;

    if (buf < ram || (uint64_t)(buf - ram) + len > size) {
        warn_report("vresearch101: image at %p runs past RAM", hdr);
        return;
    }
    orig = g_memdup2(buf, len);
    if (kernel) {
        ck_patch_virt(hdr);
        ck_patch_virt_monitor(hdr);
        /*
         * Debug (VR_CATCH_CORRUPT): the GXF_STATUS check's spin
         * (`hvc #0x80ae; cmp x14, #0; b.ne .`) traps instead, so the first
         * arrival with x14 nonzero is caught (target/arm/kvm.c, hvc 0x13ff).
         */
        if (getenv("VR_CATCH_CORRUPT")) {
            const uint32_t check[] = { apple_virt_trap_insn(0x80ae), 0xf10001df, 0x54000001 };
            unsigned n = 0;

            for (uint64_t off = 0; off + sizeof(check) <= len; off += 4) {
                if (!memcmp(buf + off, check, sizeof(check))) {
                    stl_le_p(buf + off + 8, apple_virt_trap_insn(0x13ff));
                    n++;
                }
            }
            info_report("vresearch101: trapped %u GXF_STATUS check spins", n);
            /* and the instruction after each emulated eret, which nothing should reach */
            n = 0;
            for (uint64_t off = 0; off + 8 <= len; off += 4) {
                if (ldl_le_p(buf + off) == apple_virt_trap_insn(0x1341) &&
                    ldl_le_p(buf + off + 4) == 0xd5033fdf) {
                    stl_le_p(buf + off + 4, apple_virt_trap_insn(0x13fe));
                    n++;
                }
            }
            info_report("vresearch101: trapped %u fall-throughs of emulated erets", n);
        }
    } else {
        ck_patch_virt_m1_monitor(hdr);
    }
    flush_idcache_range((uintptr_t)buf, (uintptr_t)buf, len);
    copies = vr_kvm_propagate(ram, size, orig, buf, len);
    info_report("vresearch101: patched %u more copies of its pages", copies);
}

static void vr_kvm_patch_images(CPUState *cs, uint32_t op0, uint32_t op1,
                                uint32_t crn, uint32_t crm, uint32_t op2)
{
    MachineState *ms = MACHINE(vr_kvm_machine);
    uint8_t *ram = memory_region_get_ram_ptr(ms->ram);
    hwaddr ram_base = vr_kvm_machine->memmap[VR_MEM].base;
    uint64_t skip_from = 0, skip_to = 0;

    /* SPTM's SPRR (C1_x) and GXF (C8_x) setup at S3_6_C15 */
    if (!(op1 == 6 && crn == 15 && (crm == 1 || crm == 8))) {
        return;
    }

    /*
     * The boot ROM, LLB and iBoot run unpatched, so they change SCTLR, the
     * TTBRs and the PAC keys natively: GXF/PAC emulation can't track them and
     * must stay out of the way until here. SPTM, TXM and XNU are patched
     * below to make those changes through it. Read the vCPU's state while it
     * is still a plain one, then hand the AP cores over.
     */
    if (!vr_kvm_managed) {
        CPUState *other;

        kvm_cpu_synchronize_state(cs);
        CPU_FOREACH(other) {
            if (ARM_CPU(other) != vr_kvm_machine->sep_cpu) {
                apple_virt_manage_cpu(other);
            }
        }
        vr_kvm_managed = true;
    }

    vr_kvm_index_ram(ram, ms->ram_size);

    for (uint64_t off = 0; off + sizeof(MachoHeader64) <= ms->ram_size;
         off += VR_KVM_SCAN_STEP) {
        MachoHeader64 *hdr = (MachoHeader64 *)(ram + off);
        uint64_t len;

        if (off >= skip_from && off < skip_to) {
            continue;
        }
        if (hdr->magic != MH_MAGIC_64 || hdr->cpu_type != MH_CPU_ARM64 ||
            hdr->n_cmds == 0 || hdr->n_cmds > 512 ||
            hdr->size_of_cmds > VR_KVM_MAX_CMDS_SIZE) {
            continue;
        }
        len = vr_kvm_macho_span(hdr, ms->ram_size - off);
        if (len == 0 || len > ms->ram_size - off) {
            continue;
        }
        /*
         * RAM holds iBoot's load buffers as well as the images it placed for
         * SPTM, so patch every copy: the one that runs is among them.
         */
        if (hdr->file_type == MH_FT_FILESET) {
            info_report("vresearch101: kernelcache at 0x%" HWADDR_PRIx
                        " (%" PRIu64 " MiB), patching for KVM",
                        ram_base + off, len / MiB);
            vr_kvm_patch_image(ram, ms->ram_size, hdr, len, true);
            vr_kvm_patched_kernel = true;
            /* Its kexts' headers aren't images of their own. */
            skip_from = off + VR_KVM_SCAN_STEP;
            skip_to = off + len;
        } else if (hdr->file_type == MH_FT_EXECUTE) {
            bool sptm = vr_kvm_image_has((uint8_t *)hdr, len, "[SPTM]");
            bool txm = vr_kvm_image_has((uint8_t *)hdr, len,
                                        "TrustedExecutionMonitor");

            if (sptm == txm) {
                continue;
            }
            info_report("vresearch101: %s at 0x%" HWADDR_PRIx
                        ", patching for KVM", sptm ? "SPTM" : "TXM",
                        ram_base + off);
            vr_kvm_patch_image(ram, ms->ram_size, hdr, len, false);
            if (sptm) {
                vr_kvm_patched_sptm = true;
            } else {
                vr_kvm_patched_txm = true;
            }
        }
    }

    g_clear_pointer(&vr_kvm_page_index, g_hash_table_destroy);
    if (vr_kvm_patched_sptm && vr_kvm_patched_txm && vr_kvm_patched_kernel) {
        kvm_arm_set_apple_sysreg_hook(NULL);
    } else {
        warn_report("vresearch101: at an Apple register write from 0x%" PRIx64
                    " found SPTM %d, TXM %d, kernelcache %d; still looking",
                    cpu_env(cs)->pc, vr_kvm_patched_sptm, vr_kvm_patched_txm,
                    vr_kvm_patched_kernel);
    }
}

/* Debug: prints the current vCPU's guest call stack (frame records) */
void vr_debug_guest_stack(const char *tag)
{
    CPUARMState *env;
    uint64_t fp, rec[2];

    if (current_cpu == NULL) {
        return;
    }
    env = cpu_env(current_cpu);
    kvm_enabled() ? kvm_cpu_synchronize_state(current_cpu) : (void)0;
    fprintf(stderr, "%s pc=0x%" PRIx64 " lr=0x%" PRIx64 "\n", tag, env->pc,
            env->xregs[30] & 0xffffffffffULL);
    fp = env->xregs[29];
    for (int i = 0; i < 24 && fp; i++) {
        if (cpu_memory_rw_debug(current_cpu, fp, rec, 16, false)) {
            break;
        }
        fprintf(stderr, "  frame %d ret=0x%" PRIx64 "\n", i,
                rec[1] & 0xffffffffffULL);
        fp = rec[0];
    }
}

static void create_sep(VResearchMachineState *vms)
{
    MachineState *ms = MACHINE(vms);
    g_autofree char *fname = NULL;
    Object *cpu;

    if (!vms->sep_rom) {
        return;
    }

    /* TCG sizes its per-vCPU contexts by maxcpus; the SEP core needs one */
    if (ms->smp.max_cpus <= ms->smp.cpus) {
        error_report("sep-rom needs a spare CPU slot for the SEP core: "
                     "use -smp %u,maxcpus=%u", ms->smp.cpus, ms->smp.cpus + 1);
        exit(1);
    }

    fname = qemu_find_file(QEMU_FILE_TYPE_BIOS, vms->sep_rom);
    if (!fname) {
        error_report("Could not find SEP ROM image '%s'", vms->sep_rom);
        exit(1);
    }

    memory_region_init(&vms->sep_mem, OBJECT(vms), "sep-memory", UINT64_MAX);
    memory_region_init_alias(&vms->sep_sys_alias, OBJECT(vms), "sep-system",
                             get_system_memory(), 0, UINT64_MAX);
    memory_region_add_subregion_overlap(&vms->sep_mem, 0,
                                        &vms->sep_sys_alias, -1);

    memory_region_init_rom(&vms->sep_rom_mr, NULL, "sep-rom",
                           SEP_ROM_SIZE, &error_fatal);
    if (load_image_mr(fname, &vms->sep_rom_mr) < 0) {
        error_report("Could not load SEP ROM image '%s'", vms->sep_rom);
        exit(1);
    }
    memory_region_add_subregion(&vms->sep_mem, SEP_ROM_BASE,
                                &vms->sep_rom_mr);

    memory_region_init_ram(&vms->sep_sram_mr, NULL, "sep-sram",
                           SEP_SRAM_SIZE, &error_fatal);
    memory_region_add_subregion(&vms->sep_mem, SEP_SRAM_BASE,
                                &vms->sep_sram_mr);
    memory_region_init_ram(&vms->sep_tz0_mr, NULL, "sep-tz0",
                           SEP_TZ0_SIZE, &error_fatal);
    memory_region_add_subregion(&vms->sep_mem, SEP_TZ0_BASE,
                                &vms->sep_tz0_mr);
    {
        /* SEP storage, backed by the VM bundle's SEPStorage */
        DeviceState *st = qdev_new(TYPE_VMAPPLE_SEP_STORAGE);
        BlockBackend *blk = blk_by_name("sep-storage");

        if (blk) {
            qdev_prop_set_drive(st, "drive", blk);
        } else {
            warn_report("No sep-storage drive; sepOS will panic in SEPD/VSTR");
        }
        object_property_set_link(OBJECT(st), "dma-memory",
                                 OBJECT(&vms->sep_mem), &error_fatal);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(st), &error_fatal);
        memory_region_add_subregion(&vms->sep_mem, SEP_VSTR_BASE,
                                    sysbus_mmio_get_region(
                                        SYS_BUS_DEVICE(st), 0));
        memory_region_init_ram(&vms->sep_vstd_mr, NULL, "sep-vstd",
                               SEP_VSTD_SIZE, &error_fatal);
        memory_region_add_subregion(&vms->sep_mem, SEP_VSTD_BASE,
                                    &vms->sep_vstd_mr);
    }
    {
        /*
         * sepOS maps a SEP-only device at 0x30220000 that this model does
         * not implement yet; log its accesses (-d unimp).
         */
        DeviceState *unimp = qdev_new(TYPE_UNIMPLEMENTED_DEVICE);

        qdev_prop_set_string(unimp, "name", "sep-dev-30220000");
        qdev_prop_set_uint64(unimp, "size", 0x10000);
        sysbus_realize_and_unref(SYS_BUS_DEVICE(unimp), &error_fatal);
        memory_region_add_subregion(&vms->sep_mem, 0x30220000,
                                    sysbus_mmio_get_region(
                                        SYS_BUS_DEVICE(unimp), 0));
    }
    memory_region_add_subregion(&vms->sep_mem, vms->memmap[VR_SEP].base,
                                sysbus_mmio_get_region(
                                    SYS_BUS_DEVICE(vms->vpiop), 1));

    cpu = object_new(ms->cpu_type);
    CPU(cpu)->cpu_index = ms->smp.cpus;
    /*
     * Affinity 0: the SEP is the only core on its private GIC, and sepOS
     * leaves IROUTER of its low SPIs (the mailbox's 0x34/0x35) at 0. PSCI
     * lookups by MPIDR still find AP core 0 first (it is created first).
     */
    object_property_set_int(cpu, "mp-affinity", 0, &error_fatal);
    if (object_property_find(cpu, "has_el3")) {
        object_property_set_bool(cpu, "has_el3", false, &error_fatal);
    }
    if (object_property_find(cpu, "has_el2")) {
        object_property_set_bool(cpu, "has_el2", false, &error_fatal);
    }
    object_property_set_uint(cpu, "rvbar", SEP_ROM_BASE, &error_fatal);
    object_property_set_uint(cpu, "cntfrq", VR_TIMEBASE_HZ, &error_fatal);
    object_property_set_link(cpu, "memory", OBJECT(&vms->sep_mem),
                             &error_abort);
    qdev_realize(DEVICE(cpu), NULL, &error_fatal);
    vms->sep_cpu = ARM_CPU(cpu);
    object_unref(cpu);
}

static int arm_gic_ppi_index(int cpu_nr, int ppi_index)
{
    return NUM_IRQS + cpu_nr * GIC_INTERNAL + ppi_index;
}

static void create_gic(VResearchMachineState *vms)
{
    MachineState *ms = MACHINE(vms);
    SysBusDevice *gicbusdev;
    QList *redist_region_count;
    unsigned int smp_cpus = ms->smp.cpus;
    uint32_t redist0_capacity, redist0_count;
    int i;

    vms->gic = qdev_new(gicv3_class_name());
    qdev_prop_set_uint32(vms->gic, "revision", 3);
    qdev_prop_set_uint32(vms->gic, "num-cpu", smp_cpus);
    /*
     * Note that the num-irq property counts both internal and external
     * interrupts; there are always 32 of the former (mandated by GIC spec).
     */
    qdev_prop_set_uint32(vms->gic, "num-irq", NUM_IRQS + 32);

    redist0_capacity = vms->memmap[VR_GIC_REDIST].size / GICV3_REDIST_SIZE;
    redist0_count = MIN(smp_cpus, redist0_capacity);

    redist_region_count = qlist_new();
    qlist_append_int(redist_region_count, redist0_count);
    qdev_prop_set_array(vms->gic, "redist-region-count", redist_region_count);
    gicbusdev = SYS_BUS_DEVICE(vms->gic);
    sysbus_realize_and_unref(gicbusdev, &error_fatal);
    sysbus_mmio_map(gicbusdev, 0, vms->memmap[VR_GIC_DIST].base);
    sysbus_mmio_map(gicbusdev, 1, vms->memmap[VR_GIC_REDIST].base);

    /*
     * Wire the outputs from each CPU's generic timer to the appropriate GIC
     * PPI inputs, and the GIC's IRQ/FIQ outputs to the CPU's inputs.
     */
    for (i = 0; i < smp_cpus; i++) {
        DeviceState *cpudev = DEVICE(qemu_get_cpu(i));

        /* Map the virt timer to PPI 27 */
        qdev_connect_gpio_out(cpudev, GTIMER_VIRT,
                              qdev_get_gpio_in(vms->gic,
                                               arm_gic_ppi_index(i, 27)));

        sysbus_connect_irq(gicbusdev, i, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
        /* XNU puts the timer PPIs in group 0, so they arrive as FIQs. */
        sysbus_connect_irq(gicbusdev, i + smp_cpus,
                           qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));
    }
}

/*
 * sepOS brings up its own GICv3 at the same physical addresses as the AP's
 * (distributor 0x10000000, redistributor 0x10010000) in the SEP's address
 * space, so give the SEP core a private one there.
 */
static void create_sep_gic(VResearchMachineState *vms)
{
    MachineState *ms = MACHINE(vms);
    DeviceState *cpudev = DEVICE(vms->sep_cpu);
    SysBusDevice *gicbusdev;
    QList *redist_region_count;
    static const int timer_ppi[] = {
        [GTIMER_PHYS] = 30, [GTIMER_VIRT] = 27,
        [GTIMER_HYP] = 26, [GTIMER_SEC] = 29,
    };

    if (!vms->sep_cpu) {
        return;
    }
    vms->sep_gic = qdev_new(gicv3_class_name());
    qdev_prop_set_uint32(vms->sep_gic, "revision", 3);
    qdev_prop_set_uint32(vms->sep_gic, "num-cpu", 1);
    qdev_prop_set_uint32(vms->sep_gic, "first-cpu-index", ms->smp.cpus);
    qdev_prop_set_uint32(vms->sep_gic, "num-irq", NUM_IRQS + 32);
    redist_region_count = qlist_new();
    qlist_append_int(redist_region_count, 1);
    qdev_prop_set_array(vms->sep_gic, "redist-region-count",
                        redist_region_count);
    gicbusdev = SYS_BUS_DEVICE(vms->sep_gic);
    sysbus_realize_and_unref(gicbusdev, &error_fatal);
    memory_region_add_subregion(&vms->sep_mem, vms->memmap[VR_GIC_DIST].base,
                                sysbus_mmio_get_region(gicbusdev, 0));
    memory_region_add_subregion(&vms->sep_mem, vms->memmap[VR_GIC_REDIST].base,
                                sysbus_mmio_get_region(gicbusdev, 1));

    for (int t = 0; t < ARRAY_SIZE(timer_ppi); t++) {
        qdev_connect_gpio_out(cpudev, t,
                              qdev_get_gpio_in(vms->sep_gic,
                                               arm_gic_ppi_index(0,
                                                                 timer_ppi[t])));
    }
    sysbus_connect_irq(gicbusdev, 0, qdev_get_gpio_in(cpudev, ARM_CPU_IRQ));
    sysbus_connect_irq(gicbusdev, 1, qdev_get_gpio_in(cpudev, ARM_CPU_FIQ));

    /* sepOS enables the mailbox's INTIDs 0x34/0x35 on its own GIC too */
    sysbus_connect_irq(SYS_BUS_DEVICE(vms->vpiop), 2,
                       qdev_get_gpio_in(vms->sep_gic, vms->irqmap[VR_SEP]));
    sysbus_connect_irq(SYS_BUS_DEVICE(vms->vpiop), 3,
                       qdev_get_gpio_in(vms->sep_gic,
                                        vms->irqmap[VR_SEP] + 1));
}

static void create_gic_msi(VResearchMachineState *vms)
{
    const uint32_t base_spi = 32;
    const uint32_t num_spi = 64;
    DeviceState *dev = qdev_new("arm-gicv2m");

    qdev_prop_set_uint32(dev, "base-spi", base_spi);
    qdev_prop_set_uint32(dev, "num-spi", num_spi);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);
    sysbus_mmio_map(SYS_BUS_DEVICE(dev), 0, vms->memmap[VR_GIC_MSI].base);
    for (uint32_t i = 0; i < num_spi; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), i,
                           qdev_get_gpio_in(vms->gic, base_spi + i));
    }
}

static void create_uart(const VResearchMachineState *vms, MemoryRegion *mem,
                        Chardev *chr)
{
    hwaddr base = vms->memmap[VR_UART].base;
    int irq = vms->irqmap[VR_UART];
    DeviceState *dev = qdev_new(TYPE_PL011);
    SysBusDevice *s = SYS_BUS_DEVICE(dev);

    qdev_prop_set_chr(dev, "chardev", chr);
    sysbus_realize_and_unref(s, &error_fatal);
    memory_region_add_subregion(mem, base, sysbus_mmio_get_region(s, 0));
    sysbus_connect_irq(s, 0, qdev_get_gpio_in(vms->gic, irq));
}

static void create_rtc(const VResearchMachineState *vms)
{
    hwaddr base = vms->memmap[VR_RTC].base;
    int irq = vms->irqmap[VR_RTC];

    sysbus_create_simple("pl031", base, qdev_get_gpio_in(vms->gic, irq));
}

static void vresearch_powerdown_req(Notifier *n, void *opaque)
{
    VResearchMachineState *vms = container_of(n, VResearchMachineState,
                                              powerdown_notifier);

    /* GPIO pin 3 is the power button (pl061-buttons, VMA1_BUTTONS) */
    qemu_set_irq(qdev_get_gpio_in(vms->gpio_key, 0), 1);
}

static void create_gpio_devices(VResearchMachineState *vms, MemoryRegion *mem)
{
    DeviceState *pl061_dev;
    hwaddr base = vms->memmap[VR_GPIO].base;
    int irq = vms->irqmap[VR_GPIO];
    SysBusDevice *s;

    pl061_dev = qdev_new("pl061");
    /* Pull lines down to 0 if not driven by the PL061 */
    qdev_prop_set_uint32(pl061_dev, "pullups", 0);
    qdev_prop_set_uint32(pl061_dev, "pulldowns", 0xff);
    s = SYS_BUS_DEVICE(pl061_dev);
    sysbus_realize_and_unref(s, &error_fatal);
    memory_region_add_subregion(mem, base, sysbus_mmio_get_region(s, 0));
    sysbus_connect_irq(s, 0, qdev_get_gpio_in(vms->gic, irq));
    vms->gpio_key = sysbus_create_simple("gpio-key", -1,
                                         qdev_get_gpio_in(pl061_dev, 3));
}

static void vresearch_firmware_init(VResearchMachineState *vms,
                                    MemoryRegion *sysmem)
{
    hwaddr size = vms->memmap[VR_FIRMWARE].size;
    hwaddr base = vms->memmap[VR_FIRMWARE].base;
    const char *bios_name = MACHINE(vms)->firmware;
    g_autofree char *fname = NULL;
    int image_size;

    if (!bios_name) {
        error_report("No firmware specified (-bios AVPBooter.vresearch1.bin)");
        exit(1);
    }

    fname = qemu_find_file(QEMU_FILE_TYPE_BIOS, bios_name);
    if (!fname) {
        error_report("Could not find ROM image '%s'", bios_name);
        exit(1);
    }

    memory_region_init_ram(&vms->fw_mr, NULL, "firmware", size, &error_fatal);
    image_size = load_image_mr(fname, &vms->fw_mr);
    if (image_size < 0) {
        error_report("Could not load ROM image '%s'", bios_name);
        exit(1);
    }

    memory_region_add_subregion(sysmem, base, &vms->fw_mr);

    memory_region_init_ram(&vms->scratch_mr, NULL, "avp-scratch",
                           vms->memmap[VR_SCRATCH].size, &error_fatal);
    memory_region_add_subregion(sysmem, vms->memmap[VR_SCRATCH].base,
                                &vms->scratch_mr);
}

static void create_pcie(VResearchMachineState *vms)
{
    hwaddr base_mmio = vms->memmap[VR_PCIE_MMIO].base;
    hwaddr size_mmio = vms->memmap[VR_PCIE_MMIO].size;
    hwaddr base_ecam = vms->memmap[VR_PCIE_ECAM].base;
    hwaddr size_ecam = vms->memmap[VR_PCIE_ECAM].size;
    int irq = vms->irqmap[VR_PCIE];
    MemoryRegion *mmio_alias;
    MemoryRegion *mmio_reg;
    MemoryRegion *ecam_reg;
    DeviceState *dev;
    PCIHostState *pci;
    int i;

    dev = qdev_new(TYPE_GPEX_HOST);
    qdev_prop_set_uint32(dev, "num-irqs", GPEX_NUM_IRQS);
    sysbus_realize_and_unref(SYS_BUS_DEVICE(dev), &error_fatal);

    /* Map only the first size_ecam bytes of ECAM space */
    ecam_reg = sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 0);
    memory_region_init_alias(&vms->ecam_alias, OBJECT(dev), "pcie-ecam",
                             ecam_reg, 0, size_ecam);
    memory_region_add_subregion(get_system_memory(), base_ecam,
                                &vms->ecam_alias);

    /* PCI MMIO window is identity mapped at [0x50000000-0x6fff0000] */
    mmio_alias = g_new0(MemoryRegion, 1);
    mmio_reg = sysbus_mmio_get_region(SYS_BUS_DEVICE(dev), 1);
    memory_region_init_alias(mmio_alias, OBJECT(dev), "pcie-mmio",
                             mmio_reg, base_mmio, size_mmio);
    memory_region_add_subregion(get_system_memory(), base_mmio, mmio_alias);

    for (i = 0; i < GPEX_NUM_IRQS; i++) {
        sysbus_connect_irq(SYS_BUS_DEVICE(dev), i,
                           qdev_get_gpio_in(vms->gic, irq + i));
        gpex_set_irq_num(GPEX_HOST(dev), i, irq + i);
    }

    pci = PCI_HOST_BRIDGE(dev);
    vms->bus = pci->bus;
    assert(vms->bus);

    /* RestoreOS switches to the Apple VirtIO PCI transport for USB device
     * mode; AVPBooter and iBoot continue using the backdoor MMIO slot above.
     */
    dev = qdev_new(TYPE_VMAPPLE_VUSB_PCI);
    object_property_set_link(OBJECT(dev), "vusb", OBJECT(vms->vusb),
                             &error_fatal);
    qdev_realize_and_unref(dev, BUS(vms->bus), &error_fatal);

    while ((dev = qemu_create_nic_device("virtio-net-pci", true, NULL))) {
        qdev_realize_and_unref(dev, BUS(vms->bus), &error_fatal);
    }

    if (defaults_enabled()) {
        DeviceState *usb_controller = qdev_new(TYPE_QEMU_XHCI);
        USBBus *usb_bus;

        qdev_realize_and_unref(usb_controller, BUS(pci->bus), &error_fatal);
        usb_bus = USB_BUS(object_resolve_type_unambiguous(TYPE_USB_BUS,
                                                          &error_fatal));
        USBDevice *usb, *hub;

        usb = USB_DEVICE(qdev_new("usb-kbd"));
        qdev_prop_set_string(DEVICE(usb), "port", "1");
        usb_realize_and_unref(usb, usb_bus, &error_fatal);

        /*
         * Keep the keyboard on root port 1. Put the touchscreen on a
         * non-removable downstream port of a hub on root port 2: iOS
         * enumerates the HID digitizer only when it is behind this hub.
         * The USB HID path delivers pointer/touch reports, but does not set
         * IOHID's Built-In property; backboardd may still reject it as an
         * external pointing device (the VZ VirtIO HID bridge remains the
         * eventual native-input implementation).
         */
        hub = USB_DEVICE(qdev_new("usb-hub"));
        qdev_prop_set_string(DEVICE(hub), "port", "2");
        qdev_prop_set_uint32(DEVICE(hub), "nonremovable", 1);
        usb_realize_and_unref(hub, usb_bus, &error_fatal);

        usb = USB_DEVICE(qdev_new("usb-touchscreen"));
        qdev_prop_set_string(DEVICE(usb), "port", "2.1");
        usb_realize_and_unref(usb, usb_bus, &error_fatal);

    }
}

static void create_root_virtio_blk(VResearchMachineState *vms)
{
    BlockBackend *blk = blk_by_name("root-pci");
    DeviceState *dev;

    if (!blk) {
        warn_report("No root-pci block backend; the guest will not see its root disk");
        return;
    }

    dev = qdev_new(TYPE_VMAPPLE_VIRTIO_BLK_PCI);
    qdev_prop_set_drive(dev, "drive", blk);
    qdev_prop_set_enum(dev, "variant", VM_APPLE_VIRTIO_BLK_VARIANT_ROOT);
    qdev_realize_and_unref(dev, BUS(vms->bus), &error_fatal);
}

/*
 * Virtualization.framework attaches the auxiliary storage (the -pflash
 * nvram.bin: firmware plus iBoot's two 512 KiB NVRAM banks at 0xa04000 and
 * 0xa84000) as a second "aux" virtio-blk device.  The RestoreOS's
 * AppleVirtIOStorage creates its IONVRAM service from that role, so without it
 * restored waits forever for the nvram service.
 */
static void create_aux_virtio_blk(VResearchMachineState *vms)
{
    BlockBackend *blk = blk_by_name("aux-pci");
    DeviceState *dev;

    if (!blk) {
        warn_report("No aux-pci block backend; the guest will not see its NVRAM");
        return;
    }

    dev = qdev_new(TYPE_VMAPPLE_VIRTIO_BLK_PCI);
    qdev_prop_set_drive(dev, "drive", blk);
    qdev_prop_set_enum(dev, "variant", VM_APPLE_VIRTIO_BLK_VARIANT_AUX);
    qdev_realize_and_unref(dev, BUS(vms->bus), &error_fatal);
}

static void vresearch_reset(void *opaque)
{
    VResearchMachineState *vms = opaque;

    cpu_set_pc(first_cpu, vms->memmap[VR_FIRMWARE].base);
    if (vms->sep_cpu) {
        cpu_set_pc(CPU(vms->sep_cpu), SEP_ROM_BASE);
    }
}

static void mach_vresearch_init(MachineState *machine)
{
    VResearchMachineState *vms = VRESEARCH_MACHINE(machine);
    MachineClass *mc = MACHINE_GET_CLASS(machine);
    const CPUArchIdList *possible_cpus;
    MemoryRegion *sysmem = get_system_memory();
    unsigned int smp_cpus = machine->smp.cpus;
    int n;

    vms->memmap = memmap;
    machine->usb = true;

    possible_cpus = mc->possible_cpu_arch_ids(machine);
    assert(possible_cpus->len == machine->smp.max_cpus);
    for (n = 0; n < possible_cpus->len && n < smp_cpus; n++) {
        Object *cpu = object_new(possible_cpus->cpus[n].type);
        CPUState *cs = CPU(cpu);

        object_property_set_int(cpu, "mp-affinity",
                                possible_cpus->cpus[n].arch_id, &error_fatal);
        cs->cpu_index = n;

        numa_cpu_pre_plug(&possible_cpus->cpus[cs->cpu_index], DEVICE(cpu),
                          &error_fatal);

        /* Virtualization.framework guests run at EL1 with PSCI over HVC */
        if (object_property_find(cpu, "has_el3")) {
            object_property_set_bool(cpu, "has_el3", false, &error_fatal);
        }
        if (object_property_find(cpu, "has_el2")) {
            object_property_set_bool(cpu, "has_el2", false, &error_fatal);
        }
        object_property_set_int(cpu, "psci-conduit", QEMU_PSCI_CONDUIT_HVC,
                                &error_fatal);
        /* The ADT's timebase-frequency; sepOS asserts CNTFRQ == 24 MHz */
        object_property_set_uint(cpu, "cntfrq", VR_TIMEBASE_HZ, &error_fatal);

        /* Secondary CPUs start in PSCI powered-down state */
        if (n > 0) {
            object_property_set_bool(cpu, "start-powered-off", true,
                                     &error_fatal);
        }

        object_property_set_link(cpu, "memory", OBJECT(sysmem), &error_abort);
        /* SPTM and TXM run in GXF guarded levels and program SPRR */
        apple_gxf_define_cpregs(ARM_CPU(cpu));
        apple_gxf_define_m1_gl_cpregs(ARM_CPU(cpu));
        /*
         * The M1-style SPRR layout. SPTM enables SPRR before it writes the
         * EL1 table, so the table must allow its own code at reset; start it
         * at the value SPTM programs (and later checks).
         */
        ARM_CPU(cpu)->env.sprr_cfg.unified_perms = true;
        ARM_CPU(cpu)->env.sprr_cfg.el1_perm_reset = 0x2020a52a302abaf5ULL;
        qdev_realize(DEVICE(cpu), NULL, &error_fatal);
        apple_gxf_define_m1_override_cpregs(ARM_CPU(cpu));
        define_impdef_sink(ARM_CPU(cpu));
        object_unref(cpu);
    }

    memory_region_add_subregion(sysmem, vms->memmap[VR_MEM].base,
                                machine->ram);
    if (kvm_enabled()) {
        /*
         * Apple's boot code maps DMA buffers non-cacheable, and an M1 host
         * has no stage-2 forced write-back: keep QEMU's accesses to guest RAM
         * coherent with it.
         */
        qemu_guest_ram_noncoherent = true;
        /* Its SPTM and TXM name the GL1 registers the M1 way */
        apple_virt_m1_gl_names = true;
        vr_kvm_machine = vms;
        kvm_arm_set_apple_sysreg_hook(vr_kvm_patch_images);
    }

    create_gic(vms);
    create_gic_msi(vms);
    create_bdif(vms);
    create_pvpanic(vms);
    vmstate_register(NULL, 0, &vmstate_impdef, impdef_val);
    create_aes(vms);
    /*
     * Before the firmware, scratch and cfg RAM are mapped: apple-gfx hands the
     * library the guest RAM present at realize, which on Linux must all be
     * shared file mappings (-machine memory-backend= a memfd backend with
     * share=on), and those small anonymous regions are not.
     */
    create_gfx(vms);
    create_avp_rtc(vms);
    create_avp_stubs(vms);
    create_vpiop(vms);
    create_uart(vms, sysmem, serial_hd(0));
    create_rtc(vms);
    create_pcie(vms);
    create_root_virtio_blk(vms);
    create_aux_virtio_blk(vms);
    create_gpio_devices(vms, sysmem);

    vresearch_firmware_init(vms, sysmem);
    create_sep(vms);
    create_sep_gic(vms);
    create_cfg(vms);

    if (kvm_enabled()) {
        CPUState *cs;

        /* KVM refuses to run a vCPU whose PMU was requested but never set up */
        CPU_FOREACH(cs) {
            kvm_arm_pmu_init(ARM_CPU(cs));
        }
    }

    vms->powerdown_notifier.notify = vresearch_powerdown_req;
    qemu_register_powerdown_notifier(&vms->powerdown_notifier);

    vms->bootinfo.ram_size = machine->ram_size;
    vms->bootinfo.board_id = -1;
    vms->bootinfo.loader_start = vms->memmap[VR_MEM].base;
    vms->bootinfo.skip_dtb_autoload = true;
    vms->bootinfo.firmware_loaded = true;
    arm_load_kernel(ARM_CPU(first_cpu), machine, &vms->bootinfo);

    qemu_register_reset(vresearch_reset, vms);
}

static CpuInstanceProperties
vresearch_cpu_index_to_props(MachineState *ms, unsigned cpu_index)
{
    MachineClass *mc = MACHINE_GET_CLASS(ms);
    const CPUArchIdList *possible_cpus = mc->possible_cpu_arch_ids(ms);

    assert(cpu_index < possible_cpus->len);
    return possible_cpus->cpus[cpu_index].props;
}

static int64_t vresearch_get_default_cpu_node_id(const MachineState *ms,
                                                 int idx)
{
    return idx % ms->numa_state->num_nodes;
}

static const CPUArchIdList *vresearch_possible_cpu_arch_ids(MachineState *ms)
{
    unsigned int max_cpus = ms->smp.max_cpus;
    int n;

    if (ms->possible_cpus) {
        assert(ms->possible_cpus->len == max_cpus);
        return ms->possible_cpus;
    }

    ms->possible_cpus = g_malloc0(sizeof(CPUArchIdList) +
                                  sizeof(CPUArchId) * max_cpus);
    ms->possible_cpus->len = max_cpus;
    for (n = 0; n < ms->possible_cpus->len; n++) {
        ms->possible_cpus->cpus[n].type = ms->cpu_type;
        ms->possible_cpus->cpus[n].arch_id =
            arm_build_mp_affinity(n, GICV3_TARGETLIST_BITS);
        ms->possible_cpus->cpus[n].props.has_thread_id = true;
        ms->possible_cpus->cpus[n].props.thread_id = n;
    }
    return ms->possible_cpus;
}

static GlobalProperty vresearch_compat_defaults[] = {
    { TYPE_VIRTIO_PCI, "disable-legacy", "on" },
    /* Same XHCI interrupter workaround as vmapple (no MSI(-X) support) */
    { TYPE_XHCI_PCI, "conditional-intr-mapping", "on" },
};

static char *vresearch_get_gfx_device(Object *obj, Error **errp)
{
    return g_strdup(VRESEARCH_MACHINE(obj)->gfx_device);
}

static void vresearch_set_gfx_device(Object *obj, const char *value,
                                     Error **errp)
{
    VResearchMachineState *vms = VRESEARCH_MACHINE(obj);

    g_free(vms->gfx_device);
    vms->gfx_device = g_strdup(value);
}

static char *vresearch_get_gfx_modes(Object *obj, Error **errp)
{
    return g_strdup(VRESEARCH_MACHINE(obj)->gfx_modes);
}

static void vresearch_set_gfx_modes(Object *obj, const char *value,
                                    Error **errp)
{
    VResearchMachineState *vms = VRESEARCH_MACHINE(obj);

    g_free(vms->gfx_modes);
    vms->gfx_modes = g_strdup(value);
}

static char *vresearch_get_sep_rom(Object *obj, Error **errp)
{
    return g_strdup(VRESEARCH_MACHINE(obj)->sep_rom);
}

static void vresearch_set_sep_rom(Object *obj, const char *value, Error **errp)
{
    VResearchMachineState *vms = VRESEARCH_MACHINE(obj);

    g_free(vms->sep_rom);
    vms->sep_rom = g_strdup(value);
}

static char *vresearch_get_serial(Object *obj, Error **errp)
{
    return g_strdup(VRESEARCH_MACHINE(obj)->serial);
}

static void vresearch_set_serial(Object *obj, const char *value, Error **errp)
{
    VResearchMachineState *vms = VRESEARCH_MACHINE(obj);

    g_free(vms->serial);
    vms->serial = g_strdup(value);
}

/*
 * The largest IPA space KVM offers: GXF/PAC emulation keeps its shadow page
 * tables and its TLB flush stub at the top of it (apple_virt_set_ops()).
 */
static int vresearch_kvm_type(MachineState *ms, const char *type_str)
{
    bool fixed_ipa;
    int ipa = kvm_arm_get_max_vm_ipa_size(ms, &fixed_ipa);

    return fixed_ipa ? 0 : ipa;   /* KVM_VM_TYPE_ARM_IPA_SIZE(ipa), as hw/arm/virt.c: the macro is undefined without CONFIG_KVM */
}

static void vresearch_machine_class_init(ObjectClass *oc, const void *data)
{
    MachineClass *mc = MACHINE_CLASS(oc);

    mc->init = mach_vresearch_init;
    mc->max_cpus = 32;
    mc->block_default_type = IF_VIRTIO;
    mc->no_cdrom = 1;
    mc->pci_allow_0_address = true;
    /*
     * QEMU's target page size. XNU, SPTM and iOS userland use the 16 KiB
     * translation granule, so 16 KiB target pages (VPHONE_TARGET_PAGE_BITS=14)
     * need one softmmu TLB fill and page walk per guest page instead of four.
     * The size is fixed in qemu_create_machine() before machine properties
     * are applied, hence an environment variable. A guest mapping smaller
     * than the target page still works: cputlb re-walks it on every access.
     */
    mc->minimum_page_bits = 12;
    {
        const char *pb = getenv("VPHONE_TARGET_PAGE_BITS");

        if (pb && *pb) {
            int bits = atoi(pb);

            if (bits >= 12 && bits <= 16) {
                mc->minimum_page_bits = bits;
            } else {
                error_report("VPHONE_TARGET_PAGE_BITS=%s ignored (12..16)", pb);
            }
        }
    }
    mc->possible_cpu_arch_ids = vresearch_possible_cpu_arch_ids;
    mc->cpu_index_to_instance_props = vresearch_cpu_index_to_props;
    mc->default_cpu_type = ARM_CPU_TYPE_NAME("apple-gxf");
    /* Under KVM: GXF/SPRR and PAC emulation, both GICs in QEMU */
    mc->kvm_apple_virt = true;
    mc->kvm_type = vresearch_kvm_type;
    mc->get_default_cpu_node_id = vresearch_get_default_cpu_node_id;
    mc->default_ram_id = "mach-vresearch101.ram";
    mc->default_ram_size = 8 * GiB;
    mc->default_cpus = 8;
    mc->desc = "Apple vresearch101 research VM (vphone600)";

    compat_props_add(mc->compat_props, vresearch_compat_defaults,
                     G_N_ELEMENTS(vresearch_compat_defaults));

    object_class_property_add_str(oc, "gfx-device", vresearch_get_gfx_device,
                                  vresearch_set_gfx_device);
    object_class_property_set_description(oc, "gfx-device",
        "Paravirtual GPU device type (apple-gfx-mmio, or none)");
    object_class_property_add_str(oc, "gfx-modes", vresearch_get_gfx_modes,
                                  vresearch_set_gfx_modes);
    object_class_property_set_description(oc, "gfx-modes",
        "The GPU's display modes, '/'-separated, e.g. 1290x2796@60");
    object_class_property_add_str(oc, "serial", vresearch_get_serial,
                                  vresearch_set_serial);
    object_class_property_set_description(oc, "serial",
        "Serial number reported to the guest (the Mac VM's, for a copied VM)");
    object_class_property_add_str(oc, "sep-rom", vresearch_get_sep_rom,
                                  vresearch_set_sep_rom);
    object_class_property_set_description(oc, "sep-rom",
        "SEP boot ROM (AVPSEPBooter.vresearch1.bin); no SEP core without it");
}

static void vresearch_instance_init(Object *obj)
{
    VResearchMachineState *vms = VRESEARCH_MACHINE(obj);

    vms->irqmap = irqmap;
    vms->gfx_device = g_strdup("none");

    object_property_add_uint64_ptr(obj, "ecid", &vms->ecid,
                                   OBJ_PROP_FLAG_READWRITE);
    object_property_set_description(obj, "ecid",
        "Chip ECID (VZMacMachineIdentifier ECID; binds IMG4 tickets)");
}

static const TypeInfo vresearch_machine_info = {
    .name          = TYPE_VRESEARCH_MACHINE,
    .parent        = TYPE_MACHINE,
    .instance_size = sizeof(VResearchMachineState),
    .class_init    = vresearch_machine_class_init,
    .instance_init = vresearch_instance_init,
};

static void vresearch_machine_init(void)
{
    type_register_static(&vresearch_machine_info);
}
type_init(vresearch_machine_init);
