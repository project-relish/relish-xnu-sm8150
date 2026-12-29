/*
 * Hotdogg SDX55 modem PCIe RC1 bring-up, stage 1.
 *
 * The driver is inert unless the ADT's /sweet-board says hotdogg and
 * sweetpcie1 is not set to 0. It powers PCIe1, applies the live-DT PHY
 * sequence, trains RC1 and reads endpoint config space. It also pulses
 * hotdogg's PM8150L GPIO9 modem reset and raises AP2MDM status before PERST.
 * No firmware or device-specific identifiers are embedded in this file.
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/conf.h>
#include <sys/uio.h>
#include <sys/uio_internal.h>
#include <sys/sysctl.h>
#include <sys/random.h>
#include <sys/ioccom.h>
#include <sys/ioccom.h>
#include <miscfs/devfs/devfs.h>
#include <kern/kalloc.h>
#include <kern/locks.h>
#include <arm/caches_internal.h>
#include <arm/memory_types.h>
#include <vm/memory_types.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <pexpert/device_tree.h>
#include "sweet_spmi.h"
#include "sweet_board.h"

extern void delay(int);
extern vm_offset_t io_map(vm_map_offset_t, vm_size_t, unsigned int, vm_prot_t, bool);
extern int sweet_rpmh_write(const char *, unsigned, const uint32_t *, const uint32_t *);
extern int sweet_cmd_db_aux(const char *, uint16_t *, unsigned, unsigned *);
extern void sweet_log_sync(uint32_t);
void sweet_pcie1_start(void);

#define PCIE1_GCC_PA       0x00100000u
#define PCIE1_GCC_SIZE     0x00090000u
#define PCIE1_PARF_PA      0x01c08000u
#define PCIE1_PARF_SIZE    0x00004000u
#define PCIE1_PHY_PA       0x01c0e000u
#define PCIE1_PHY_SIZE     0x00002000u
#define PCIE1_DM_PA        0x40000000u
#define PCIE1_DM_SIZE      0x00001000u
#define PCIE1_ELBI_PA      0x40000f20u
#define PCIE1_ELBI_SIZE    0x00000100u
#define PCIE1_IATU_PA      0x40001000u
#define PCIE1_IATU_SIZE    0x00001000u
#define PCIE1_CONF_PA      0x40100000u
#define PCIE1_CONF_SIZE    0x00001000u
/* Live-DT PCIe1 ranges: MEM child/CPU 0x40300000, size 0x1fd00000. */
#define PCIE1_MEM_PA       0x40300000u
#define PCIE1_MEM_SIZE     0x1fd00000u
#define PCIE1_IATU_REGION_MEM 0x200u
#define PCIE1_MHI_MAP_SIZE  0x00010000u
#define PCIE1_TLMM_NORTH_PA   0x03900000u
#define PCIE1_TLMM_NORTH_SIZE (105u * 0x1000u)
#define PCIE1_TLMM_SOUTH_PA   0x03d00000u
#define PCIE1_TLMM_SOUTH_SIZE (143u * 0x1000u)
#define PCIE1_GDSCR        0x0008d004u
#define PCIE1_GCC_EN2      0x00052004u
#define PCIE1_GCC_EN2_MASK (0x3fu << 25) /* slv-q2a, slv, mstr, cfg, aux, pipe */
#define PCIE1_PHY_STATUS   0x00000a14u
#define PCIE1_PARF_BDF_TO_SID_TABLE_N 0x2000u
#define PCIE1_PARF_BDF_TO_SID_CFG 0x2c00u
#define PCIE1_BDF_TO_SID_BYPASS (1u << 0)
#define PCIE1_BDF_TO_SID_TABLE_SIZE 256u
#define PCIE1_QCOM_PCIE_CRC8_POLYNOMIAL 0x07u
#define PCIE1_ELBI_STATUS  0x08u
#define PCIE1_XMLH_LINK_UP (1u << 10)
#define PCIE1_DBI_LINK_UP  (1u << 29)
#define PCIE1_PERST        102u
#define PCIE1_CLKREQ       103u
#define PCIE1_WAKE         104u
#define PCIE1_AP2MDM_STATUS 135u
#define PCIE1_AP2MDM_ERRFATAL 141u
#define PCIE1_MDM2AP_STATUS 142u
#define PCIE1_MDM2AP_ERRFATAL 53u
#define PCIE1_PMIC_SID     4u
#define PCIE1_PMIC_GPIO9_BASE 0xc800u
#define PCIE1_GPIO_CFG(n)  ((uint32_t)(n) * 0x1000u)
#define PCIE1_GPIO_IO(n)   (PCIE1_GPIO_CFG(n) + 4u)
#define PCIE1_IATU_CTRL1   0x00u
#define PCIE1_IATU_CTRL2   0x04u
#define PCIE1_IATU_LBAR    0x08u
#define PCIE1_IATU_UBAR    0x0cu
#define PCIE1_IATU_LAR     0x10u
#define PCIE1_IATU_LTAR    0x14u
#define PCIE1_IATU_UTAR    0x18u
#define PCIE1_IATU_ENABLE  (1u << 31)
#define PCIE1_CFG0         0x04u
#define PCIE1_CFG_MEM      0x00u
#define PCIE1_CFG_BUSNUM   0x18u
#define PCIE1_CFG_IOWIN    0x1cu
#define PCIE1_CFG_MEMWIN   0x20u
#define PCIE1_CFG_PREFWIN  0x24u
#define PCIE1_CFG_PREFBASE_UPPER 0x28u
#define PCIE1_CFG_PREFLIMIT_UPPER 0x2cu
#define PCIE1_CFG_IO_UPPER 0x30u
#define PCIE1_CFG_BAR0     0x10u
#define PCIE1_CFG_COMMAND  0x04u
#define PCIE1_CMD_MEMORY   (1u << 1)
#define PCIE1_CMD_MASTER   (1u << 2)
#define PCIE1_MHI_GLOBAL   0u
#define PCIE1_MHI_MHIVER   0x08u
#define PCIE1_MHI_MHICFG   0x10u
#define PCIE1_MHI_BHIOFF   0x28u
#define PCIE1_MHI_BHIEOFF  0x2cu
#define PCIE1_MHI_STATUS   0x48u
#define PCIE1_MHI_CHDBOFF  0x18u
#define PCIE1_MHI_ERDBOFF  0x20u
#define PCIE1_MHI_CTRL     0x38u
#define PCIE1_MHI_CCABAP_LO 0x58u
#define PCIE1_MHI_CCABAP_HI 0x5cu
#define PCIE1_MHI_ECABAP_LO 0x60u
#define PCIE1_MHI_ECABAP_HI 0x64u
#define PCIE1_MHI_CRCBAP_LO 0x68u
#define PCIE1_MHI_CRCBAP_HI 0x6cu
#define PCIE1_MHI_CTRLBASE_LO 0x80u
#define PCIE1_MHI_CTRLBASE_HI 0x84u
#define PCIE1_MHI_CTRLLIMIT_LO 0x88u
#define PCIE1_MHI_CTRLLIMIT_HI 0x8cu
#define PCIE1_MHI_DATABASE_LO 0x98u
#define PCIE1_MHI_DATABASE_HI 0x9cu
#define PCIE1_MHI_DATALIMIT_LO 0xa0u
#define PCIE1_MHI_DATALIMIT_HI 0xa4u
#define PCIE1_MHI_CRDB 0x70u
#define PCIE1_MHI_READY 1u
#define PCIE1_MHI_NER_SHIFT 16u
#define PCIE1_MHI_NER_MASK (0xffu << PCIE1_MHI_NER_SHIFT)
#define PCIE1_MHI_DB_BRST_DISABLE 2u
#define PCIE1_MHI_ER_TYPE_VALID 1u
#define PCIE1_MHI_CTRL_RESET (1u << 1)
#define PCIE1_MHI_STATE_SHIFT 8u
#define PCIE1_MHI_STATE_MASK (0xffu << PCIE1_MHI_STATE_SHIFT)
#define PCIE1_MHI_STATE_M0 2u
#define PCIE1_MHI_STATE_M3 5u           /* 3 is M1 and 4 M2, which only the device enters (relish88-90 asked for 3) */
#define PCIE1_MHI_EE_SBL 1u
#define PCIE1_MHI_MAX_CHANNELS 128u
#define PCIE1_MHI_EVENT_RINGS 2u
#define PCIE1_MHI_CTRL_EVENT_RING 0u
#define PCIE1_MHI_SAHARA_EVENT_RING 1u
#define PCIE1_MHI_RING_ENTRIES 32u
#define PCIE1_MHI_EVENT_ENTRIES 128u
/* relish86: a TRE's length has 16 bits: 65536 was 0 to the SDX55 ("bad TRE", completion 17). 0x8000 as its DT (mhi,buffer-len) */
#define PCIE1_MHI_PACKET_MAX 0x8000u
#define PCIE1_MHI_EVT_STATE 0x20u
#define PCIE1_MHI_EVT_CMD 0x21u
#define PCIE1_MHI_EVT_XFER 0x22u
#define PCIE1_MHI_EVT_EE 0x40u
#define PCIE1_MHI_CMD_START 0x12u
#define PCIE1_MHI_XFER_TYPE 2u
#define PCIE1_SAHARA_IOCTL_STATUS _IOR('M', 1, uint32_t)
#define PCIE1_BHI_IMGADDR_LOW  0x08u
#define PCIE1_BHI_IMGADDR_HIGH 0x0cu
#define PCIE1_BHI_IMGSIZE      0x10u
#define PCIE1_BHI_IMGTXDB      0x18u
#define PCIE1_BHI_EXECENV      0x28u
#define PCIE1_BHI_STATUS       0x2cu
#define PCIE1_BHI_ERRCODE      0x30u
#define PCIE1_BHI_ERRDBG1      0x34u
#define PCIE1_BHI_ERRDBG2      0x38u
#define PCIE1_BHI_ERRDBG3      0x3cu
#define PCIE1_BHI_STATUS_MASK  0xc0000000u
#define PCIE1_BHI_STATUS_SUCCESS 0x80000000u
#define PCIE1_BHI_STATUS_ERROR   0xc0000000u
#define PCIE1_BHI_SEQ_MASK     0x3fffffffu
#define PCIE1_BHI_EE_PBL       0u
/*
 * Hotdogg's XNU RAM window starts at 4 GiB, but its SDX55 MHI DMA aperture is
 * 32-bit. Reserve the first 64 MiB of low DDR for MHI: BHI uses the first
 * 2 MiB for the SBL image; stage 2b owns the rest for rings and Sahara buffers.
 * This region is excluded from the GPU pool in mkadt.py / sweet_gpu.c.
 */
#define PCIE1_MHI_POOL_PA      0xc0000000ull
#define PCIE1_MHI_POOL_SIZE    0x04000000ull
#define PCIE1_SBL_MAX          (2u * 1024u * 1024u)
#define PCIE1_STAGE2B_POOL_PA  (PCIE1_MHI_POOL_PA + PCIE1_SBL_MAX)
#define PCIE1_STAGE2B_POOL_SIZE (PCIE1_MHI_POOL_SIZE - PCIE1_SBL_MAX)
#define PCIE1_SBL_TIMEOUT_MS   60000u

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);

struct pcie_phy_triplet { uint16_t offset; uint8_t value; uint8_t delay_us; };

static const struct pcie_phy_triplet pcie_phy_sequence[] = {
    { 0x0a40, 0x03, 0 },
    { 0x0010, 0x00, 0 },
    { 0x001c, 0x31, 0 },
    { 0x0020, 0x01, 0 },
    { 0x0024, 0xde, 0 },
    { 0x0028, 0x07, 0 },
    { 0x0030, 0x4c, 0 },
    { 0x0034, 0x06, 0 },
    { 0x0048, 0x90, 0 },
    { 0x0058, 0x0f, 0 },
    { 0x0074, 0x06, 0 },
    { 0x0078, 0x06, 0 },
    { 0x007c, 0x16, 0 },
    { 0x0080, 0x16, 0 },
    { 0x0084, 0x36, 0 },
    { 0x0088, 0x36, 0 },
    { 0x0094, 0x08, 0 },
    { 0x00a4, 0x42, 0 },
    { 0x00ac, 0x0a, 0 },
    { 0x00b0, 0x1a, 0 },
    { 0x00b4, 0x14, 0 },
    { 0x00b8, 0x34, 0 },
    { 0x00bc, 0x82, 0 },
    { 0x00c4, 0x68, 0 },
    { 0x00cc, 0x55, 0 },
    { 0x00d0, 0x55, 0 },
    { 0x00d4, 0x03, 0 },
    { 0x00d8, 0xab, 0 },
    { 0x00dc, 0xaa, 0 },
    { 0x00e0, 0x02, 0 },
    { 0x010c, 0x02, 0 },
    { 0x0110, 0x24, 0 },
    { 0x0118, 0xb4, 0 },
    { 0x011c, 0x03, 0 },
    { 0x0154, 0x34, 0 },
    { 0x0158, 0x01, 0 },
    { 0x016c, 0x08, 0 },
    { 0x01ac, 0xb9, 0 },
    { 0x01b0, 0x1e, 0 },
    { 0x01b4, 0x94, 0 },
    { 0x01b8, 0x18, 0 },
    { 0x01bc, 0x11, 0 },
    { 0x023c, 0x11, 0 },
    { 0x0284, 0x35, 0 },
    { 0x029c, 0x12, 0 },
    { 0x0304, 0x02, 0 },
    { 0x0408, 0x0c, 0 },
    { 0x0414, 0x03, 0 },
    { 0x0434, 0x7f, 0 },
    { 0x0444, 0x70, 0 },
    { 0x0460, 0x30, 0 },
    { 0x0464, 0x00, 0 },
    { 0x04d4, 0x04, 0 },
    { 0x04d8, 0x07, 0 },
    { 0x04dc, 0x0d, 0 },
    { 0x04e8, 0x00, 0 },
    { 0x04ec, 0x0e, 0 },
    { 0x04f0, 0x4a, 0 },
    { 0x04f4, 0x0f, 0 },
    { 0x04f8, 0xc0, 0 },
    { 0x04fc, 0x00, 0 },
    { 0x0510, 0x17, 0 },
    { 0x0518, 0x1c, 0 },
    { 0x051c, 0x03, 0 },
    { 0x0524, 0x1e, 0 },
    { 0x0570, 0xff, 0 },
    { 0x0574, 0xff, 0 },
    { 0x0578, 0xff, 0 },
    { 0x057c, 0x7f, 0 },
    { 0x0580, 0x66, 0 },
    { 0x0584, 0x24, 0 },
    { 0x0588, 0xe4, 0 },
    { 0x058c, 0xec, 0 },
    { 0x0590, 0x3b, 0 },
    { 0x0594, 0x36, 0 },
    { 0x0598, 0xd4, 0 },
    { 0x059c, 0x54, 0 },
    { 0x05a0, 0xdb, 0 },
    { 0x05a4, 0x3b, 0 },
    { 0x05a8, 0x31, 0 },
    { 0x05bc, 0x0c, 0 },
    { 0x063c, 0x11, 0 },
    { 0x0684, 0x35, 0 },
    { 0x069c, 0x12, 0 },
    { 0x0704, 0x20, 0 },
    { 0x0808, 0x0c, 0 },
    { 0x0814, 0x03, 0 },
    { 0x0834, 0x7f, 0 },
    { 0x0844, 0x70, 0 },
    { 0x0860, 0x30, 0 },
    { 0x0864, 0x00, 0 },
    { 0x08d4, 0x04, 0 },
    { 0x08d8, 0x07, 0 },
    { 0x08dc, 0x0d, 0 },
    { 0x08e8, 0x00, 0 },
    { 0x08ec, 0x0e, 0 },
    { 0x08f0, 0x4a, 0 },
    { 0x08f4, 0x0f, 0 },
    { 0x08f8, 0xc0, 0 },
    { 0x08fc, 0x00, 0 },
    { 0x0910, 0x17, 0 },
    { 0x0918, 0x1c, 0 },
    { 0x091c, 0x03, 0 },
    { 0x0924, 0x1e, 0 },
    { 0x0970, 0xff, 0 },
    { 0x0974, 0xff, 0 },
    { 0x0978, 0xff, 0 },
    { 0x097c, 0x7f, 0 },
    { 0x0980, 0x66, 0 },
    { 0x0984, 0x24, 0 },
    { 0x0988, 0xe4, 0 },
    { 0x098c, 0xec, 0 },
    { 0x0990, 0x3b, 0 },
    { 0x0994, 0x36, 0 },
    { 0x0998, 0xd4, 0 },
    { 0x099c, 0x54, 0 },
    { 0x09a0, 0xdb, 0 },
    { 0x09a4, 0x3b, 0 },
    { 0x09a8, 0x31, 0 },
    { 0x09bc, 0x0c, 0 },
    { 0x0adc, 0x05, 0 },
    { 0x0b88, 0x88, 0 },
    { 0x0b98, 0x0b, 0 },
    { 0x0ba4, 0x01, 0 },
    { 0x0bec, 0x12, 0 },
    { 0x0e0c, 0x0d, 0 },
    { 0x0e14, 0x07, 0 },
    { 0x0e1c, 0xc1, 0 },
    { 0x0e40, 0x01, 0 },
    { 0x0e48, 0x01, 0 },
    { 0x0e90, 0x00, 0 },
    { 0x0eb4, 0x33, 0 },
    { 0x0ebc, 0x00, 0 },
    { 0x0ee0, 0x58, 0 },
    { 0x0ea4, 0x0f, 0 },
    { 0x0a00, 0x00, 0 },
    { 0x0a44, 0x03, 0 },
};

static vm_offset_t pcie1_gcc, pcie1_parf, pcie1_phy, pcie1_dm, pcie1_elbi;
static vm_offset_t pcie1_iatu, pcie1_conf, pcie1_tlmm_north, pcie1_tlmm_south;
static vm_offset_t pcie1_mhi;
static uint64_t pcie1_bar0_pa, pcie1_bar0_size;
static uint32_t pcie1_bhi_off, pcie1_bhi_seq;
static uint32_t pcie1_dma_opt_in;
static int pcie1_sync_steps;
static int pcie1_stop_after;
static bool pcie1_prepared;
static uint64_t pcie1_link_up_ns;
static int pcie1_cmajor = -1;
static vm_offset_t pcie1_sbl_kva;
static vm_offset_t pcie1_pool_cached_kva;
static bool pcie1_pool_cache_initialized;
static uint64_t pcie1_sbl_pa, pcie1_sbl_alloc;
static bool pcie1_sbl_uncertain;
static int pcie1_sahara_cmajor = -1;

static void
pcie1_step(unsigned number, const char *name)
{
    if (pcie1_sync_steps) {
        printf("SWEET PCIE1: step %u %s\n", number, name);
        /* Flush only the marker and log accumulated so far; no fixed delay. */
        sweet_log_sync(3000);
    }
}

static bool
pcie1_stop_step(unsigned number)
{
    if (pcie1_stop_after != (int)number) return false;
    printf("SWEET PCIE1: stopped after step %u\n", number);
    if (pcie1_sync_steps) sweet_log_sync(3000);
    return true;
}

static LCK_GRP_DECLARE(sweet_pcie1_grp, "sweet_pcie1");
static LCK_MTX_DECLARE(sweet_pcie1_lock, &sweet_pcie1_grp);

/* All stage-2b MHI contexts, rings and packet buffers are carved from the
 * reserved 62 MiB low pool; no host DMA object is allocated elsewhere. */
#define PCIE1_MHI_CTX_OFF       0x00001000u
#define PCIE1_MHI_EVCTX_OFF     0x00003000u
#define PCIE1_MHI_CMDCTX_OFF    0x00004000u
#define PCIE1_MHI_CMDRING_OFF   0x00005000u
#define PCIE1_MHI_EV0_OFF       0x00006000u
#define PCIE1_MHI_EV1_OFF       0x00007000u
#define PCIE1_MHI_ULRING_OFF    0x00008000u
#define PCIE1_MHI_DLRING_OFF    0x00009000u
#define PCIE1_MHI_SFR_OFF       0x0000a000u     /* relish89: where the SDX55 writes why it crashed */
#define PCIE1_MHI_SFR_LEN       512u
#define PCIE1_MHI_ULBUF_OFF     0x00010000u
#define PCIE1_MHI_DLBUF_OFF     0x00210000u
#define PCIE1_MHI_POOL_MAP_SIZE PCIE1_STAGE2B_POOL_SIZE
#define PCIE1_MHI_NER   15u
#define PCIE1_MHI_NHWER 10u
#define PCIE1_MHI_EVX_OFF 0x00320000u           /* rings 2 to 14, 4 KiB apart */
#define PCIE1_MHI_MSI_OFF 0x0000f000u           /* where its interrupts go: memory nobody reads (we poll) */

struct pcie1_mhi_tre { uint64_t ptr; uint32_t dword0, dword1; } __attribute__((packed));
struct pcie1_mhi_chan_ctx {
    uint32_t chcfg, chtype, erindex;
    uint64_t rbase, rlen, rp, wp;
} __attribute__((packed, aligned(4)));
struct pcie1_mhi_event_ctx {
    uint32_t intmod, ertype, msivec;
    uint64_t rbase, rlen, rp, wp;
} __attribute__((packed, aligned(4)));
struct pcie1_mhi_cmd_ctx {
    uint32_t reserved[3];
    uint64_t rbase, rlen, rp, wp;
} __attribute__((packed, aligned(4)));
struct pcie1_mhi_ring_state {
    uint32_t off, entries, read_index, write_index;
};
static vm_offset_t pcie1_stage2b_kva;
static struct pcie1_mhi_chan_ctx *pcie1_chan_ctx;
static struct pcie1_mhi_event_ctx *pcie1_event_ctx;
static struct pcie1_mhi_cmd_ctx *pcie1_cmd_ctx;
static struct pcie1_mhi_ring_state pcie1_event_ring[PCIE1_MHI_EVENT_RINGS + 1u];   /* and ring 2: the message channel's */
static struct pcie1_mhi_ring_state pcie1_cmd_ring, pcie1_ul_ring, pcie1_dl_ring;
static bool pcie1_said_gone;
static int pcie1_keep_modem;
static unsigned pcie1_sahara_lines;     /* thousands of packets: only the first ones are said */
static bool pcie1_mhi_ready, pcie1_mhi_cmd_done, pcie1_ul_inflight;
static bool pcie1_sbl_ee_event;
static uint32_t pcie1_mhi_cmd_code, pcie1_ul_done_len;
static uint64_t pcie1_mhi_cmd_at;
static bool pcie1_dl_ready[PCIE1_MHI_RING_ENTRIES];
static uint32_t pcie1_dl_len[PCIE1_MHI_RING_ENTRIES];
static uint32_t pcie1_dl_bufslot[PCIE1_MHI_RING_ENTRIES];
static uint32_t pcie1_mhi_last_state = UINT32_MAX, pcie1_mhi_last_ee = UINT32_MAX;
static uint32_t pcie1_mhi_state_value, pcie1_mhi_ee_value;

/*
 * 2026-12-28: IPCR, the channel over which everything on the SDX55 that speaks QMI is reached (GPS, IMEI, mobile data): MHI channels 20
 * (to it) and 21 (from it), events in ring 2, one QRTR packet a transfer. /dev/sweetmhi_ipcr: one packet a read or write, for wland's gps5g.
 */
#define PCIE1_IPC_UL            20u
#define PCIE1_IPC_DL            21u
#define PCIE1_IPC_ER            2u
#define PCIE1_IPC_ULRING_OFF    0x00340000u
#define PCIE1_IPC_DLRING_OFF    0x00341000u
#define PCIE1_IPC_ULBUF_OFF     0x00350000u     /* 32 x 8 KiB */
#define PCIE1_IPC_DLBUF_OFF     0x003a0000u     /* 32 x 32 KiB */
#define PCIE1_IPC_UL_MAX        0x2000u
static struct pcie1_mhi_ring_state pcie1_ipc_ul, pcie1_ipc_dl;
static bool pcie1_ipc_started, pcie1_ipc_opened;
static bool pcie1_ipc_full[PCIE1_MHI_RING_ENTRIES], pcie1_ipc_more[PCIE1_MHI_RING_ENTRIES];
static uint32_t pcie1_ipc_len[PCIE1_MHI_RING_ENTRIES];
static unsigned pcie1_ipc_busy;         /* packets on their way to it */
static unsigned pcie1_ipc_next;         /* the slot that is read next */
static int pcie1_close(dev_t, int, int, struct proc *);

static void
pcie1_dma_clean_invalidate(vm_offset_t kva, vm_size_t size)
{
    /* relish86: clean AND invalidate; CleanPoC_DcacheRegion_Force only cleans, so events already in the cache were read as zeros */
    if (kva && size) FlushPoC_DcacheRegion(kva, size);
}

static int
pcie1_map_dma_pool(void)
{
    if (pcie1_pool_cached_kva) return 0;
    /* io_map() maps unmanaged PA ranges; unlike ml_io_map(), this explicit
     * WIMG attribute gives the reserved DDR pool normal cacheable memory. */
    pcie1_pool_cached_kva = io_map((vm_offset_t)PCIE1_MHI_POOL_PA,
        (vm_size_t)PCIE1_MHI_POOL_SIZE, VM_WIMG_DEFAULT, VM_PROT_DEFAULT, false);
    if (!pcie1_pool_cached_kva) return ENOMEM;
    if (!pcie1_pool_cache_initialized) {
        /* Evict any stale lines left by earlier firmware use of this RAM. */
        pcie1_dma_clean_invalidate(pcie1_pool_cached_kva,
            (vm_size_t)PCIE1_MHI_POOL_SIZE);
        pcie1_pool_cache_initialized = true;
        printf("SWEET PCIE1: cacheable DMA pool mapped pa=%#llx bytes=%#llx; initial PoC clean/invalidate complete\n",
            PCIE1_MHI_POOL_PA, PCIE1_MHI_POOL_SIZE);
    }
    return 0;
}

static int pcie1_can_rest = 1;
SYSCTL_INT(_kern, OID_AUTO, sweet_pcie1_can_rest, CTLFLAG_RD | CTLFLAG_LOCKED,
    &pcie1_can_rest, 0, "SWEET: PCIe1 may be turned off from outside; an SBL upload turns it on again");
SYSCTL_INT(_kern, OID_AUTO, sweet_pcie1_mhi_state, CTLFLAG_RD | CTLFLAG_LOCKED,
    &pcie1_mhi_state_value, 0, "Hotdogg SDX55 MHI state");
SYSCTL_INT(_kern, OID_AUTO, sweet_pcie1_mhi_ee, CTLFLAG_RD | CTLFLAG_LOCKED,
    &pcie1_mhi_ee_value, 0, "Hotdogg SDX55 MHI execution environment");

static uint32_t
pcie1_rd(vm_offset_t base, uint32_t off)
{
    uint32_t value = *(volatile uint32_t *)(base + off);
    __asm__ volatile("dmb oshld" ::: "memory");
    return value;
}

static void
pcie1_wr(vm_offset_t base, uint32_t off, uint32_t value)
{
    __asm__ volatile("dmb oshst" ::: "memory");
    *(volatile uint32_t *)(base + off) = value;
    __asm__ volatile("dsb oshst" ::: "memory");
}

static vm_offset_t
pcie1_tlmm_for_pin(unsigned pin)
{
    switch (pin) {
    case PCIE1_PERST:
    case PCIE1_CLKREQ:
    case PCIE1_WAKE:
        return pcie1_tlmm_north;
    case PCIE1_MDM2AP_ERRFATAL:
    case PCIE1_AP2MDM_STATUS:
    case PCIE1_AP2MDM_ERRFATAL:
    case PCIE1_MDM2AP_STATUS:
        return pcie1_tlmm_south;
    default:
        return 0;
    }
}

static bool
pcie1_tlmm_check_pin(unsigned pin)
{
    vm_offset_t tile = pcie1_tlmm_for_pin(pin);
    uint32_t cfg = PCIE1_GPIO_CFG(pin), io = PCIE1_GPIO_IO(pin);
    if (!tile) {
        printf("SWEET PCIE1: TLMM %u has no tile mapping\n", pin);
        return false;
    }
    if (pcie1_rd(tile, cfg) == 0 && pcie1_rd(tile, io) == 0) {
        printf("SWEET PCIE1: TLMM %u reads 0 at %#x: wrong tile?\n", pin, cfg);
        return false;
    }
    return true;
}

static bool
pcie1_gpio(unsigned pin, unsigned mux, unsigned pull, bool output, bool high)
{
    uint32_t io = PCIE1_GPIO_IO(pin), cfg = PCIE1_GPIO_CFG(pin);
    vm_offset_t tile = pcie1_tlmm_for_pin(pin);
    if (!pcie1_tlmm_check_pin(pin)) return false;
    if (output) {
        uint32_t v = pcie1_rd(tile, io);
        pcie1_wr(tile, io, (v & ~2u) | (high ? 2u : 0u));
    }
    uint32_t v = pcie1_rd(tile, cfg) & ~0x3ffu;
    v |= (mux << 2) | pull | (output ? 0x200u : 0u); /* drive strength 2 mA */
    pcie1_wr(tile, cfg, v);
    return true;
}

static bool
pcie1_gpio_output(unsigned pin, bool high, unsigned ma)
{
    uint32_t cfg = PCIE1_GPIO_CFG(pin), io = PCIE1_GPIO_IO(pin);
    vm_offset_t tile = pcie1_tlmm_for_pin(pin);
    if (!pcie1_tlmm_check_pin(pin)) return false;
    uint32_t v = pcie1_rd(tile, io);
    pcie1_wr(tile, io, (v & ~2u) | (high ? 2u : 0u));
    pcie1_wr(tile, cfg, (1u << 9) | (((ma / 2u) - 1u) << 6));
    return true;
}

static bool
pcie1_gpio_input(unsigned pin, unsigned ma)
{
    vm_offset_t tile = pcie1_tlmm_for_pin(pin);
    if (!pcie1_tlmm_check_pin(pin)) return false;
    pcie1_wr(tile, PCIE1_GPIO_CFG(pin), (((ma / 2u) - 1u) << 6));
    return true;
}

static int
pcie1_gpio_level(unsigned pin)
{
    vm_offset_t tile = pcie1_tlmm_for_pin(pin);
    return tile ? (int)(pcie1_rd(tile, PCIE1_GPIO_IO(pin)) & 1u) : -1;
}

static int
pcie1_pmic_read(unsigned reg, uint8_t *value)
{
    for (unsigned attempt = 0; attempt < 5; ++attempt) {
        if (sweet_spmi_read(PCIE1_PMIC_SID, PCIE1_PMIC_GPIO9_BASE + reg, value) == 0) {
            return 0;
        }
        delay(1000);
    }
    return EIO;
}

static int
pcie1_pmic_write(unsigned reg, uint8_t value)
{
    unsigned addr = PCIE1_PMIC_GPIO9_BASE + reg;
    int e = sweet_spmi_write(PCIE1_PMIC_SID, addr, value);
    if (e != 0) {
        printf("SWEET PCIE1: GPIO9 write %#x=%#x failed\n", addr, value);
    }
    return e;
}

static void
pcie1_pmic_dump(const char *when)
{
    uint8_t r[7] = {0};
    for (unsigned i = 0; i < 7; ++i) {
        if (pcie1_pmic_read(0x40u + i, &r[i]) != 0) r[i] = 0xee;
    }
    printf("SWEET PCIE1: GPIO9 %s mode=%02x vin=%02x pull=%02x src=%02x out=%02x en=%02x\n",
        when, r[0], r[1], r[2], r[4], r[5], r[6]);
}

static int
pcie1_modem_reset_hold(void)
{
    uint8_t out = 0;
    if (sweet_spmi_init() != 0) {
        printf("SWEET PCIE1: SPMI init failed; modem reset not changed\n");
        return EIO;
    }
    if (!pcie1_tlmm_check_pin(PCIE1_MDM2AP_STATUS) ||
        !pcie1_tlmm_check_pin(PCIE1_MDM2AP_ERRFATAL) ||
        !pcie1_tlmm_check_pin(PCIE1_AP2MDM_ERRFATAL) ||
        !pcie1_tlmm_check_pin(PCIE1_AP2MDM_STATUS)) return EIO;
    if (!pcie1_gpio_input(PCIE1_MDM2AP_STATUS, 8) ||
        !pcie1_gpio_input(PCIE1_MDM2AP_ERRFATAL, 8) ||
        !pcie1_gpio_output(PCIE1_AP2MDM_ERRFATAL, false, 16) ||
        !pcie1_gpio_output(PCIE1_AP2MDM_STATUS, false, 16)) return EIO;
    pcie1_pmic_dump("before");

    int e = pcie1_pmic_read(0x45u, &out);
    if (pcie1_pmic_write(0x44u, 0x00u) != 0) e = EIO;
    if (pcie1_pmic_write(0x41u, 0x01u) != 0) e = EIO;
    if (pcie1_pmic_write(0x42u, 0x05u) != 0) e = EIO;
    if ((out & 3u) == 0 && pcie1_pmic_write(0x45u, (uint8_t)((out & ~3u) | 1u)) != 0) e = EIO;
    if (pcie1_pmic_write(0x40u, 0x01u) != 0) e = EIO;
    if (pcie1_pmic_write(0x46u, 0x80u) != 0) e = EIO;
    if (e != 0) {
        printf("SWEET PCIE1: GPIO9 reset setup failed (%d)\n", e);
        return e;
    }
    printf("SWEET PCIE1: GPIO9 reset asserted and held low\n");
    pcie1_pmic_dump("reset held");
    return 0;
}

static int
pcie1_modem_power_on(void)
{
    if (pcie1_modem_reset_hold() != 0) return EIO;
    printf("SWEET PCIE1: GPIO9 cold reset; holding low 600 ms\n");
    delay(600000);
    if (pcie1_pmic_write(0x44u, 0x80u) != 0) {
        printf("SWEET PCIE1: GPIO9 reset release failed\n");
        return EIO;
    }
    pcie1_pmic_dump("after reset release");
    delay(150000);
    if (!pcie1_gpio_output(PCIE1_AP2MDM_STATUS, true, 16)) return EIO;
    printf("SWEET PCIE1: AP2MDM status high; mdm2ap-status=%d mdm2ap-errfatal=%d\n",
        pcie1_gpio_level(PCIE1_MDM2AP_STATUS), pcie1_gpio_level(PCIE1_MDM2AP_ERRFATAL));
    return 0;
}

static int
pcie1_arc_vote(void)
{
    uint16_t cx[16], mx[16];
    unsigned ncx = 0, nmx = 0, ci, mi = 0;
    int e = sweet_cmd_db_aux("cx.lvl", cx, 16, &ncx);
    if (!e) e = sweet_cmd_db_aux("mx.lvl", mx, 16, &nmx);
    if (e || ncx == 0 || nmx == 0) {
        printf("SWEET PCIE1: cmd-db cx/mx levels unavailable (%d, %u, %u)\n", e, ncx, nmx);
        return e ? e : ENOENT;
    }
    for (ci = 0; ci < ncx && cx[ci] < 0x101; ++ci) {}
    if (ci == ncx) {
        printf("SWEET PCIE1: cx.lvl has no nominal level >= 0x101\n");
        return ENOENT;
    }
    for (mi = 0; mi < nmx; ++mi) {
        if (mx[mi] >= cx[ci]) break;
    }
    if (mi == nmx) mi = nmx - 1;
    uint32_t offset = 0;
    uint32_t vote = ((uint32_t)cx[ci] << 16) | (mi << 8) | ci;
    e = sweet_rpmh_write("cx.lvl", 1, &offset, &vote);
    printf("SWEET PCIE1: RPMh cx.lvl=%#x -> %d\n", vote, e);
    return e;
}

static int
pcie1_power_rails(void)
{
    const uint32_t offsets[] = {0, 8, 4};
    const uint32_t ldoc3[] = {1200, 7, 1}; /* hotdogg DT: PM8150L L3, 1.2 V */
    const uint32_t ldoa5[] = {880, 7, 1};  /* hotdogg DT: PM8150 L5, 0.88 V */
    int e = pcie1_arc_vote();
    if (e) return e;
    e = sweet_rpmh_write("ldoc3", 3, offsets, ldoc3);
    printf("SWEET PCIE1: RPMh ldoc3 1.2 V -> %d\n", e);
    if (e) return e;
    e = sweet_rpmh_write("ldoa5", 3, offsets, ldoa5);
    printf("SWEET PCIE1: RPMh ldoa5 0.88 V -> %d\n", e);
    return e;
}

static bool
pcie1_rcg_set(uint32_t cmd, uint32_t cfg)
{
    uint32_t old = pcie1_rd(pcie1_gcc, cmd + 4u);
    uint32_t next = (old & ~0x71fu) | (cfg & 0x71fu);
    pcie1_wr(pcie1_gcc, cmd + 4u, next);
    pcie1_wr(pcie1_gcc, cmd, pcie1_rd(pcie1_gcc, cmd) | 1u);
    for (unsigned i = 0; i < 1000; ++i) {
        if ((pcie1_rd(pcie1_gcc, cmd) & 1u) == 0) return true;
        delay(10);
    }
    printf("SWEET PCIE1: RCG update timeout at %#x cmd=%#x cfg=%#x\n", cmd,
        pcie1_rd(pcie1_gcc, cmd), pcie1_rd(pcie1_gcc, cmd + 4u));
    return false;
}

static bool
pcie1_power_clocks(void)
{
    /* DT requests 19.2 MHz AUX and 100 MHz PHY refgen. */
    if (!pcie1_rcg_set(0x8d02cu, 0x000u) || !pcie1_rcg_set(0x6f014u, 0x10bu)) return false;
    pcie1_wr(pcie1_gcc, PCIE1_GCC_EN2,
        pcie1_rd(pcie1_gcc, PCIE1_GCC_EN2) | PCIE1_GCC_EN2_MASK);
    pcie1_wr(pcie1_gcc, 0x8c02cu, pcie1_rd(pcie1_gcc, 0x8c02cu) | 1u); /* PCIe1 CLKREF */
    pcie1_wr(pcie1_gcc, 0x6f004u, pcie1_rd(pcie1_gcc, 0x6f004u) | 1u); /* PHY AUX */
    pcie1_wr(pcie1_gcc, 0x6f030u, pcie1_rd(pcie1_gcc, 0x6f030u) | 1u); /* PHY REFGEN */
    delay(1000);
    printf("SWEET PCIE1: clocks EN2=%#x clkref=%#x phyaux=%#x refgen=%#x\n",
        pcie1_rd(pcie1_gcc, PCIE1_GCC_EN2), pcie1_rd(pcie1_gcc, 0x8c02cu),
        pcie1_rd(pcie1_gcc, 0x6f004u), pcie1_rd(pcie1_gcc, 0x6f030u));
    return true;
}

static bool
pcie1_power_domain(void)
{
    uint32_t v = pcie1_rd(pcie1_gcc, PCIE1_GDSCR);
    pcie1_wr(pcie1_gcc, PCIE1_GDSCR, v & ~1u); /* clear SW_COLLAPSE */
    for (unsigned i = 0; i < 1000; ++i) {
        v = pcie1_rd(pcie1_gcc, PCIE1_GDSCR);
        if (v & (1u << 31)) {
            printf("SWEET PCIE1: GDSC on %#x\n", v);
            return true;
        }
        delay(10);
    }
    printf("SWEET PCIE1: GDSC failed to power on, gdscr=%#x\n", v);
    return false;
}

static void
pcie1_reset_blocks(void)
{
    /* Linux SM8150 GCC map: PCIe1 core BCR 0x8d000, PHY BCR 0x8e01c. */
    pcie1_wr(pcie1_gcc, 0x8d000u, 1u);
    pcie1_wr(pcie1_gcc, 0x8e01cu, 1u);
    delay(10);
    pcie1_wr(pcie1_gcc, 0x8e01cu, 0u);
    pcie1_wr(pcie1_gcc, 0x8d000u, 0u);
    delay(1000);
    printf("SWEET PCIE1: core/PHY resets pulsed\n");
}

static void
pcie1_apply_phy(void)
{
    for (unsigned i = 0; i < sizeof(pcie_phy_sequence) / sizeof(pcie_phy_sequence[0]); ++i) {
        const struct pcie_phy_triplet *p = &pcie_phy_sequence[i];
        pcie1_wr(pcie1_phy, p->offset, p->value);
        if (p->delay_us) delay(p->delay_us);
    }
    printf("SWEET PCIE1: applied live-DT PHY sequence (%u writes)\n",
        (unsigned)(sizeof(pcie_phy_sequence) / sizeof(pcie_phy_sequence[0])));
}

static bool
pcie1_wait_phy(void)
{
    uint32_t v = 0;
    for (unsigned i = 0; i < 500; ++i) {
        v = pcie1_rd(pcie1_phy, PCIE1_PHY_STATUS);
        if (!(v & (1u << 6))) {
            printf("SWEET PCIE1: PHY ready status=%#x\n", v);
            return true;
        }
        delay(1000);
    }
    printf("SWEET PCIE1: PHY not ready status=%#x\n", v);
    return false;
}

static uint64_t
pcie1_now_ns(void)
{
    uint64_t ns = 0;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

static bool
pcie1_reinit_rc(void)
{
    pcie1_reset_blocks();
    return pcie1_power_clocks();
}

static void
pcie1_iatu_cfg0(void)
{
    pcie1_wr(pcie1_iatu, PCIE1_IATU_CTRL2, 0);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_CTRL1, PCIE1_CFG0);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_LBAR, PCIE1_CONF_PA);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_UBAR, 0);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_LAR, PCIE1_CONF_PA + PCIE1_CONF_SIZE - 1u);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_LTAR, 0x01000000u); /* bus 1, device 0, function 0 */
    pcie1_wr(pcie1_iatu, PCIE1_IATU_UTAR, 0);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_CTRL2, PCIE1_IATU_ENABLE);
}

static void
pcie1_rc_config_dump(const char *when)
{
    printf("SWEET PCIE1: RC cfg %s 00-0c=%08x/%08x/%08x/%08x\n", when,
        pcie1_rd(pcie1_dm, 0x00u), pcie1_rd(pcie1_dm, 0x04u),
        pcie1_rd(pcie1_dm, 0x08u), pcie1_rd(pcie1_dm, 0x0cu));
    printf("SWEET PCIE1: RC cfg %s 10-1c=%08x/%08x/%08x/%08x\n", when,
        pcie1_rd(pcie1_dm, 0x10u), pcie1_rd(pcie1_dm, 0x14u),
        pcie1_rd(pcie1_dm, 0x18u), pcie1_rd(pcie1_dm, 0x1cu));
    printf("SWEET PCIE1: RC cfg %s 20-2c=%08x/%08x/%08x/%08x\n", when,
        pcie1_rd(pcie1_dm, 0x20u), pcie1_rd(pcie1_dm, 0x24u),
        pcie1_rd(pcie1_dm, 0x28u), pcie1_rd(pcie1_dm, 0x2cu));
    printf("SWEET PCIE1: RC cfg %s 30-3c=%08x/%08x/%08x/%08x\n", when,
        pcie1_rd(pcie1_dm, 0x30u), pcie1_rd(pcie1_dm, 0x34u),
        pcie1_rd(pcie1_dm, 0x38u), pcie1_rd(pcie1_dm, 0x3cu));
}

static uint32_t
pcie1_dt_read_be32(const void *data, unsigned offset)
{
    const uint8_t *bytes = (const uint8_t *)data + offset;
    return ((uint32_t)bytes[0] << 24) | ((uint32_t)bytes[1] << 16) |
        ((uint32_t)bytes[2] << 8) | (uint32_t)bytes[3];
}

static void
pcie1_crc8_populate_msb(uint8_t table[256], uint8_t polynomial)
{
    for (unsigned i = 0; i < 256; ++i) {
        uint8_t crc = (uint8_t)i;
        for (unsigned bit = 0; bit < 8; ++bit) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ polynomial) :
                (uint8_t)(crc << 1);
        }
        table[i] = crc;
    }
}

static uint8_t
pcie1_crc8(const uint8_t table[256], const uint8_t *data, unsigned length, uint8_t crc)
{
    for (unsigned i = 0; i < length; ++i) crc = table[(uint8_t)(crc ^ data[i])];
    return crc;
}

static bool
pcie1_config_bdf_to_sid(void)
{
    DTEntry node;
    const void *map, *sid_base_prop;
    unsigned map_size, sid_base_size;
    uint8_t crc_table[256];
    uint32_t cfg_before, cfg_after, sid_base, old_count = 0;
    unsigned map_count;

    if (SecureDTLookupEntry(NULL, "/soc/qcom,pcie@1c08000", &node) != kSuccess ||
        SecureDTGetProperty(node, "iommu-map", &map, &map_size) != kSuccess ||
        SecureDTGetProperty(node, "qcom,smmu-sid-base", &sid_base_prop,
            &sid_base_size) != kSuccess || map_size == 0 || (map_size % 16u) != 0 ||
        sid_base_size < 4u) {
        printf("SWEET PCIE1: BDF-to-SID DT properties missing or malformed\n");
        return false;
    }
    map_count = map_size / 16u;
    if (map_count > PCIE1_BDF_TO_SID_TABLE_SIZE) {
        printf("SWEET PCIE1: BDF-to-SID map too large entries=%u\n", map_count);
        return false;
    }
    sid_base = pcie1_dt_read_be32(sid_base_prop, 0);
    for (unsigned i = 0; i < map_count; ++i) {
        uint32_t bdf = pcie1_dt_read_be32(map, i * 16u);
        uint32_t sid = pcie1_dt_read_be32(map, i * 16u + 8u);
        uint32_t rid_count = pcie1_dt_read_be32(map, i * 16u + 12u);
        if (bdf > 0xffffu || sid < sid_base || sid - sid_base > 0xffu || rid_count == 0) {
            printf("SWEET PCIE1: BDF-to-SID map entry %u invalid bdf=%#x sid=%#x base=%#x len=%#x\n",
                i, bdf, sid, sid_base, rid_count);
            return false;
        }
    }

    cfg_before = pcie1_rd(pcie1_parf, PCIE1_PARF_BDF_TO_SID_CFG);
    printf("SWEET PCIE1: BDF-to-SID cfg before=%#x sid-base=%#x entries=%u\n",
        cfg_before, sid_base, map_count);
    for (unsigned i = 0; i < PCIE1_BDF_TO_SID_TABLE_SIZE; ++i) {
        uint32_t word = pcie1_rd(pcie1_parf,
            PCIE1_PARF_BDF_TO_SID_TABLE_N + i * sizeof(uint32_t));
        if (word) {
            if (old_count < 8u) {
                printf("SWEET PCIE1: BDF-to-SID old[%u]=%#x\n", i, word);
            }
            ++old_count;
        }
    }
    printf("SWEET PCIE1: BDF-to-SID old nonzero words=%u%s\n", old_count,
        old_count > 8u ? " (first 8 shown)" : "");

    cfg_after = cfg_before & ~PCIE1_BDF_TO_SID_BYPASS;
    pcie1_wr(pcie1_parf, PCIE1_PARF_BDF_TO_SID_CFG, cfg_after);
    for (unsigned i = 0; i < PCIE1_BDF_TO_SID_TABLE_SIZE; ++i) {
        pcie1_wr(pcie1_parf,
            PCIE1_PARF_BDF_TO_SID_TABLE_N + i * sizeof(uint32_t), 0);
    }

    pcie1_crc8_populate_msb(crc_table, PCIE1_QCOM_PCIE_CRC8_POLYNOMIAL);
    for (unsigned i = 0; i < map_count; ++i) {
        uint32_t bdf = pcie1_dt_read_be32(map, i * 16u);
        uint32_t sid = pcie1_dt_read_be32(map, i * 16u + 8u);
        uint8_t bdf_be[2] = { (uint8_t)(bdf >> 8), (uint8_t)bdf };
        uint8_t hash = pcie1_crc8(crc_table, bdf_be, sizeof(bdf_be), 0);
        uint32_t value = pcie1_rd(pcie1_parf,
            PCIE1_PARF_BDF_TO_SID_TABLE_N + (uint32_t)hash * sizeof(uint32_t));
        unsigned probes = 0;

        while (value && probes++ < PCIE1_BDF_TO_SID_TABLE_SIZE) {
            uint8_t current_hash = hash++;
            if (!(value & 0xffu)) {
                value |= hash;
                pcie1_wr(pcie1_parf,
                    PCIE1_PARF_BDF_TO_SID_TABLE_N + (uint32_t)current_hash * sizeof(uint32_t), value);
            }
            value = pcie1_rd(pcie1_parf,
                PCIE1_PARF_BDF_TO_SID_TABLE_N + (uint32_t)hash * sizeof(uint32_t));
        }
        if (probes >= PCIE1_BDF_TO_SID_TABLE_SIZE) {
            printf("SWEET PCIE1: BDF-to-SID table exhausted for BDF=%#x\n", bdf);
            return false;
        }
        value = (bdf << 16) | ((sid - sid_base) << 8);
        pcie1_wr(pcie1_parf,
            PCIE1_PARF_BDF_TO_SID_TABLE_N + (uint32_t)hash * sizeof(uint32_t), value);
        printf("SWEET PCIE1: BDF-to-SID BDF=%#x SID=%#x hash=%#x word=%#x\n",
            bdf, sid, hash, value);
    }

    cfg_after = pcie1_rd(pcie1_parf, PCIE1_PARF_BDF_TO_SID_CFG);
    printf("SWEET PCIE1: BDF-to-SID cfg after=%#x (bypass %s)\n",
        cfg_after, (cfg_after & PCIE1_BDF_TO_SID_BYPASS) ? "on" : "off");
    return (cfg_after & PCIE1_BDF_TO_SID_BYPASS) == 0;
}

static void
pcie1_rc_setup_windows(void)
{
    pcie1_rc_config_dump("before setup");

    /* Disable the root port's own BAR decode and all unused bridge windows. */
    pcie1_wr(pcie1_dm, PCIE1_CFG_BAR0, 0);
    pcie1_wr(pcie1_dm, PCIE1_CFG_BAR0 + 4u, 0);
    pcie1_wr(pcie1_dm, PCIE1_CFG_IOWIN, 0x000000f0u);
    pcie1_wr(pcie1_dm, PCIE1_CFG_IO_UPPER, 0);
    pcie1_wr(pcie1_dm, PCIE1_CFG_PREFWIN, 0x0000fff0u);
    pcie1_wr(pcie1_dm, PCIE1_CFG_PREFBASE_UPPER, 0xffffffffu);
    pcie1_wr(pcie1_dm, PCIE1_CFG_PREFLIMIT_UPPER, 0);

    /* The live DT exposes no separate DBI-CS2 aperture to clear BAR masks. */
    pcie1_rc_config_dump("after setup (no DBI-CS2 aperture)");
}

static void
pcie1_rc_error_status(const char *when)
{
    uint32_t rc_status = (pcie1_rd(pcie1_dm, 0x04u) >> 16) & 0xffffu;
    uint32_t secondary_status = (pcie1_rd(pcie1_dm, 0x1cu) >> 16) & 0xffffu;
    uint32_t ep_status = (pcie1_rd(pcie1_conf, 0x04u) >> 16) & 0xffffu;
    uint32_t cap = 0x100u;

    printf("SWEET PCIE1: BHI %s PCI status RC=%#x (bits11-15=%#x) secondary=%#x EP=%#x\n",
        when, rc_status, (rc_status >> 11) & 0x1fu, secondary_status, ep_status);
    for (unsigned n = 0; n < 256 && cap >= 0x100u && cap <= 0xffcu; ++n) {
        uint32_t header = pcie1_rd(pcie1_dm, cap);
        uint32_t id = header & 0xffffu;
        uint32_t next = (header >> 20) & 0xfffu;
        if (id == 1u) {
            printf("SWEET PCIE1: BHI %s RC AER uncorrectable=%#x cap=%#x\n",
                when, pcie1_rd(pcie1_dm, cap + 4u), cap);
            return;
        }
        if (next == 0 || next == cap || (next & 3u)) break;
        cap = next;
    }
    printf("SWEET PCIE1: BHI %s RC AER capability absent\n", when);
}

static bool
pcie1_assign_bar0(void)
{
    uint32_t command = pcie1_rd(pcie1_conf, PCIE1_CFG_COMMAND) & 0xffffu;
    uint32_t barlo = pcie1_rd(pcie1_conf, PCIE1_CFG_BAR0);
    uint32_t barhi = pcie1_rd(pcie1_conf, PCIE1_CFG_BAR0 + 4u);
    uint32_t masklo, maskhi;
    uint64_t mask, size, base, limit, winbase, winlimit;

    if ((barlo & 1u) || ((barlo >> 1) & 3u) != 2u) {
        printf("SWEET PCIE1: BAR0 is not a 64-bit memory BAR (%#x)\n", barlo);
        return false;
    }

    /* Disable decode while probing and assigning the endpoint BAR. */
    pcie1_wr(pcie1_conf, PCIE1_CFG_COMMAND, command & ~(PCIE1_CMD_MEMORY | PCIE1_CMD_MASTER));
    pcie1_wr(pcie1_conf, PCIE1_CFG_BAR0, 0xffffffffu);
    pcie1_wr(pcie1_conf, PCIE1_CFG_BAR0 + 4u, 0xffffffffu);
    masklo = pcie1_rd(pcie1_conf, PCIE1_CFG_BAR0) & ~0xfu;
    maskhi = pcie1_rd(pcie1_conf, PCIE1_CFG_BAR0 + 4u);
    pcie1_wr(pcie1_conf, PCIE1_CFG_BAR0 + 4u, barhi);
    pcie1_wr(pcie1_conf, PCIE1_CFG_BAR0, barlo);

    mask = ((uint64_t)maskhi << 32) | masklo;
    if (mask == 0 || mask == UINT64_MAX) {
        printf("SWEET PCIE1: BAR0 size probe invalid mask=%#llx\n", mask);
        return false;
    }
    size = (~mask) + 1u;
    if ((size & (size - 1u)) || size < 0x1000u || size > PCIE1_MEM_SIZE) {
        printf("SWEET PCIE1: BAR0 size unsupported %#llx (mask=%#llx)\n", size, mask);
        return false;
    }

    base = ((uint64_t)PCIE1_MEM_PA + size - 1u) & ~(size - 1u);
    limit = base + size - 1u;
    if (base < PCIE1_MEM_PA || limit >= (uint64_t)PCIE1_MEM_PA + PCIE1_MEM_SIZE ||
        limit > 0xffffffffu) {
        printf("SWEET PCIE1: BAR0 %#llx+%#llx is outside live-DT MEM range\n", base, size);
        return false;
    }

    /* Root port: primary=0, secondary/subordinate=1; forward the containing 1 MiB. */
    pcie1_wr(pcie1_dm, PCIE1_CFG_BUSNUM, 0x00010100u);
    winbase = base & ~0xfffffull;
    winlimit = limit | 0xfffffull;
    pcie1_wr(pcie1_dm, PCIE1_CFG_MEMWIN,
        (uint32_t)(((winbase >> 16) & 0xfff0u) | (((winlimit >> 16) & 0xfff0u) << 16)));
    pcie1_wr(pcie1_dm, PCIE1_CFG_COMMAND,
        (pcie1_rd(pcie1_dm, PCIE1_CFG_COMMAND) & 0xffffu) |
        PCIE1_CMD_MEMORY | PCIE1_CMD_MASTER);

    /* Region 1 maps the RC's DT memory aperture to BAR0's PCI bus address. */
    pcie1_wr(pcie1_iatu, PCIE1_IATU_REGION_MEM + PCIE1_IATU_CTRL2, 0);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_REGION_MEM + PCIE1_IATU_CTRL1, PCIE1_CFG_MEM);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_REGION_MEM + PCIE1_IATU_LBAR, (uint32_t)base);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_REGION_MEM + PCIE1_IATU_UBAR, 0);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_REGION_MEM + PCIE1_IATU_LAR, (uint32_t)limit);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_REGION_MEM + PCIE1_IATU_LTAR, (uint32_t)base);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_REGION_MEM + PCIE1_IATU_UTAR, 0);
    pcie1_wr(pcie1_iatu, PCIE1_IATU_REGION_MEM + PCIE1_IATU_CTRL2, PCIE1_IATU_ENABLE);

    pcie1_wr(pcie1_conf, PCIE1_CFG_BAR0 + 4u, (uint32_t)(base >> 32));
    pcie1_wr(pcie1_conf, PCIE1_CFG_BAR0, ((uint32_t)base & ~0xfu) | (barlo & 0xfu));
    pcie1_wr(pcie1_conf, PCIE1_CFG_COMMAND, (command & ~(PCIE1_CMD_MASTER)) | PCIE1_CMD_MEMORY);

    pcie1_bar0_pa = base;
    pcie1_bar0_size = size;
    printf("SWEET PCIE1: BAR0 size=%#llx address=%#llx..%#llx (DT MEM %#x+%#x)\n",
        size, base, limit, PCIE1_MEM_PA, PCIE1_MEM_SIZE);
    printf("SWEET PCIE1: BAR0 assigned low=%#x high=%#x command=%#x; bus 0->1->1\n",
        pcie1_rd(pcie1_conf, PCIE1_CFG_BAR0),
        pcie1_rd(pcie1_conf, PCIE1_CFG_BAR0 + 4u),
        pcie1_rd(pcie1_conf, PCIE1_CFG_COMMAND) & 0xffffu);
    return true;
}

static bool
pcie1_mhi_init(void)
{
    vm_size_t map_size = (vm_size_t)(pcie1_bar0_size < PCIE1_MHI_MAP_SIZE ?
        pcie1_bar0_size : PCIE1_MHI_MAP_SIZE);
    uint32_t ver, cfg, status, bhi, bhie, ee;
    if (map_size < 0x1000u) return false;
    if (!pcie1_mhi) {
        pcie1_mhi = ml_io_map((vm_offset_t)pcie1_bar0_pa, map_size);
    }
    if (!pcie1_mhi) {
        printf("SWEET PCIE1: BAR0 MHI map failed size=%#x\n", (unsigned)map_size);
        return false;
    }
    printf("SWEET PCIE1: BAR0 +00=%08x +04=%08x +08=%08x +0c=%08x +10=%08x +14=%08x +18=%08x +1c=%08x +20=%08x +24=%08x\n",
        pcie1_rd(pcie1_mhi, 0x00u), pcie1_rd(pcie1_mhi, 0x04u),
        pcie1_rd(pcie1_mhi, 0x08u), pcie1_rd(pcie1_mhi, 0x0cu),
        pcie1_rd(pcie1_mhi, 0x10u), pcie1_rd(pcie1_mhi, 0x14u),
        pcie1_rd(pcie1_mhi, 0x18u), pcie1_rd(pcie1_mhi, 0x1cu),
        pcie1_rd(pcie1_mhi, 0x20u), pcie1_rd(pcie1_mhi, 0x24u));
    printf("SWEET PCIE1: BAR0 +28=%08x +2c=%08x +30=%08x +34=%08x +38=%08x +3c=%08x +40=%08x +44=%08x +48=%08x +4c=%08x\n",
        pcie1_rd(pcie1_mhi, 0x28u), pcie1_rd(pcie1_mhi, 0x2cu),
        pcie1_rd(pcie1_mhi, 0x30u), pcie1_rd(pcie1_mhi, 0x34u),
        pcie1_rd(pcie1_mhi, 0x38u), pcie1_rd(pcie1_mhi, 0x3cu),
        pcie1_rd(pcie1_mhi, 0x40u), pcie1_rd(pcie1_mhi, 0x44u),
        pcie1_rd(pcie1_mhi, 0x48u), pcie1_rd(pcie1_mhi, 0x4cu));
    ver = pcie1_rd(pcie1_mhi, PCIE1_MHI_GLOBAL + PCIE1_MHI_MHIVER);
    cfg = pcie1_rd(pcie1_mhi, PCIE1_MHI_GLOBAL + PCIE1_MHI_MHICFG);
    bhi = pcie1_rd(pcie1_mhi, PCIE1_MHI_GLOBAL + PCIE1_MHI_BHIOFF);
    bhie = pcie1_rd(pcie1_mhi, PCIE1_MHI_GLOBAL + PCIE1_MHI_BHIEOFF);
    status = pcie1_rd(pcie1_mhi, PCIE1_MHI_GLOBAL + PCIE1_MHI_STATUS);
    if (bhi < 0x100u || bhi > pcie1_bar0_size || bhi + PCIE1_BHI_ERRDBG3 + 4u > pcie1_bar0_size) {
        printf("SWEET PCIE1: invalid BHIOFF=%#x BAR0 size=%#llx\n", bhi, pcie1_bar0_size);
        pcie1_mhi = 0;
        return false;
    }
    pcie1_bhi_off = bhi;
    ee = pcie1_rd(pcie1_mhi, bhi + PCIE1_BHI_EXECENV);
    printf("SWEET PCIE1: MHI ver=%#x cfg=%#x bhioff=%#x bhieoff=%#x ee=%u state=%#x\n",
        ver, cfg, bhi, bhie, ee, status);
    printf("SWEET PCIE1: RC1 iommu-map routes requester IDs to apps-SMMU SIDs 0x1e00..0x1e0f; live bypass/translation state unverified\n");
    printf("SWEET PCIE1: BHI status=%#x err=%#x dbg=%#x/%#x/%#x\n",
        pcie1_rd(pcie1_mhi, bhi + PCIE1_BHI_STATUS),
        pcie1_rd(pcie1_mhi, bhi + PCIE1_BHI_ERRCODE),
        pcie1_rd(pcie1_mhi, bhi + PCIE1_BHI_ERRDBG1),
        pcie1_rd(pcie1_mhi, bhi + PCIE1_BHI_ERRDBG2),
        pcie1_rd(pcie1_mhi, bhi + PCIE1_BHI_ERRDBG3));
    if (ee != PCIE1_BHI_EE_PBL) {
        printf("SWEET PCIE1: expected PBL EE 0 at stage 2a, found %u\n", ee);
    }
    return true;
}

static bool pcie1_train_link(void);

static int
pcie1_bhi_submit(size_t len, unsigned attempt)
{
    uint32_t ee, cmd, status = 0, seq;
    vm_offset_t bhi = pcie1_mhi + pcie1_bhi_off;

    ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
    if (ee != PCIE1_BHI_EE_PBL) {
        printf("SWEET PCIE1: BHI attempt=%u refused outside PBL (EE=%u)\n", attempt, ee);
        return EBUSY;
    }
    cmd = pcie1_rd(pcie1_conf, PCIE1_CFG_COMMAND) & 0xffffu;
    pcie1_wr(pcie1_conf, PCIE1_CFG_COMMAND, cmd | PCIE1_CMD_MEMORY | PCIE1_CMD_MASTER);
    do {
        read_random(&seq, sizeof(seq));
        seq &= PCIE1_BHI_SEQ_MASK;
    } while (seq == 0);
    pcie1_bhi_seq = seq;
    printf("SWEET PCIE1: BHI attempt=%u submit bytes=%u pa=%#llx seq=%u ee=%u\n",
        attempt, (unsigned)len, pcie1_sbl_pa, seq, ee);

    /* Match Linux mhi_fw_load_bhi: clear status, address high/low, size, DB. */
    pcie1_wr(bhi, PCIE1_BHI_STATUS, 0);
    pcie1_wr(bhi, PCIE1_BHI_IMGADDR_HIGH, 0);
    pcie1_wr(bhi, PCIE1_BHI_IMGADDR_LOW, (uint32_t)pcie1_sbl_pa);
    pcie1_wr(bhi, PCIE1_BHI_IMGSIZE, (uint32_t)len);
    pcie1_dma_clean_invalidate(pcie1_pool_cached_kva, (vm_size_t)round_page(len));
    __builtin_arm_dsb(0xf);
    pcie1_sbl_uncertain = true;
    printf("SWEET PCIE1: BHI pre-doorbell MHICTRL=%#x MHISTATUS=%#x MHICFG=%#x CTRLBASE=%#x/%#x CTRLLIMIT=%#x/%#x DATABASE=%#x/%#x DATALIMIT=%#x/%#x IMGADDR=%#x/%#x IMGSIZE=%#x\n",
        pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRL), pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS),
        pcie1_rd(pcie1_mhi, PCIE1_MHI_MHICFG),
        pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRLBASE_HI), pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRLBASE_LO),
        pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRLLIMIT_HI), pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRLLIMIT_LO),
        pcie1_rd(pcie1_mhi, PCIE1_MHI_DATABASE_HI), pcie1_rd(pcie1_mhi, PCIE1_MHI_DATABASE_LO),
        pcie1_rd(pcie1_mhi, PCIE1_MHI_DATALIMIT_HI), pcie1_rd(pcie1_mhi, PCIE1_MHI_DATALIMIT_LO),
        pcie1_rd(bhi, PCIE1_BHI_IMGADDR_HIGH), pcie1_rd(bhi, PCIE1_BHI_IMGADDR_LOW),
        pcie1_rd(bhi, PCIE1_BHI_IMGSIZE));
    uint64_t doorbell_ns = pcie1_now_ns();
    printf("SWEET PCIE1: BHI attempt=%u doorbell after link=%llu ms\n", attempt,
        pcie1_link_up_ns && doorbell_ns >= pcie1_link_up_ns ?
        (doorbell_ns - pcie1_link_up_ns) / 1000000ull : UINT64_MAX);
    pcie1_wr(bhi, PCIE1_BHI_IMGTXDB, seq);

    for (unsigned ms = 0; ms < PCIE1_SBL_TIMEOUT_MS; ++ms) {
        status = pcie1_rd(bhi, PCIE1_BHI_STATUS) & PCIE1_BHI_STATUS_MASK;
        if (status == PCIE1_BHI_STATUS_SUCCESS || status == PCIE1_BHI_STATUS_ERROR) break;
        delay(1000);
    }
    if (status == PCIE1_BHI_STATUS_ERROR) {
        ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
        printf("SWEET PCIE1: BHI attempt=%u error status=%#x code=%#x ee=%u MHISTATUS=%#x ERRDBG=%#x/%#x/%#x\n",
            attempt, status, pcie1_rd(bhi, PCIE1_BHI_ERRCODE), ee,
            pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS),
            pcie1_rd(bhi, PCIE1_BHI_ERRDBG1), pcie1_rd(bhi, PCIE1_BHI_ERRDBG2),
            pcie1_rd(bhi, PCIE1_BHI_ERRDBG3));
        pcie1_rc_error_status("after BHI error");
        pcie1_sbl_uncertain = false;
        return EIO;
    }
    if (status != PCIE1_BHI_STATUS_SUCCESS) {
        printf("SWEET PCIE1: BHI attempt=%u timeout status=%#x; retaining DMA buffer and bus master\n",
            attempt, status);
        return ETIMEDOUT;
    }
    printf("SWEET PCIE1: BHI attempt=%u transfer success seq=%u; waiting for SBL EE\n", attempt, seq);
    for (unsigned ms = 0; ms < PCIE1_SBL_TIMEOUT_MS; ++ms) {
        ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
        if (ee != PCIE1_BHI_EE_PBL) break;
        delay(1000);
    }
    if (ee != PCIE1_BHI_EE_PBL) pcie1_sbl_uncertain = false;
    printf("SWEET PCIE1: BHI attempt=%u final EE=%u MHI state=%#x\n", attempt, ee,
        pcie1_rd(pcie1_mhi, PCIE1_MHI_GLOBAL + PCIE1_MHI_STATUS));
    return ee == PCIE1_BHI_EE_PBL ? ETIMEDOUT : 0;
}

static int
pcie1_bhi_recover(void)
{
    printf("SWEET PCIE1: BHI recovery: asserting PERST, full RC/PHY re-init, then restarting power/link sequence\n");
    if (!pcie1_gpio(PCIE1_PERST, 0, 1, true, false)) return EIO;
    delay(10000);
    pcie1_step(4, "retry resets+clocks");
    if (!pcie1_reinit_rc()) return EIO;
    if (pcie1_stop_step(4)) return ECANCELED;
    pcie1_step(5, "retry PHY");
    pcie1_apply_phy();
    if (!pcie1_wait_phy()) return EIO;
    if (pcie1_stop_step(5)) return ECANCELED;
    pcie1_step(6, "retry SDX55 reset pulse/AP2MDM");
    if (pcie1_modem_power_on() != 0) return EIO;
    if (pcie1_stop_step(6)) return ECANCELED;
    pcie1_step(7, "retry PERST+link");
    if (!pcie1_train_link()) return ENXIO;
    if (pcie1_stop_step(7)) return ECANCELED;
    pcie1_step(8, "retry BAR/MHI");
    if (!pcie1_assign_bar0() || !pcie1_mhi_init()) return ENXIO;
    if (pcie1_stop_step(8)) return ECANCELED;
    uint32_t ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
    printf("SWEET PCIE1: BHI recovery relinked; EE=%u MHISTATUS=%#x\n", ee,
        pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS));
    return ee == PCIE1_BHI_EE_PBL ? 0 : EBUSY;
}

static int
pcie1_bhi_write(struct uio *uio)
{
    size_t len = (size_t)uio->uio_resid_64;
    vm_size_t bounce_size;
    void *bounce;
    int error;

    if (!pcie1_prepared || len == 0 || len > PCIE1_SBL_MAX || uio->uio_offset != 0)
        return EINVAL;
    if (!pcie1_dma_opt_in) {
        printf("SWEET PCIE1: BHI blocked; set sweetpcie1dma=1 only after confirming RC1 SMMU bypass\n");
        return EPERM;
    }
    if (pcie1_sbl_uncertain) {
        printf("SWEET PCIE1: BHI blocked after a timed-out transfer; endpoint DMA state is unknown\n");
        return EBUSY;
    }

    error = pcie1_map_dma_pool();
    if (error) {
        printf("SWEET PCIE1: cacheable MHI low DMA pool map failed pa=%#llx bytes=%#llx\n",
            PCIE1_MHI_POOL_PA, PCIE1_MHI_POOL_SIZE);
        return error;
    }
    if (!pcie1_sbl_kva) {
        /* ml_io_map provides an uncached device mapping for this fixed DDR pool. */
        pcie1_sbl_kva = ml_io_map((vm_offset_t)PCIE1_MHI_POOL_PA, PCIE1_SBL_MAX);
        if (!pcie1_sbl_kva) {
            printf("SWEET PCIE1: MHI low DMA pool map failed pa=%#llx bytes=%u\n",
                PCIE1_MHI_POOL_PA, PCIE1_SBL_MAX);
            return ENOMEM;
        }
        pcie1_sbl_pa = PCIE1_MHI_POOL_PA;
        pcie1_sbl_alloc = PCIE1_SBL_MAX;
        printf("SWEET PCIE1: MHI DMA pool pa=%#llx bytes=%#llx; stage2b pa=%#llx bytes=%#llx\n",
            pcie1_sbl_pa, pcie1_sbl_alloc, PCIE1_STAGE2B_POOL_PA, PCIE1_STAGE2B_POOL_SIZE);
    }
    bounce_size = (vm_size_t)round_page(len);
    bounce = kalloc_data(bounce_size, Z_WAITOK);
    if (!bounce) return ENOMEM;
    error = uiomove((caddr_t)bounce, (int)len, uio);
    if (error) {
        kfree_data(bounce, bounce_size);
        printf("SWEET PCIE1: SBL copy from user failed (%d)\n", error);
        return error;
    }
    vm_offset_t cached_sbl = pcie1_pool_cached_kva;
    memcpy((void *)cached_sbl, bounce, len);
    pcie1_dma_clean_invalidate(cached_sbl, (vm_size_t)round_page(len));
    __builtin_arm_dsb(0xf);
    const volatile uint8_t *pool = (const volatile uint8_t *)pcie1_sbl_kva;
    const volatile uint8_t *cached_pool = (const volatile uint8_t *)cached_sbl;
    size_t mismatch = len, cached_mismatch = len;
    for (size_t i = 0; i < len; ++i) {
        if (pool[i] != ((const uint8_t *)bounce)[i]) { mismatch = i; break; }
    }
    for (size_t i = 0; i < len; ++i) {
        if (cached_pool[i] != ((const uint8_t *)bounce)[i]) { cached_mismatch = i; break; }
    }
    if (mismatch == len) {
        printf("SWEET PCIE1: BHI pool readback ok bytes=%u\n", (unsigned)len);
    } else {
        printf("SWEET PCIE1: BHI pool readback mismatch offset=%#llx expected=%02x actual=%02x\n",
            (uint64_t)mismatch, ((const uint8_t *)bounce)[mismatch], pool[mismatch]);
    }
    if (cached_mismatch == len) {
        printf("SWEET PCIE1: BHI cacheable readback ok bytes=%u\n", (unsigned)len);
    } else {
        printf("SWEET PCIE1: BHI cacheable readback mismatch offset=%#llx expected=%02x actual=%02x\n",
            (uint64_t)cached_mismatch, ((const uint8_t *)bounce)[cached_mismatch], cached_pool[cached_mismatch]);
    }
    static const char hex[] = "0123456789abcdef";
    char first32[32 * 3];
    for (unsigned i = 0; i < 32; ++i) {
        uint8_t byte = pool[i];
        first32[i * 3] = hex[byte >> 4];
        first32[i * 3 + 1] = hex[byte & 0xf];
        first32[i * 3 + 2] = (i == 31) ? '\0' : ' ';
    }
    printf("SWEET PCIE1: BHI pool first32=%s\n", first32);
    kfree_data(bounce, bounce_size);

    /* relish83: wland turns this end off once Wi-Fi is up (`wland pcie1-off`): on again, as at boot */
    if (!(pcie1_rd(pcie1_gcc, PCIE1_GDSCR) & (1u << 31))) {
        printf("SWEET PCIE1: was off: powering it again\n");
        if (!pcie1_power_domain()) return EIO;
        pcie1_reset_blocks();
        if (!pcie1_power_clocks()) return EIO;
        pcie1_wr(pcie1_parf, 0x40u, pcie1_rd(pcie1_parf, 0x40u) & ~1u);
        pcie1_apply_phy();
        if (!pcie1_wait_phy()) return EIO;
    }
    if (pcie1_keep_modem) {
        /* relish89: it crashed and started itself again: its loader once more, but no reset pulse, which would empty its memory */
        pcie1_keep_modem = 0;
        uint32_t now = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
        printf("SWEET PCIE1: SBL without a reset (EE=%u)\n", now);
        return now == PCIE1_BHI_EE_PBL ? pcie1_bhi_submit(len, 1) : EBUSY;
    }
    pcie1_step(6, "SDX55 reset pulse/AP2MDM");
    error = pcie1_modem_power_on();
    if (error) return error;
    if (pcie1_stop_step(6)) return ECANCELED;

    pcie1_step(7, "PERST+link");
    if (!pcie1_train_link()) return ENXIO;
    if (pcie1_stop_step(7)) return ECANCELED;

    pcie1_step(8, "BAR/MHI");
    if (!pcie1_assign_bar0() || !pcie1_mhi_init()) {
        printf("SWEET PCIE1: on-demand BAR/MHI setup failed\n");
        return ENXIO;
    }
    uint32_t ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
    printf("SWEET PCIE1: on-demand MHI ready EE=%u MHISTATUS=%#x mdm2ap-status=%d\n",
        ee, pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS), pcie1_gpio_level(PCIE1_MDM2AP_STATUS));
    if (ee != PCIE1_BHI_EE_PBL) {
        printf("SWEET PCIE1: refusing SBL upload outside PBL (EE=%u)\n", ee);
        return EBUSY;
    }
    if (pcie1_stop_step(8)) return ECANCELED;

    error = pcie1_bhi_submit(len, 1);
    if (error != EIO) return error;

    printf("SWEET PCIE1: BHI recovery diagnostics EE=%u MHISTATUS=%#x ERRDBG=%#x/%#x/%#x\n",
        pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV),
        pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS),
        pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_ERRDBG1),
        pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_ERRDBG2),
        pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_ERRDBG3));
    error = pcie1_bhi_recover();
    if (error != 0) {
        printf("SWEET PCIE1: BHI recovery failed (%d); no second submit\n", error);
        return error;
    }
    return pcie1_bhi_submit(len, 2);
}

/*
 * relish85: the contexts' read and write pointers, which the SDX55 and we both write while it runs, many to a cache line: through an
 * uncached mapping, by words, once the contexts have been published. A cache line cleaned here took back what the SDX55 had just written.
 */
static vm_offset_t pcie1_ctx_unc;

static uint32_t
pcie1_ctx_rd(vm_offset_t field)
{
    return *(volatile uint32_t *)(pcie1_ctx_unc + (field - pcie1_stage2b_kva));
}

/* the low word is what the doorbell wants too */
static uint32_t
pcie1_ctx_wp(vm_offset_t field, uint64_t value)
{
    volatile uint32_t *p = (volatile uint32_t *)(pcie1_ctx_unc + (field - pcie1_stage2b_kva));
    p[0] = (uint32_t)value;
    p[1] = (uint32_t)(value >> 32);
    __builtin_arm_dsb(0xf);
    return (uint32_t)value;
}

static int
pcie1_mhi_ring_doorbell(uint32_t base_reg, unsigned ring, uint32_t value, const char *name)
{
    uint32_t offset = pcie1_rd(pcie1_mhi, base_reg);
    /* relish85: a doorbell is 64 bits (Linux mhi_write_db: the high word first); it was 4 bytes apart here, so only ring 0's was right */
    uint64_t reg = (uint64_t)offset + (uint64_t)ring * 8u;
    if (reg > pcie1_bar0_size || 8u > pcie1_bar0_size - reg) {
        printf("SWEET PCIE1: %s doorbell offset=%#llx outside BAR0 size=%#llx\n",
            name, reg, pcie1_bar0_size);
        return EINVAL;
    }
    pcie1_wr(pcie1_mhi, (uint32_t)reg + 4u, 0);
    pcie1_wr(pcie1_mhi, (uint32_t)reg, value);
    return 0;
}

/*
 * relish89: "subsystem failure reason", as OnePlus's driver sets it up for this phone (mhi,sfr-support): once the SDX55 runs its own
 * firmware, an MHI command (0x49) gives it a buffer of ours, and it writes there why, when it crashes. On relish88 it did so 2 s after its
 * start. kern.sweet_pcie1_sfr has the words.
 */
static void pcie1_mhi_more_doorbells(bool hw);
static bool pcie1_sfr_sent;
static char pcie1_sfr[PCIE1_MHI_SFR_LEN];
SYSCTL_STRING(_kern, OID_AUTO, sweet_pcie1_sfr, CTLFLAG_RD | CTLFLAG_LOCKED, pcie1_sfr, sizeof(pcie1_sfr),
    "SWEET: why the 5G modem crashed, in its own words");

static void
pcie1_sfr_service(uint32_t state, uint32_t ee)
{
    if (!pcie1_mhi_ready || !pcie1_ctx_unc) return;
    volatile uint32_t *said = (volatile uint32_t *)(pcie1_ctx_unc + PCIE1_MHI_SFR_OFF);
    if (!pcie1_sfr_sent && ee == 2 && state == PCIE1_MHI_STATE_M0) {
        pcie1_sfr_sent = true;
        pcie1_mhi_more_doorbells(true);
        for (unsigned i = 0; i < PCIE1_MHI_SFR_LEN / 4u; ++i) said[i] = 0;
        struct pcie1_mhi_tre *tre = (struct pcie1_mhi_tre *)(pcie1_stage2b_kva + pcie1_cmd_ring.off +
            pcie1_cmd_ring.write_index * sizeof(*tre));
        tre->ptr = PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_SFR_OFF;
        tre->dword0 = PCIE1_MHI_SFR_LEN - 1u;
        tre->dword1 = 0x49u << 16;
        pcie1_cmd_ring.write_index = (pcie1_cmd_ring.write_index + 1u) % pcie1_cmd_ring.entries;
        pcie1_dma_clean_invalidate((vm_offset_t)tre, sizeof(*tre));
        __builtin_arm_dsb(0xf);
        const uint32_t wp = pcie1_ctx_wp((vm_offset_t)&pcie1_cmd_ctx->wp,
            PCIE1_STAGE2B_POOL_PA + pcie1_cmd_ring.off + (uint64_t)pcie1_cmd_ring.write_index * sizeof(*tre));
        pcie1_wr(pcie1_mhi, PCIE1_MHI_CRDB + 4u, 0);
        pcie1_wr(pcie1_mhi, PCIE1_MHI_CRDB, wp);
        printf("SWEET PCIE1: its own firmware runs: told it where to write why it crashes\n");
        return;                         /* its answer is a command completion event */
    }
    if (pcie1_sfr_sent && pcie1_sfr[0] == 0 && said[0] != 0) {
        uint32_t w[PCIE1_MHI_SFR_LEN / 4u];
        delay(2000);                    /* all of it */
        for (unsigned i = 0; i < PCIE1_MHI_SFR_LEN / 4u; ++i) w[i] = said[i];
        memcpy(pcie1_sfr, w, sizeof(pcie1_sfr));
        pcie1_sfr[sizeof(pcie1_sfr) - 1] = 0;
        printf("SWEET PCIE1: the SDX55 CRASHED: %s\n", pcie1_sfr);
    }
}

static int
pcie1_mhi_event_poll(void)
{
    int processed = 0;
    uint32_t status = pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS);
    uint32_t state = (status >> PCIE1_MHI_STATE_SHIFT) & 0xffu;
    uint32_t ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
    pcie1_mhi_state_value = state;
    pcie1_mhi_ee_value = ee;
    if (state != pcie1_mhi_last_state || ee != pcie1_mhi_last_ee) {
        printf("SWEET PCIE1: MHI state=%u status=%#x EE=%u\n", state, status, ee);
        pcie1_mhi_last_state = state;
        pcie1_mhi_last_ee = ee;
    }
    pcie1_sfr_service(state, ee);
    for (unsigned er = 0; er <= PCIE1_IPC_ER; ++er) {
        struct pcie1_mhi_ring_state *ring = &pcie1_event_ring[er];
        volatile struct pcie1_mhi_event_ctx *ctx = &pcie1_event_ctx[er];
        pcie1_dma_clean_invalidate(pcie1_stage2b_kva + ring->off,
            (vm_size_t)ring->entries * sizeof(struct pcie1_mhi_tre));
        /* relish85: the device moves the context's rp as it writes events; wp is ours, the room it has (it was the other way round) */
        uint64_t device_wp = pcie1_ctx_rd((vm_offset_t)&ctx->rp);
        __builtin_arm_dsb(0xf);
        pcie1_dma_clean_invalidate(pcie1_stage2b_kva + ring->off,
            (vm_size_t)ring->entries * sizeof(struct pcie1_mhi_tre));
        uint64_t base = PCIE1_STAGE2B_POOL_PA + ring->off;
        uint64_t end = base + (uint64_t)ring->entries * sizeof(struct pcie1_mhi_tre);
        if (device_wp < base || device_wp >= end || ((device_wp - base) % sizeof(struct pcie1_mhi_tre)))
            continue;
        uint32_t wp = (uint32_t)((device_wp - base) / sizeof(struct pcie1_mhi_tre));
        while (ring->read_index != wp) {
            volatile struct pcie1_mhi_tre *event = (volatile struct pcie1_mhi_tre *)(
                pcie1_stage2b_kva + ring->off + ring->read_index * sizeof(*event));
            uint32_t d0 = event->dword0, d1 = event->dword1;
            uint32_t type = (d1 >> 16) & 0xffu;
            uint32_t chid = d1 >> 24;
            uint32_t code = d0 >> 24;
            uint32_t length = d0 & 0xffffu;
            uint64_t ptr = event->ptr;
            if (type == PCIE1_MHI_EVT_STATE) {
                printf("SWEET PCIE1: MHI state-change event state=%u\n", code);
            } else if (type == PCIE1_MHI_EVT_EE) {
                printf("SWEET PCIE1: MHI EE event EE=%u\n", code);
                if (code == PCIE1_MHI_EE_SBL) pcie1_sbl_ee_event = true;
            } else if (type == PCIE1_MHI_EVT_CMD) {
                if (ptr == pcie1_mhi_cmd_at) {          /* not the answer to pcie1_sfr_service's command */
                    pcie1_mhi_cmd_code = code;
                    pcie1_mhi_cmd_done = true;
                }
                printf("SWEET PCIE1: MHI command completion code=%u ptr=%#llx\n", code, ptr);
            } else if (type == PCIE1_MHI_EVT_XFER && (chid == 2 || chid == 3)) {
                struct pcie1_mhi_ring_state *tr = chid == 2 ? &pcie1_ul_ring : &pcie1_dl_ring;
                uint64_t trbase = PCIE1_STAGE2B_POOL_PA + tr->off;
                uint64_t trbytes = (uint64_t)tr->entries * sizeof(struct pcie1_mhi_tre);
                if (ptr >= trbase && ptr < trbase + trbytes && ((ptr - trbase) % sizeof(struct pcie1_mhi_tre)) == 0) {
                    unsigned slot = (unsigned)((ptr - trbase) / sizeof(struct pcie1_mhi_tre));
                    if (chid == 2) {
                        pcie1_ul_done_len = length;
                        pcie1_ul_inflight = false;
                        if (code >= 0x10u) {
                            pcie1_ul_done_len = UINT32_MAX;
                            printf("SWEET PCIE1: Sahara UL slot=%u refused, completion=%u\n", slot, code);
                        }
                    } else if (code >= 0x10u) {
                        printf("SWEET PCIE1: Sahara DL slot=%u refused, completion=%u\n", slot, code);
                    } else if (length <= PCIE1_MHI_PACKET_MAX) {
                        pcie1_dl_len[slot] = length;
                        pcie1_dl_ready[slot] = true;
                        if (pcie1_sahara_lines++ < 40) printf("SWEET PCIE1: Sahara DL packet slot=%u bytes=%u completion=%u\n", slot, length, code);
                    } else {
                        printf("SWEET PCIE1: Sahara DL invalid length=%u slot=%u\n", length, slot);
                    }
                } else {
                    printf("SWEET PCIE1: MHI transfer event ch=%u code=%u len=%u invalid TRE=%#llx\n",
                        chid, code, length, ptr);
                }
            } else if (type == PCIE1_MHI_EVT_XFER && (chid == PCIE1_IPC_UL || chid == PCIE1_IPC_DL)) {
                const struct pcie1_mhi_ring_state *tr = chid == PCIE1_IPC_UL ? &pcie1_ipc_ul : &pcie1_ipc_dl;
                const uint64_t at = ptr - (PCIE1_STAGE2B_POOL_PA + tr->off);
                const unsigned slot = (unsigned)(at / sizeof(struct pcie1_mhi_tre));
                if (at >= PCIE1_MHI_RING_ENTRIES * sizeof(struct pcie1_mhi_tre) || at % sizeof(struct pcie1_mhi_tre) || code >= 0x10u ||
                    length > PCIE1_MHI_PACKET_MAX) {
                    printf("SWEET PCIE1: IPCR ch=%u code=%u len=%u ptr=%#llx\n", chid, code, length, ptr);
                    if (at < PCIE1_MHI_RING_ENTRIES * sizeof(struct pcie1_mhi_tre) && at % sizeof(struct pcie1_mhi_tre) == 0) {
                        /* this buffer is done with all the same: an empty packet, or the reader would wait at it for good */
                        if (chid == PCIE1_IPC_UL) {
                            if (pcie1_ipc_busy) pcie1_ipc_busy--;
                        } else {
                            pcie1_ipc_len[slot] = 0;
                            pcie1_ipc_more[slot] = false;
                            pcie1_ipc_full[slot] = true;
                        }
                    }
                } else if (chid == PCIE1_IPC_UL) {
                    if (pcie1_ipc_busy) pcie1_ipc_busy--;
                } else {
                    pcie1_ipc_len[slot] = length;
                    pcie1_ipc_more[slot] = code == 3u;          /* overflow: the packet goes on in the next buffer */
                    pcie1_ipc_full[slot] = true;
                }
            } else {
                printf("SWEET PCIE1: MHI event ring=%u type=%u ch=%u code=%u len=%u ptr=%#llx\n",
                    er, type, chid, code, length, ptr);
            }
            ring->read_index = (ring->read_index + 1u) % ring->entries;
            ring->write_index = (ring->write_index + 1u) % ring->entries;     /* the entry just read is free again */
            if (pcie1_mhi_ring_doorbell(PCIE1_MHI_ERDBOFF, er, pcie1_ctx_wp((vm_offset_t)&ctx->wp,
                base + (uint64_t)ring->write_index * sizeof(struct pcie1_mhi_tre)), "event-ring") != 0)
                return processed;
            processed++;
        }
    }
    return processed;
}

static int
pcie1_mhi_command(uint32_t chid, uint32_t command)
{
    struct pcie1_mhi_tre *tre;
    uint64_t base = PCIE1_STAGE2B_POOL_PA + pcie1_cmd_ring.off;
    pcie1_mhi_cmd_done = false;
    pcie1_mhi_cmd_at = base + (uint64_t)pcie1_cmd_ring.write_index * sizeof(*tre);
    tre = (struct pcie1_mhi_tre *)(pcie1_stage2b_kva + pcie1_cmd_ring.off +
        pcie1_cmd_ring.write_index * sizeof(*tre));
    tre->ptr = 0;
    tre->dword0 = 0;
    tre->dword1 = (chid << 24) | (command << 16);
    pcie1_cmd_ring.write_index = (pcie1_cmd_ring.write_index + 1u) % pcie1_cmd_ring.entries;
    pcie1_dma_clean_invalidate((vm_offset_t)tre, sizeof(*tre));
    __builtin_arm_dsb(0xf);
    const uint32_t cmd_wp = pcie1_ctx_wp((vm_offset_t)&pcie1_cmd_ctx->wp,
        base + (uint64_t)pcie1_cmd_ring.write_index * sizeof(*tre));
    __builtin_arm_dsb(0xf);
    if (PCIE1_MHI_CRDB > pcie1_bar0_size || sizeof(uint32_t) > pcie1_bar0_size - PCIE1_MHI_CRDB)
        return EINVAL;
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CRDB + 4u, 0);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CRDB, cmd_wp);
    printf("SWEET PCIE1: MHI command START_CHAN ch=%u wp=%#x\n", chid, cmd_wp);
    for (unsigned ms = 0; ms < 5000 && !pcie1_mhi_cmd_done; ++ms) {
        (void)pcie1_mhi_event_poll();
        if (!pcie1_mhi_cmd_done) delay(1000);
    }
    if (!pcie1_mhi_cmd_done) {
        printf("SWEET PCIE1: MHI command ch=%u timed out\n", chid);
        return ETIMEDOUT;
    }
    if (pcie1_mhi_cmd_code != 1) {
        printf("SWEET PCIE1: MHI command ch=%u completion error=%u\n", chid, pcie1_mhi_cmd_code);
        return EIO;
    }
    return 0;
}

/*
 * relish84: the SDX55's SBL sets its PCIe up anew. The link drops and trains again by itself (PARF LTSSM 0x111, L0, on 2026-12-27), but
 * the endpoint has forgotten its BAR and its command register, so everything read 0xffffffff and stage 2b gave up. Give it both again.
 */
static bool
pcie1_sbl_relink(void)
{
    uint32_t elbi = 0, dbi = 0, id = 0xffffffffu;
    if (!(pcie1_rd(pcie1_gcc, PCIE1_GDSCR) & (1u << 31))) {
        /* relish86: wland turns this end off once Wi-Fi is up (it costs ~80 mA). On again beside an SDX55 that went on running:
         * no reset and no PERST pulse, only the link's training */
        printf("SWEET PCIE1: this end was off: training the link to the running SDX55 again\n");
        if (!pcie1_power_domain()) return false;
        pcie1_reset_blocks();
        if (!pcie1_power_clocks()) return false;
        pcie1_wr(pcie1_parf, 0x40u, pcie1_rd(pcie1_parf, 0x40u) & ~1u);
        pcie1_apply_phy();
        if (!pcie1_wait_phy() || !pcie1_train_link()) return false;
    }
    for (unsigned ms = 0; ms < 5000; ++ms) {
        elbi = pcie1_rd(pcie1_elbi, PCIE1_ELBI_STATUS);
        dbi = pcie1_rd(pcie1_dm, 0x80u);
        if ((elbi & PCIE1_XMLH_LINK_UP) && (dbi & PCIE1_DBI_LINK_UP)) {
            id = pcie1_rd(pcie1_conf, 0x00u);
            if (id != 0xffffffffu && id != 0) break;
        }
        delay(1000);
    }
    printf("SWEET PCIE1: in SBL: LTSSM=%#x ELBI=%#x DBI=%#x id=%#x command=%#x BAR0=%#x MHISTATUS=%#x\n",
        pcie1_rd(pcie1_parf, 0x1b0u), elbi, dbi, id, pcie1_rd(pcie1_conf, PCIE1_CFG_COMMAND),
        pcie1_rd(pcie1_conf, PCIE1_CFG_BAR0), pcie1_mhi ? pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS) : 0);
    if (id == 0xffffffffu || id == 0) return false;
    if (pcie1_mhi && pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS) != 0xffffffffu) return true;
    const uint64_t before = pcie1_bar0_pa;
    if (!pcie1_assign_bar0()) return false;
    if (pcie1_bar0_pa != before) pcie1_mhi = 0;
    if (!pcie1_mhi_init()) return false;
    pcie1_wr(pcie1_conf, PCIE1_CFG_COMMAND, (pcie1_rd(pcie1_conf, PCIE1_CFG_COMMAND) & 0xffffu) |
        PCIE1_CMD_MEMORY | PCIE1_CMD_MASTER);
    for (unsigned ms = 0; ms < 5000 && !(pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS) & PCIE1_MHI_READY); ++ms) delay(1000);
    return true;
}

/*
 * relish90: what the SDX55's own firmware reads from us as it starts, as OnePlus's driver sets it up for this phone (its device tree,
 * sm8150-mhi.dtsi and sm8150-sdxprairie.dtsi). Its loader only needed two event rings; its firmware takes the rings of its data hardware
 * to be NER - NHWER up to NER - 1, which with our 2 and 0 was 2 up to 1, and crashed 0.2 s after its start.
 */
/* rings the phone keeps itself; the others (7, 9 to 12) belong to parts of Android and stay empty */
static const struct { uint8_t er, intmod; } pcie1_more_rings[] = {
    { 2, 0 }, { 3, 0 }, { 4, 0 }, { 5, 5 }, { 6, 5 }, { 8, 5 }, { 13, 1 }, { 14, 0 } };
static const struct { uint8_t ch, dir, er, burst; } pcie1_more_chans[] = {
    { 0, 1, 2, 2 }, { 1, 2, 2, 2 }, { 4, 1, 1, 2 }, { 5, 2, 3, 2 }, { 8, 1, 1, 2 }, { 9, 2, 1, 2 }, { 10, 1, 1, 2 }, { 11, 2, 1, 2 },
    { 14, 1, 1, 2 }, { 15, 2, 2, 2 }, { 16, 1, 3, 2 }, { 17, 2, 3, 2 }, { 18, 1, 1, 2 }, { 19, 2, 1, 2 }, { 20, 1, 2, 2 }, { 21, 2, 2, 2 },
    { 22, 1, 2, 2 }, { 23, 2, 2, 2 }, { 25, 2, 1, 2 }, { 26, 1, 3, 2 }, { 27, 2, 3, 2 }, { 32, 1, 3, 2 }, { 33, 2, 3, 2 },
    { 100, 1, 5, 3 }, { 101, 2, 6, 3 }, { 103, 2, 8, 2 }, { 109, 1, 13, 2 }, { 110, 2, 14, 2 } };

static void
pcie1_mhi_more_contexts(void)
{
    bzero((void *)(pcie1_stage2b_kva + PCIE1_MHI_EVX_OFF), PCIE1_MHI_NER * 0x1000u);
    for (unsigned i = 0; i < sizeof(pcie1_more_rings) / sizeof(pcie1_more_rings[0]); ++i) {
        const unsigned er = pcie1_more_rings[i].er;
        const uint64_t base = PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_EVX_OFF + er * 0x1000u;
        pcie1_event_ctx[er].intmod = (uint32_t)pcie1_more_rings[i].intmod << 16;
        pcie1_event_ctx[er].ertype = PCIE1_MHI_ER_TYPE_VALID;
        pcie1_event_ctx[er].msivec = er;
        pcie1_event_ctx[er].rbase = base;
        pcie1_event_ctx[er].rlen = PCIE1_MHI_EVENT_ENTRIES * sizeof(struct pcie1_mhi_tre);
        pcie1_event_ctx[er].rp = base;
        pcie1_event_ctx[er].wp = base + (PCIE1_MHI_EVENT_ENTRIES - 1u) * sizeof(struct pcie1_mhi_tre);
    }
    for (unsigned i = 0; i < sizeof(pcie1_more_chans) / sizeof(pcie1_more_chans[0]); ++i) {
        struct pcie1_mhi_chan_ctx *ctx = &pcie1_chan_ctx[pcie1_more_chans[i].ch];
        ctx->chcfg = (uint32_t)pcie1_more_chans[i].burst << 8;          /* DISABLED until it is started */
        ctx->chtype = pcie1_more_chans[i].dir;
        ctx->erindex = pcie1_more_chans[i].er;
    }
    pcie1_dma_clean_invalidate(pcie1_stage2b_kva + PCIE1_MHI_EVX_OFF, PCIE1_MHI_NER * 0x1000u);
}

/* rings 2 to 4 once it is set up, those of its data hardware (from 5 on) once its own firmware runs, as Linux does */
static void
pcie1_mhi_more_doorbells(bool hw)
{
    for (unsigned i = 0; i < sizeof(pcie1_more_rings) / sizeof(pcie1_more_rings[0]); ++i) {
        const unsigned er = pcie1_more_rings[i].er;
        if ((er >= PCIE1_MHI_NER - PCIE1_MHI_NHWER) == hw)
            (void)pcie1_mhi_ring_doorbell(PCIE1_MHI_ERDBOFF, er, (uint32_t)pcie1_event_ctx[er].wp, "event-ring");
    }
}

/* message-signalled interrupts, on as with Linux, into memory of ours */
static void
pcie1_msi_on(void)
{
    unsigned at = pcie1_rd(pcie1_conf, 0x34u) & 0xfcu;
    for (unsigned n = 0; at != 0 && n < 48; ++n) {
        const uint32_t head = pcie1_rd(pcie1_conf, at);
        if ((head & 0xffu) != 5u) {
            at = (head >> 8) & 0xfcu;
            continue;
        }
        const uint32_t can = (head >> 17) & 7u;
        const bool wide = (head & (1u << 23)) != 0;
        pcie1_wr(pcie1_conf, at + 4u, (uint32_t)(PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_MSI_OFF));
        if (wide) pcie1_wr(pcie1_conf, at + 8u, 0);
        pcie1_wr(pcie1_conf, at + (wide ? 12u : 8u), 0);
        pcie1_wr(pcie1_conf, at, (head & ~(7u << 20)) | ((can > 5u ? 5u : can) << 20) | (1u << 16));
        printf("SWEET PCIE1: MSI on (%u messages): %#x\n", 1u << can, pcie1_rd(pcie1_conf, at));
        return;
    }
    printf("SWEET PCIE1: the SDX55 has no MSI capability\n");
}

static int
pcie1_mhi_start_sahara(void)
{
    uint32_t status, ee;
    int error;
    uint64_t pool_end = PCIE1_STAGE2B_POOL_PA + PCIE1_STAGE2B_POOL_SIZE - 1u;
    if (!pcie1_dma_opt_in) return EPERM;
    if (pcie1_mhi_ready) return 0;
    if (!pcie1_sbl_relink()) return ENXIO;
    ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
    if (ee != PCIE1_MHI_EE_SBL) {
        printf("SWEET PCIE1: MHI Sahara start requires SBL EE=1, found %u\n", ee);
        return EBUSY;
    }
    status = pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS);
    if (!(status & PCIE1_MHI_READY)) {
        printf("SWEET PCIE1: MHI not READY before context setup status=%#x\n", status);
        return EBUSY;
    }
    if (!pcie1_pool_cached_kva && pcie1_map_dma_pool() != 0) {
        printf("SWEET PCIE1: stage2b cacheable low-pool map failed pa=%#llx bytes=%#llx\n",
            PCIE1_STAGE2B_POOL_PA, PCIE1_MHI_POOL_MAP_SIZE);
        return ENOMEM;
    }
    pcie1_stage2b_kva = pcie1_pool_cached_kva + (vm_offset_t)PCIE1_SBL_MAX;
    if (!pcie1_ctx_unc) pcie1_ctx_unc = ml_io_map((vm_offset_t)PCIE1_STAGE2B_POOL_PA, 0x10000u);
    if (!pcie1_ctx_unc) return ENOMEM;
    bzero((void *)pcie1_stage2b_kva, 0x300000u);
    pcie1_chan_ctx = (struct pcie1_mhi_chan_ctx *)(pcie1_stage2b_kva + PCIE1_MHI_CTX_OFF);
    pcie1_event_ctx = (struct pcie1_mhi_event_ctx *)(pcie1_stage2b_kva + PCIE1_MHI_EVCTX_OFF);
    pcie1_cmd_ctx = (struct pcie1_mhi_cmd_ctx *)(pcie1_stage2b_kva + PCIE1_MHI_CMDCTX_OFF);
    pcie1_cmd_ring = (struct pcie1_mhi_ring_state){ PCIE1_MHI_CMDRING_OFF, PCIE1_MHI_RING_ENTRIES, 0, 0 };
    pcie1_event_ring[0] = (struct pcie1_mhi_ring_state){ PCIE1_MHI_EV0_OFF, PCIE1_MHI_EVENT_ENTRIES, 0, 0 };
    pcie1_event_ring[1] = (struct pcie1_mhi_ring_state){ PCIE1_MHI_EV1_OFF, PCIE1_MHI_EVENT_ENTRIES, 0, 0 };
    pcie1_event_ring[PCIE1_IPC_ER] = (struct pcie1_mhi_ring_state){ PCIE1_MHI_EVX_OFF + PCIE1_IPC_ER * 0x1000u, PCIE1_MHI_EVENT_ENTRIES, 0,
        PCIE1_MHI_EVENT_ENTRIES - 1u };
    pcie1_ipc_started = false;
    pcie1_ul_ring = (struct pcie1_mhi_ring_state){ PCIE1_MHI_ULRING_OFF, PCIE1_MHI_RING_ENTRIES, 0, 0 };
    pcie1_dl_ring = (struct pcie1_mhi_ring_state){ PCIE1_MHI_DLRING_OFF, PCIE1_MHI_RING_ENTRIES, 0, 0 };
    bzero(pcie1_dl_ready, sizeof(pcie1_dl_ready));
    bzero(pcie1_dl_len, sizeof(pcie1_dl_len));
    for (unsigned i = 0; i < PCIE1_MHI_RING_ENTRIES; ++i) pcie1_dl_bufslot[i] = i;
    pcie1_ul_inflight = false;
    pcie1_sfr_sent = false;

    /* Control ring 0 plus dedicated data ring 1 for the SBL Sahara channels. */
    for (unsigned er = 0; er < PCIE1_MHI_EVENT_RINGS; ++er) {
        uint64_t base = PCIE1_STAGE2B_POOL_PA + pcie1_event_ring[er].off;
        pcie1_event_ctx[er].intmod = 0;
        pcie1_event_ctx[er].ertype = PCIE1_MHI_ER_TYPE_VALID;
        pcie1_event_ctx[er].msivec = 0;
        pcie1_event_ctx[er].rbase = base;
        pcie1_event_ctx[er].rlen = PCIE1_MHI_EVENT_ENTRIES * sizeof(struct pcie1_mhi_tre);
        pcie1_event_ctx[er].rp = base;
        /* all but one entry are the device's to fill, or it can never send one */
        pcie1_event_ring[er].write_index = PCIE1_MHI_EVENT_ENTRIES - 1u;
        pcie1_event_ctx[er].wp = base + (PCIE1_MHI_EVENT_ENTRIES - 1u) * sizeof(struct pcie1_mhi_tre);
    }
    pcie1_cmd_ctx->rbase = PCIE1_STAGE2B_POOL_PA + pcie1_cmd_ring.off;
    pcie1_cmd_ctx->rlen = PCIE1_MHI_RING_ENTRIES * sizeof(struct pcie1_mhi_tre);
    pcie1_cmd_ctx->rp = pcie1_cmd_ctx->wp = pcie1_cmd_ctx->rbase;
    for (unsigned chid = 2; chid <= 3; ++chid) {
        struct pcie1_mhi_chan_ctx *ctx = &pcie1_chan_ctx[chid];
        struct pcie1_mhi_ring_state *ring = chid == 2 ? &pcie1_ul_ring : &pcie1_dl_ring;
        uint64_t base = PCIE1_STAGE2B_POOL_PA + ring->off;
        ctx->chcfg = 1u | (PCIE1_MHI_DB_BRST_DISABLE << 8); /* ENABLED, no doorbell burst. */
        ctx->chtype = chid == 2 ? 1u : 2u; /* outbound / inbound */
        /* Linux's SDX55 SBL profile uses dedicated event ring 1 for SAHARA. */
        ctx->erindex = PCIE1_MHI_SAHARA_EVENT_RING;
        ctx->rbase = base;
        ctx->rlen = PCIE1_MHI_RING_ENTRIES * sizeof(struct pcie1_mhi_tre);
        ctx->rp = ctx->wp = base;
    }
    pcie1_mhi_more_contexts();
    pcie1_msi_on();
    /* Prepost 31 DL receive buffers (one descriptor remains as the ring guard). */
    for (unsigned i = 0; i < PCIE1_MHI_RING_ENTRIES - 1u; ++i) {
        struct pcie1_mhi_tre *tre = (struct pcie1_mhi_tre *)(pcie1_stage2b_kva +
            pcie1_dl_ring.off + i * sizeof(*tre));
        tre->ptr = PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_DLBUF_OFF +
            (uint64_t)i * PCIE1_MHI_PACKET_MAX;
        tre->dword0 = PCIE1_MHI_PACKET_MAX;
        tre->dword1 = (PCIE1_MHI_XFER_TYPE << 16) | (1u << 9) | (1u << 8);
        pcie1_dl_ring.write_index++;
    }
    pcie1_dl_ring.write_index %= pcie1_dl_ring.entries;
    pcie1_chan_ctx[3].wp = PCIE1_STAGE2B_POOL_PA + pcie1_dl_ring.off +
        (uint64_t)pcie1_dl_ring.write_index * sizeof(struct pcie1_mhi_tre);

    /* Publish the initial contexts, rings and receive descriptors to RC1. */
    pcie1_dma_clean_invalidate(pcie1_stage2b_kva, 0x300000u);
    __builtin_arm_dsb(0xf);
    pcie1_sbl_ee_event = false;
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CCABAP_HI, 0);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CCABAP_LO, (uint32_t)(PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_CTX_OFF));
    pcie1_wr(pcie1_mhi, PCIE1_MHI_ECABAP_HI, 0);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_ECABAP_LO, (uint32_t)(PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_EVCTX_OFF));
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CRCBAP_HI, 0);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CRCBAP_LO, (uint32_t)(PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_CMDCTX_OFF));
    uint32_t cfg = pcie1_rd(pcie1_mhi, PCIE1_MHI_MHICFG);
    cfg = (cfg & ~(PCIE1_MHI_NER_MASK | 0xff000000u)) | (PCIE1_MHI_NER << PCIE1_MHI_NER_SHIFT) | (PCIE1_MHI_NHWER << 24);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_MHICFG, cfg);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CTRLBASE_HI, 0);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CTRLBASE_LO, (uint32_t)PCIE1_MHI_POOL_PA);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CTRLLIMIT_HI, 0);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CTRLLIMIT_LO, (uint32_t)pool_end);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_DATABASE_HI, 0);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_DATABASE_LO, (uint32_t)PCIE1_MHI_POOL_PA);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_DATALIMIT_HI, 0);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_DATALIMIT_LO, (uint32_t)pool_end);
    for (unsigned er = 0; er < PCIE1_MHI_EVENT_RINGS; ++er) {
        if (pcie1_mhi_ring_doorbell(PCIE1_MHI_ERDBOFF, er,
            (uint32_t)pcie1_event_ctx[er].wp, "event-ring-init") != 0)
            return EINVAL;
    }
    pcie1_mhi_more_doorbells(false);
    printf("SWEET PCIE1: MHI contexts/rings pool=%#llx..%#llx CCA=%#llx ECA=%#llx CRC=%#llx; SDX55 SBL ch2/ch3 event-ring=1\n",
        PCIE1_STAGE2B_POOL_PA, pool_end,
        PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_CTX_OFF,
        PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_EVCTX_OFF,
        PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_CMDCTX_OFF);
    uint32_t ctrl = pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRL);
    ctrl = (ctrl & ~(PCIE1_MHI_STATE_MASK | PCIE1_MHI_CTRL_RESET)) |
        (PCIE1_MHI_STATE_M0 << PCIE1_MHI_STATE_SHIFT);
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CTRL, ctrl);
    printf("SWEET PCIE1: MHI requested M0 ctrl=%#x\n", ctrl);
    bool in_m0 = false;
    for (unsigned ms = 0; ms < 5000; ++ms) {
        (void)pcie1_mhi_event_poll();
        status = pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS);
        ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
        if (((status >> PCIE1_MHI_STATE_SHIFT) & 0xffu) == PCIE1_MHI_STATE_M0 && ee == PCIE1_MHI_EE_SBL) {
            in_m0 = true;
            break;
        }
        delay(1000);
    }
    if (!in_m0) {
        printf("SWEET PCIE1: MHI M0/SBL wait timed out status=%#x EE=%u ctrl=%#x LTSSM=%#x event rp=%#x/%#x\n", status, ee,
            pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRL), pcie1_rd(pcie1_parf, 0x1b0u), 
            pcie1_ctx_rd((vm_offset_t)&pcie1_event_ctx[0].rp), pcie1_ctx_rd((vm_offset_t)&pcie1_event_ctx[1].rp));
        return ETIMEDOUT;
    }
    printf("SWEET PCIE1: MHI reached M0 in SBL EE; waiting for SBL EE event\n");
    /* stay in M0 while we load it (Linux wake_db: doorbell 127) */
    (void)pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, 127u, 1u, "wake");
    /* SBL EE may have been announced before the host event ring was installed. */
    for (unsigned ms = 0; ms < 1000; ++ms) {
        (void)pcie1_mhi_event_poll();
        if (pcie1_sbl_ee_event) break;
        delay(1000);
    }
    if (!pcie1_sbl_ee_event) {
        printf("SWEET PCIE1: no queued SBL EE event; confirmed BHI EE register=%u, continuing\n",
            pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV));
    }
    for (unsigned i = 0; i < PCIE1_MHI_RING_ENTRIES; ++i) {
        struct pcie1_mhi_tre *tre = (struct pcie1_mhi_tre *)(pcie1_stage2b_kva +
            pcie1_ul_ring.off + i * sizeof(*tre));
        tre->ptr = PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_ULBUF_OFF +
            (uint64_t)i * PCIE1_MHI_PACKET_MAX;
        tre->dword0 = 0;
        tre->dword1 = 0;
    }
    pcie1_ul_ring.write_index = 0;
    (void)pcie1_ctx_wp((vm_offset_t)&pcie1_chan_ctx[2].wp, PCIE1_STAGE2B_POOL_PA + pcie1_ul_ring.off);
    pcie1_dma_clean_invalidate(pcie1_stage2b_kva + pcie1_ul_ring.off,
        PCIE1_MHI_RING_ENTRIES * sizeof(struct pcie1_mhi_tre));
    pcie1_mhi_ready = true;
    error = pcie1_mhi_command(2, PCIE1_MHI_CMD_START);
    if (error != 0) {
        pcie1_mhi_ready = false;
        return error;
    }
    error = pcie1_mhi_command(3, PCIE1_MHI_CMD_START);
    if (error != 0) {
        pcie1_mhi_ready = false;
        return error;
    }
    /* Doorbell preposted inbound transfer descriptors after START_CHAN. */
    __builtin_arm_dsb(0xf);
    if (pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, 3, (uint32_t)pcie1_chan_ctx[3].wp,
        "channel") != 0) return EINVAL;
    printf("SWEET PCIE1: SAHARA channels 2/3 START_CHAN complete; DL doorbell=%#llx\n",
        pcie1_chan_ctx[3].wp);
    return 0;
}

static int
pcie1_sahara_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
    int e;
    if (!pcie1_dma_opt_in) return EPERM;
    if (!pcie1_prepared) return ENXIO;
    lck_mtx_lock(&sweet_pcie1_lock);
    e = pcie1_mhi_start_sahara();
    lck_mtx_unlock(&sweet_pcie1_lock);
    return e;
}

static int
pcie1_sahara_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
    size_t len = (size_t)uio->uio_resid_64;
    vm_size_t alloc = (vm_size_t)round_page(PCIE1_MHI_PACKET_MAX);
    void *bounce;
    int error = 0;
    if (!pcie1_mhi_ready || len == 0 || len > PCIE1_MHI_PACKET_MAX) return EINVAL;
    bounce = kalloc_data(alloc, Z_WAITOK);
    if (!bounce) return ENOMEM;
    error = uiomove((caddr_t)bounce, (int)len, uio);
    if (error) { kfree_data(bounce, alloc); return error; }
    lck_mtx_lock(&sweet_pcie1_lock);
    for (unsigned ms = 0; ms < 30000 && pcie1_ul_inflight; ++ms) {
        (void)pcie1_mhi_event_poll();
        if (pcie1_ul_inflight) delay(1000);
    }
    if (pcie1_ul_inflight) { error = ETIMEDOUT; goto out; }
    unsigned slot = pcie1_ul_ring.write_index;
    uint8_t *dst = (uint8_t *)(pcie1_stage2b_kva + PCIE1_MHI_ULBUF_OFF +
        (uint64_t)slot * PCIE1_MHI_PACKET_MAX);
    memcpy(dst, bounce, len);
    struct pcie1_mhi_tre *tre = (struct pcie1_mhi_tre *)(pcie1_stage2b_kva +
        pcie1_ul_ring.off + slot * sizeof(*tre));
    tre->ptr = PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_ULBUF_OFF +
        (uint64_t)slot * PCIE1_MHI_PACKET_MAX;
    tre->dword0 = (uint32_t)len;
    tre->dword1 = (PCIE1_MHI_XFER_TYPE << 16) | (1u << 9) | (1u << 8);
    pcie1_ul_ring.write_index = (slot + 1u) % pcie1_ul_ring.entries;
    pcie1_ul_inflight = true;
    pcie1_ul_done_len = 0;
    pcie1_dma_clean_invalidate((vm_offset_t)dst, (vm_size_t)round_page(len));
    pcie1_dma_clean_invalidate((vm_offset_t)tre, sizeof(*tre));
    __builtin_arm_dsb(0xf);
    if (pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, 2, pcie1_ctx_wp((vm_offset_t)&pcie1_chan_ctx[2].wp,
        PCIE1_STAGE2B_POOL_PA + pcie1_ul_ring.off + (uint64_t)pcie1_ul_ring.write_index * sizeof(*tre)), "channel") != 0) { error = EINVAL; goto out; }
    for (unsigned ms = 0; ms < 30000 && pcie1_ul_inflight; ++ms) {
        (void)pcie1_mhi_event_poll();
        if (pcie1_ul_inflight) delay(1000);
    }
    if (pcie1_ul_inflight) error = ETIMEDOUT;
    else if (pcie1_ul_done_len && pcie1_ul_done_len != len) error = EIO;
    else if (pcie1_sahara_lines++ < 40) printf("SWEET PCIE1: SAHARA UL packet bytes=%u complete=%u\n", (unsigned)len, pcie1_ul_done_len);
out:
    lck_mtx_unlock(&sweet_pcie1_lock);
    kfree_data(bounce, alloc);
    return error;
}

static int
pcie1_sahara_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
    vm_size_t alloc = (vm_size_t)round_page(PCIE1_MHI_PACKET_MAX);
    void *bounce;
    int error = 0;
    if (!pcie1_mhi_ready) return ENXIO;
    bounce = kalloc_data(alloc, Z_WAITOK);
    if (!bounce) return ENOMEM;
    lck_mtx_lock(&sweet_pcie1_lock);
    int found = -1;
    for (unsigned ms = 0; ms < 30000 && found < 0; ++ms) {
        (void)pcie1_mhi_event_poll();
        for (unsigned i = 0; i < PCIE1_MHI_RING_ENTRIES; ++i) {
            if (pcie1_dl_ready[i]) { found = (int)i; break; }
        }
        if (found < 0) delay(1000);
    }
    if (found < 0) { error = ETIMEDOUT; goto done; }
    uint32_t len = pcie1_dl_len[found];
    if ((uint64_t)uio->uio_resid_64 < len) { error = EMSGSIZE; goto done; }
    vm_offset_t dlbuf = pcie1_stage2b_kva + PCIE1_MHI_DLBUF_OFF +
        (uint64_t)pcie1_dl_bufslot[found] * PCIE1_MHI_PACKET_MAX;
    pcie1_dma_clean_invalidate(dlbuf, (vm_size_t)round_page(len));
    memcpy(bounce, (void *)(pcie1_stage2b_kva + PCIE1_MHI_DLBUF_OFF +
        (uint64_t)pcie1_dl_bufslot[found] * PCIE1_MHI_PACKET_MAX), len);
    error = uiomove((caddr_t)bounce, (int)len, uio);
    if (!error) {
        /* Repost the consumed payload buffer at the producer slot, preserving ring order. */
        unsigned producer = pcie1_dl_ring.write_index;
        struct pcie1_mhi_tre *tre = (struct pcie1_mhi_tre *)(pcie1_stage2b_kva +
            pcie1_dl_ring.off + producer * sizeof(*tre));
        tre->ptr = PCIE1_STAGE2B_POOL_PA + PCIE1_MHI_DLBUF_OFF +
            (uint64_t)pcie1_dl_bufslot[found] * PCIE1_MHI_PACKET_MAX;
        tre->dword0 = PCIE1_MHI_PACKET_MAX;
        tre->dword1 = (PCIE1_MHI_XFER_TYPE << 16) | (1u << 9) | (1u << 8);
        pcie1_dl_ready[found] = false;
        pcie1_dl_len[found] = 0;
        pcie1_dl_bufslot[producer] = pcie1_dl_bufslot[found];
        pcie1_dl_ring.write_index = (producer + 1u) % pcie1_dl_ring.entries;
        pcie1_dma_clean_invalidate((vm_offset_t)tre, sizeof(*tre));
        __builtin_arm_dsb(0xf);
        if (pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, 3, pcie1_ctx_wp((vm_offset_t)&pcie1_chan_ctx[3].wp,
            PCIE1_STAGE2B_POOL_PA + pcie1_dl_ring.off + (uint64_t)pcie1_dl_ring.write_index * sizeof(*tre)), "channel") != 0) error = EINVAL;
        if (pcie1_sahara_lines++ < 40) printf("SWEET PCIE1: SAHARA DL delivered bytes=%u slot=%d\n", len, found);
    }
done:
    lck_mtx_unlock(&sweet_pcie1_lock);
    kfree_data(bounce, alloc);
    return error;
}

#define PCIE1_SAHARA_IOCTL_STATUS _IOR('M', 1, uint32_t)
static int
pcie1_sahara_ioctl(__unused dev_t dev, u_long cmd, caddr_t data,
    __unused int flags, __unused struct proc *p)
{
    if (cmd != PCIE1_SAHARA_IOCTL_STATUS) return ENOTTY;
    if (!pcie1_mhi_ready || !pcie1_mhi) return ENXIO;
    lck_mtx_lock(&sweet_pcie1_lock);
    (void)pcie1_mhi_event_poll();
    uint32_t status = pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS);
    if (status == 0xffffffffu && !pcie1_said_gone) {
        pcie1_said_gone = true;
        printf("SWEET PCIE1: the SDX55 went off the bus after its firmware: LTSSM=%#x ELBI=%#x id=%#x mdm2ap-status=%d errfatal=%d\n",
            pcie1_rd(pcie1_parf, 0x1b0u), pcie1_rd(pcie1_elbi, PCIE1_ELBI_STATUS), pcie1_rd(pcie1_conf, 0x00u),
            pcie1_gpio_level(PCIE1_MDM2AP_STATUS), pcie1_gpio_level(PCIE1_MDM2AP_ERRFATAL));
    }
    if (status == 0xffffffffu && pcie1_rd(pcie1_conf, 0x00u) != 0xffffffffu && pcie1_sbl_relink())
        status = pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS);      /* it set its PCIe up anew once more */
    uint32_t state = (status >> PCIE1_MHI_STATE_SHIFT) & 0xffu;
    uint32_t ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
    pcie1_mhi_state_value = state;
    pcie1_mhi_ee_value = ee;
    uint32_t packed = ((ee & 0xffu) << 8) | (state & 0xffu);
    bcopy(&packed, data, sizeof(packed));
    lck_mtx_unlock(&sweet_pcie1_lock);
    return 0;
}

/*
 * relish88: the SDX55, on its own firmware, sent to rest as OnePlus's driver does it: MHI M3 (until then it keeps itself awake for us),
 * PME_Turn_Off and its answer (the link in L2/L3), PERST. wland turns this end off after that. kern.sweet_pcie1_rest: write 1; reads 1
 * done, 2 without an answer to PME_Turn_Off, -1 no M3 (the link stays as it was).
 */
static int pcie1_rested;

/* its PCI power state (0 D0, 3 D3hot); -1: it has none */
static int
pcie1_ep_power(uint32_t state)
{
    unsigned at = pcie1_rd(pcie1_conf, 0x34u) & 0xfcu;
    for (unsigned n = 0; at != 0 && n < 48; ++n) {
        const uint32_t head = pcie1_rd(pcie1_conf, at);
        if ((head & 0xffu) == 1u) {
            pcie1_wr(pcie1_conf, at + 4u, (pcie1_rd(pcie1_conf, at + 4u) & 0x7ffcu) | state);
            delay(10000);
            return (int)(pcie1_rd(pcie1_conf, at + 4u) & 3u);
        }
        at = (head >> 8) & 0xfcu;
    }
    return -1;
}

static int
pcie1_rest_locked(void)
{
    uint32_t state = 0, l23 = 0;
    if (!pcie1_mhi_ready || !pcie1_mhi || !(pcie1_rd(pcie1_gcc, PCIE1_GDSCR) & (1u << 31))) return ENXIO;
    (void)pcie1_mhi_event_poll();
    if (pcie1_mhi_ee_value != 2) return EBUSY;
    /* as Linux: M3 while it is still held awake (so it is in M0, not M2), then let go */
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CTRL, (pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRL) & ~(PCIE1_MHI_STATE_MASK | PCIE1_MHI_CTRL_RESET)) |
        (PCIE1_MHI_STATE_M3 << PCIE1_MHI_STATE_SHIFT));
    (void)pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, 127u, 0u, "wake");
    for (unsigned ms = 0; ms < 3000 && state != PCIE1_MHI_STATE_M3; ++ms) {
        (void)pcie1_mhi_event_poll();
        state = (uint32_t)pcie1_mhi_state_value;
        if (state != PCIE1_MHI_STATE_M3) delay(1000);
    }
    if (state != PCIE1_MHI_STATE_M3) {
        printf("SWEET PCIE1: no M3 (state %u, mdm2ap-status %d errfatal %d): the link stays on\n", state,
            pcie1_gpio_level(PCIE1_MDM2AP_STATUS), pcie1_gpio_level(PCIE1_MDM2AP_ERRFATAL));
        pcie1_rested = -1;
        return EIO;
    }
    /* relish92: D3hot before the link goes, as Linux (pci_set_power_state). Without it (relish91) the SDX55 took PERST for a failure
     * ("D3cold unexpected, pending SYSERR", its firmware says) and went down */
    pcie1_wr(pcie1_conf, PCIE1_CFG_COMMAND, pcie1_rd(pcie1_conf, PCIE1_CFG_COMMAND) & 0xffffu & ~PCIE1_CMD_MASTER);
    const int dstate = pcie1_ep_power(3u);
    printf("SWEET PCIE1: M3, then D%d (3: hot): mdm2ap-status %d errfatal %d\n", dstate, pcie1_gpio_level(PCIE1_MDM2AP_STATUS),
        pcie1_gpio_level(PCIE1_MDM2AP_ERRFATAL));
    pcie1_wr(pcie1_elbi, 0x04u, pcie1_rd(pcie1_elbi, 0x04u) | (1u << 4));     /* PME_Turn_Off */
    for (unsigned ms = 0; ms < 100 && !(l23 & (1u << 5)); ++ms) {
        delay(1000);
        l23 = pcie1_rd(pcie1_parf, 0x24u);                                    /* PM_STTS: PM_Enter_L23 */
    }
    printf("SWEET PCIE1: PME_Turn_Off: PM_STTS %#x, mdm2ap-status %d\n", l23, pcie1_gpio_level(PCIE1_MDM2AP_STATUS));
    (void)pcie1_gpio(PCIE1_PERST, 0, 1, true, false);
    delay(100000);
    pcie1_mhi_ready = false;        /* its registers are out of reach now */
    pcie1_rested = (l23 & (1u << 5)) ? 1 : 2;
    printf("SWEET PCIE1: the SDX55 is in M3, link %s (PM_STTS %#x), PERST on; mdm2ap-status %d errfatal %d\n",
        pcie1_rested == 1 ? "in L2/L3" : "did not answer PME_Turn_Off", l23, pcie1_gpio_level(PCIE1_MDM2AP_STATUS),
        pcie1_gpio_level(PCIE1_MDM2AP_ERRFATAL));
    return 0;
}

static int
sysctl_sweet_pcie1_rest SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    int v = pcie1_rested;
    int error = sysctl_handle_int(oidp, &v, 0, req);
    if (error != 0 || req->newptr == USER_ADDR_NULL) return error;
    if (v != 1) return EINVAL;
    lck_mtx_lock(&sweet_pcie1_lock);
    error = pcie1_rest_locked();
    lck_mtx_unlock(&sweet_pcie1_lock);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_pcie1_rest, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_pcie1_rest, "I",
    "SWEET: the 5G modem's link to rest (M3, L2/L3)");

/*
 * After its crash it waits in its ROM for a link trained from the start (relish89 only waited for the old one). First without its reset
 * line; if that brings nothing, with a short pulse, as Android does before it reads the memory of a crashed modem.
 */
static bool
pcie1_crash_relink(void)
{
    for (unsigned ms = 0; ms < 500; ++ms) {
        const uint32_t id = pcie1_rd(pcie1_conf, 0x00u);
        if (id != 0xffffffffu && id != 0) return pcie1_sbl_relink();
        delay(1000);
    }
    for (unsigned pulse = 0; pulse < 2; ++pulse) {
        printf("SWEET PCIE1: after its crash: a new link%s\n", pulse ? ", with a short reset" : "");
        (void)pcie1_gpio(PCIE1_PERST, 0, 1, true, false);
        delay(10000);
        if (pulse) {
            (void)pcie1_pmic_write(0x44u, 0x00u);
            delay(150000);
            (void)pcie1_pmic_write(0x44u, 0x80u);
            delay(150000);
        }
        if (!pcie1_reinit_rc()) return false;
        pcie1_apply_phy();
        if (pcie1_wait_phy() && pcie1_train_link()) return pcie1_assign_bar0() && pcie1_mhi_init();
    }
    return false;
}

/*
 * relish89: after a crash of the SDX55: its link and registers again, without a reset, so that its loader can hand out its memory.
 * kern.sweet_pcie1_keep: write 1; kern.sweet_pcie1_mhi_ee then says what it runs (0 PBL: send the SBL, which skips the reset this once;
 * 1 its SBL; 3 its crash mode).
 */
static int
sysctl_sweet_pcie1_keep SYSCTL_HANDLER_ARGS
{
#pragma unused(arg1, arg2)
    int v = pcie1_keep_modem;
    int error = sysctl_handle_int(oidp, &v, 0, req);
    if (error != 0 || req->newptr == USER_ADDR_NULL) return error;
    if (v != 1 || !pcie1_prepared || !pcie1_mhi || !(pcie1_rd(pcie1_gcc, PCIE1_GDSCR) & (1u << 31))) return EINVAL;
    lck_mtx_lock(&sweet_pcie1_lock);
    pcie1_mhi_ready = false;
    if (pcie1_crash_relink()) {
        pcie1_mhi_state_value = (pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS) >> PCIE1_MHI_STATE_SHIFT) & 0xffu;
        pcie1_mhi_ee_value = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
        pcie1_keep_modem = pcie1_mhi_ee_value == PCIE1_BHI_EE_PBL;
        printf("SWEET PCIE1: after its crash: EE=%u MHI state=%u\n", pcie1_mhi_ee_value, pcie1_mhi_state_value);
    } else {
        error = ENXIO;
    }
    lck_mtx_unlock(&sweet_pcie1_lock);
    return error;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_pcie1_keep, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, NULL, 0, sysctl_sweet_pcie1_keep, "I",
    "SWEET: the 5G modem's link after a crash, without a reset");

/* ---- IPCR, and the way back from rest ---- */

/*
 * The way back from pcie1_rest_locked(), as Linux's mhi_pm_resume() after a link in L2/L3: train the link, the endpoint's BAR and command
 * register again (it forgot them), MHI M0, then every doorbell, because the SDX55 asks for them after M3. The contexts and rings are still ours.
 */
static int
pcie1_resume_locked(void)
{
    uint32_t state = 0;
    if (pcie1_rested != 1 && pcie1_rested != 2) return ENXIO;
    if (pcie1_gpio_level(PCIE1_MDM2AP_STATUS) != 1 || pcie1_gpio_level(PCIE1_MDM2AP_ERRFATAL) == 1) {
        printf("SWEET PCIE1: the SDX55 does not run (status %d errfatal %d): left alone\n", pcie1_gpio_level(PCIE1_MDM2AP_STATUS),
            pcie1_gpio_level(PCIE1_MDM2AP_ERRFATAL));
        return EIO;
    }
    if (!pcie1_sbl_relink()) return EIO;
    (void)pcie1_ep_power(0u);
    pcie1_msi_on();
    pcie1_wr(pcie1_conf, PCIE1_CFG_COMMAND, (pcie1_rd(pcie1_conf, PCIE1_CFG_COMMAND) & 0xffffu) | PCIE1_CMD_MEMORY | PCIE1_CMD_MASTER);
    const uint32_t ee = pcie1_rd(pcie1_mhi, pcie1_bhi_off + PCIE1_BHI_EXECENV);
    if (ee != 2) {
        printf("SWEET PCIE1: back, but it runs %u, not its firmware (2)\n", ee);
        return EIO;
    }
    pcie1_wr(pcie1_mhi, PCIE1_MHI_CTRL, (pcie1_rd(pcie1_mhi, PCIE1_MHI_CTRL) & ~(PCIE1_MHI_STATE_MASK | PCIE1_MHI_CTRL_RESET)) |
        (PCIE1_MHI_STATE_M0 << PCIE1_MHI_STATE_SHIFT));
    for (unsigned ms = 0; ms < 3000 && state != PCIE1_MHI_STATE_M0; ++ms) {
        state = (pcie1_rd(pcie1_mhi, PCIE1_MHI_STATUS) >> PCIE1_MHI_STATE_SHIFT) & 0xffu;
        if (state != PCIE1_MHI_STATE_M0) delay(1000);
    }
    printf("SWEET PCIE1: back from rest: MHI state %u (2: awake)\n", state);
    if (state != PCIE1_MHI_STATE_M0) return EIO;
    (void)pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, 127u, 1u, "wake");         /* stay awake */
    for (unsigned er = 0; er <= PCIE1_IPC_ER; ++er)
        (void)pcie1_mhi_ring_doorbell(PCIE1_MHI_ERDBOFF, er, pcie1_ctx_rd((vm_offset_t)&pcie1_event_ctx[er].wp), "event-ring");
    for (unsigned i = 0; i < sizeof(pcie1_more_rings) / sizeof(pcie1_more_rings[0]); ++i)
        if (pcie1_more_rings[i].er > PCIE1_IPC_ER)
            (void)pcie1_mhi_ring_doorbell(PCIE1_MHI_ERDBOFF, pcie1_more_rings[i].er, (uint32_t)pcie1_event_ctx[pcie1_more_rings[i].er].wp,
                "event-ring");
    if (pcie1_ipc_started)
        (void)pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, PCIE1_IPC_DL, pcie1_ctx_rd((vm_offset_t)&pcie1_chan_ctx[PCIE1_IPC_DL].wp), "channel");
    pcie1_rested = 0;
    pcie1_mhi_ready = true;
    return 0;
}

/* wland turns this end off by itself (mdm_link_off); without M3 before, pcie1_mhi_ready is still set, and a register read then never ends */
static bool
pcie1_powered(void)
{
    return (pcie1_rd(pcie1_gcc, PCIE1_GDSCR) & (1u << 31)) != 0;
}

static void
pcie1_ctx_w32(vm_offset_t field, uint32_t v)
{
    *(volatile uint32_t *)(pcie1_ctx_unc + (field - pcie1_stage2b_kva)) = v;
}

/* a buffer of ours for it to fill */
static void
pcie1_ipc_post(unsigned slot)
{
    struct pcie1_mhi_tre *tre = (struct pcie1_mhi_tre *)(pcie1_stage2b_kva + pcie1_ipc_dl.off + slot * sizeof(*tre));
    pcie1_dma_clean_invalidate(pcie1_stage2b_kva + PCIE1_IPC_DLBUF_OFF + (vm_offset_t)slot * PCIE1_MHI_PACKET_MAX, PCIE1_MHI_PACKET_MAX);
    tre->ptr = PCIE1_STAGE2B_POOL_PA + PCIE1_IPC_DLBUF_OFF + (uint64_t)slot * PCIE1_MHI_PACKET_MAX;
    tre->dword0 = PCIE1_MHI_PACKET_MAX;
    tre->dword1 = (PCIE1_MHI_XFER_TYPE << 16) | (1u << 9) | (1u << 8);
    pcie1_dma_clean_invalidate((vm_offset_t)tre, sizeof(*tre));
}

static uint32_t
pcie1_ipc_wp(unsigned ch, const struct pcie1_mhi_ring_state *ring)
{
    __builtin_arm_dsb(0xf);
    return pcie1_ctx_wp((vm_offset_t)&pcie1_chan_ctx[ch].wp, PCIE1_STAGE2B_POOL_PA + ring->off +
        (uint64_t)ring->write_index * sizeof(struct pcie1_mhi_tre));
}

static int
pcie1_ipc_start(void)
{
    int error;
    if (pcie1_ipc_started) return 0;
    bzero((void *)(pcie1_stage2b_kva + PCIE1_IPC_ULRING_OFF), 0x2000u);
    pcie1_dma_clean_invalidate(pcie1_stage2b_kva + PCIE1_IPC_ULRING_OFF, 0x2000u);
    pcie1_ipc_ul = (struct pcie1_mhi_ring_state){ PCIE1_IPC_ULRING_OFF, PCIE1_MHI_RING_ENTRIES, 0, 0 };
    pcie1_ipc_dl = (struct pcie1_mhi_ring_state){ PCIE1_IPC_DLRING_OFF, PCIE1_MHI_RING_ENTRIES, 0, 0 };
    bzero(pcie1_ipc_full, sizeof(pcie1_ipc_full));
    pcie1_ipc_busy = pcie1_ipc_next = 0;
    for (unsigned ch = PCIE1_IPC_UL; ch <= PCIE1_IPC_DL; ++ch) {
        struct pcie1_mhi_chan_ctx *ctx = &pcie1_chan_ctx[ch];
        const uint64_t base = PCIE1_STAGE2B_POOL_PA + (ch == PCIE1_IPC_UL ? pcie1_ipc_ul.off : pcie1_ipc_dl.off);
        pcie1_ctx_w32((vm_offset_t)&ctx->chtype, ch == PCIE1_IPC_UL ? 1u : 2u);
        pcie1_ctx_w32((vm_offset_t)&ctx->erindex, PCIE1_IPC_ER);
        (void)pcie1_ctx_wp((vm_offset_t)&ctx->rbase, base);
        (void)pcie1_ctx_wp((vm_offset_t)&ctx->rlen, PCIE1_MHI_RING_ENTRIES * sizeof(struct pcie1_mhi_tre));
        (void)pcie1_ctx_wp((vm_offset_t)&ctx->rp, base);
        (void)pcie1_ctx_wp((vm_offset_t)&ctx->wp, base);
        pcie1_ctx_w32((vm_offset_t)&ctx->chcfg, 1u | (PCIE1_MHI_DB_BRST_DISABLE << 8));
    }
    __builtin_arm_dsb(0xf);
    if ((error = pcie1_mhi_command(PCIE1_IPC_UL, PCIE1_MHI_CMD_START)) != 0 ||
        (error = pcie1_mhi_command(PCIE1_IPC_DL, PCIE1_MHI_CMD_START)) != 0) return error;
    for (unsigned i = 0; i < PCIE1_MHI_RING_ENTRIES - 1u; ++i) pcie1_ipc_post(i);
    pcie1_ipc_dl.write_index = PCIE1_MHI_RING_ENTRIES - 1u;
    pcie1_ipc_started = true;
    printf("SWEET PCIE1: IPCR (channels 20 and 21) open\n");
    return pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, PCIE1_IPC_DL, pcie1_ipc_wp(PCIE1_IPC_DL, &pcie1_ipc_dl), "channel");
}

static int
pcie1_ipcr_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
    int error = 0;
    if (!pcie1_dma_opt_in) return EPERM;
    if (!pcie1_prepared) return ENXIO;
    lck_mtx_lock(&sweet_pcie1_lock);
    if (pcie1_ipc_opened) error = EBUSY;
    if (!error && !pcie1_mhi_ready) error = pcie1_resume_locked();
    if (!error && !pcie1_powered()) error = ENXIO;
    if (!error) {
        (void)pcie1_mhi_event_poll();
        if (pcie1_mhi_ee_value != 2 || pcie1_mhi_state_value != PCIE1_MHI_STATE_M0) error = ENXIO;
    }
    if (!error) error = pcie1_ipc_start();
    if (!error) pcie1_ipc_opened = true;
    lck_mtx_unlock(&sweet_pcie1_lock);
    return error;
}

static int
pcie1_ipcr_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
    lck_mtx_lock(&sweet_pcie1_lock);
    pcie1_ipc_opened = false;
    lck_mtx_unlock(&sweet_pcie1_lock);
    return 0;
}

static int
pcie1_ipcr_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
    const user_ssize_t len = uio_resid(uio);
    int error;
    if (len <= 0 || len > (user_ssize_t)PCIE1_IPC_UL_MAX) return EMSGSIZE;
    lck_mtx_lock(&sweet_pcie1_lock);
    if (!pcie1_mhi_ready || !pcie1_ipc_started || !pcie1_powered()) { error = ENXIO; goto out; }
    for (unsigned ms = 0; ms < 2000 && pcie1_ipc_busy >= PCIE1_MHI_RING_ENTRIES - 2u; ++ms) {
        (void)pcie1_mhi_event_poll();
        delay(1000);
    }
    if (pcie1_ipc_busy >= PCIE1_MHI_RING_ENTRIES - 2u) { error = EAGAIN; goto out; }
    const unsigned slot = pcie1_ipc_ul.write_index;
    const vm_offset_t buf = pcie1_stage2b_kva + PCIE1_IPC_ULBUF_OFF + (vm_offset_t)slot * PCIE1_IPC_UL_MAX;
    if ((error = uiomove((caddr_t)buf, (int)len, uio)) != 0) goto out;
    struct pcie1_mhi_tre *tre = (struct pcie1_mhi_tre *)(pcie1_stage2b_kva + pcie1_ipc_ul.off + slot * sizeof(*tre));
    tre->ptr = PCIE1_STAGE2B_POOL_PA + PCIE1_IPC_ULBUF_OFF + (uint64_t)slot * PCIE1_IPC_UL_MAX;
    tre->dword0 = (uint32_t)len;
    tre->dword1 = (PCIE1_MHI_XFER_TYPE << 16) | (1u << 9) | (1u << 8);
    pcie1_dma_clean_invalidate(buf, (vm_size_t)round_page(len));
    pcie1_dma_clean_invalidate((vm_offset_t)tre, sizeof(*tre));
    pcie1_ipc_ul.write_index = (slot + 1u) % PCIE1_MHI_RING_ENTRIES;
    pcie1_ipc_busy++;
    error = pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, PCIE1_IPC_UL, pcie1_ipc_wp(PCIE1_IPC_UL, &pcie1_ipc_ul), "channel");
out:
    lck_mtx_unlock(&sweet_pcie1_lock);
    return error;
}

/* a packet; EWOULDBLOCK: none now (it never waits) */
static int
pcie1_ipcr_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
    int error = 0;
    lck_mtx_lock(&sweet_pcie1_lock);
    if (!pcie1_mhi_ready || !pcie1_ipc_started || !pcie1_powered()) { error = ENXIO; goto out; }
    (void)pcie1_mhi_event_poll();
    if (pcie1_mhi_ee_value != 2) { error = ENXIO; goto out; }            /* it crashed */
    unsigned last = pcie1_ipc_next, n = 0;
    while (n < PCIE1_MHI_RING_ENTRIES && pcie1_ipc_full[last] && pcie1_ipc_more[last]) { last = (last + 1u) % PCIE1_MHI_RING_ENTRIES; ++n; }
    if (n == PCIE1_MHI_RING_ENTRIES || !pcie1_ipc_full[last]) { error = EWOULDBLOCK; goto out; }
    for (++n; n > 0; --n) {
        const unsigned slot = pcie1_ipc_next;
        const vm_offset_t buf = pcie1_stage2b_kva + PCIE1_IPC_DLBUF_OFF + (vm_offset_t)slot * PCIE1_MHI_PACKET_MAX;
        pcie1_dma_clean_invalidate(buf, PCIE1_MHI_PACKET_MAX);
        if (!error && (user_ssize_t)pcie1_ipc_len[slot] > uio_resid(uio)) error = EMSGSIZE;
        if (!error) error = uiomove((caddr_t)buf, (int)pcie1_ipc_len[slot], uio);
        pcie1_ipc_full[slot] = false;
        pcie1_ipc_next = (slot + 1u) % PCIE1_MHI_RING_ENTRIES;
        pcie1_ipc_post(pcie1_ipc_dl.write_index);                        /* the slot behind the free one is free now */
        pcie1_ipc_dl.write_index = (pcie1_ipc_dl.write_index + 1u) % PCIE1_MHI_RING_ENTRIES;
    }
    (void)pcie1_mhi_ring_doorbell(PCIE1_MHI_CHDBOFF, PCIE1_IPC_DL, pcie1_ipc_wp(PCIE1_IPC_DL, &pcie1_ipc_dl), "channel");
out:
    lck_mtx_unlock(&sweet_pcie1_lock);
    return error;
}

static const struct cdevsw sweet_pcie1_ipcr_cdevsw = {
    .d_open = pcie1_ipcr_open, .d_close = pcie1_ipcr_close,
    .d_read = pcie1_ipcr_read, .d_write = pcie1_ipcr_write, .d_ioctl = eno_ioctl,
    .d_stop = eno_stop, .d_reset = eno_reset, .d_ttys = NULL,
    .d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat,
    .d_reserved_1 = eno_getc, .d_reserved_2 = eno_putc, .d_type = 0,
};

static const struct cdevsw sweet_pcie1_sahara_cdevsw = {
    .d_open = pcie1_sahara_open, .d_close = pcie1_close,
    .d_read = pcie1_sahara_read, .d_write = pcie1_sahara_write, .d_ioctl = pcie1_sahara_ioctl,
    .d_stop = eno_stop, .d_reset = eno_reset, .d_ttys = NULL,
    .d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat,
    .d_reserved_1 = eno_getc, .d_reserved_2 = eno_putc, .d_type = 0,
};

static int
pcie1_open(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
    return pcie1_prepared ? 0 : ENXIO;
}

static int
pcie1_close(__unused dev_t dev, __unused int flags, __unused int devtype, __unused struct proc *p)
{
    return 0;
}

static int
pcie1_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
    int error;
    lck_mtx_lock(&sweet_pcie1_lock);
    error = pcie1_bhi_write(uio);
    lck_mtx_unlock(&sweet_pcie1_lock);
    return error;
}

static const struct cdevsw sweet_pcie1_cdevsw = {
    .d_open = pcie1_open, .d_close = pcie1_close,
    .d_read = eno_rdwrt, .d_write = pcie1_write, .d_ioctl = eno_ioctl,
    .d_stop = eno_stop, .d_reset = eno_reset, .d_ttys = NULL,
    .d_select = eno_select, .d_mmap = eno_mmap, .d_strategy = eno_strat,
    .d_reserved_1 = eno_getc, .d_reserved_2 = eno_putc, .d_type = 0,
};

static void
pcie1_make_device(void)
{
    pcie1_cmajor = cdevsw_add(-1, &sweet_pcie1_cdevsw);
    if (pcie1_cmajor < 0 || devfs_make_node(makedev(pcie1_cmajor, 0), DEVFS_CHAR,
        UID_ROOT, GID_WHEEL, 0600, "sweetmhi") == NULL) {
        printf("SWEET PCIE1: /dev/sweetmhi creation failed major=%d\n", pcie1_cmajor);
        pcie1_cmajor = -1;
        return;
    }
    printf("SWEET PCIE1: /dev/sweetmhi ready (root-only, BHI PBL->SBL)\n");
    pcie1_sahara_cmajor = cdevsw_add(-1, &sweet_pcie1_sahara_cdevsw);
    if (pcie1_sahara_cmajor < 0 || devfs_make_node(makedev(pcie1_sahara_cmajor, 0), DEVFS_CHAR,
        UID_ROOT, GID_WHEEL, 0600, "sweetmhi_sahara") == NULL) {
        printf("SWEET PCIE1: /dev/sweetmhi_sahara creation failed major=%d\n", pcie1_sahara_cmajor);
        pcie1_sahara_cmajor = -1;
    } else {
        printf("SWEET PCIE1: /dev/sweetmhi_sahara ready (root-only, SBL Sahara ch2/ch3; DMA gate required)\n");
    }
    const int ipcr = cdevsw_add(-1, &sweet_pcie1_ipcr_cdevsw);
    if (ipcr < 0 || devfs_make_node(makedev(ipcr, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0600, "sweetmhi_ipcr") == NULL)
        printf("SWEET PCIE1: /dev/sweetmhi_ipcr creation failed\n");
    if (!pcie1_dma_opt_in) {
        printf("SWEET PCIE1: BHI DMA disabled by default; live RC1 SMMU bypass state must be confirmed first\n");
    }
}

static bool
pcie1_train_link(void)
{
    uint32_t v;
    pcie1_link_up_ns = 0;
    pcie1_wr(pcie1_parf, 0x1000u, 4u); /* root-complex device type */
    pcie1_wr(pcie1_parf, 0x40u, pcie1_rd(pcie1_parf, 0x40u) & ~1u);
    pcie1_wr(pcie1_parf, 0x350u, 0u);
    pcie1_wr(pcie1_parf, 0x00u, 0x365eu);
    if (!pcie1_config_bdf_to_sid()) return false;
    pcie1_rc_setup_windows();
    pcie1_wr(pcie1_parf, 0x174u, pcie1_rd(pcie1_parf, 0x174u) & ~(1u << 4));
    pcie1_wr(pcie1_parf, 0x358u, 0x20000000u);
    v = pcie1_rd(pcie1_parf, 0x1a8u);
    pcie1_wr(pcie1_parf, 0x1a8u, (1u << 31) | (v & 0x7fffffffu));
    delay(10000); /* DT qcom,ep-latency = 10 ms */
    if (!pcie1_gpio(PCIE1_PERST, 0, 1, true, true)) return false; /* deassert active-low PERST */
    printf("SWEET PCIE1: PERST deasserted (TLMM %u)\n", PCIE1_PERST);
    delay(10000);

    /* RC Gen3 tuning from the OnePlus SM8150 host driver. */
    pcie1_wr(pcie1_dm, 0x080cu,
        (pcie1_rd(pcie1_dm, 0x080cu) & ~0x1f00u) | 0x0100u);
    pcie1_wr(pcie1_dm, 0x08a8u, pcie1_rd(pcie1_dm, 0x08a8u) | 0x20u);
    pcie1_wr(pcie1_dm, 0x0890u, pcie1_rd(pcie1_dm, 0x0890u) & ~1u);
    pcie1_wr(pcie1_dm, 0x08bcu, pcie1_rd(pcie1_dm, 0x08bcu) | 1u);
    pcie1_wr(pcie1_dm, 0x0154u, 0x55555555u);
    pcie1_wr(pcie1_dm, 0x08bcu, pcie1_rd(pcie1_dm, 0x08bcu) & ~1u);
    pcie1_iatu_cfg0();
    pcie1_wr(pcie1_parf, 0x1b0u, pcie1_rd(pcie1_parf, 0x1b0u) | (1u << 8));
    printf("SWEET PCIE1: LTSSM enabled; ELBI=%#x DBI=%#x\n",
        pcie1_rd(pcie1_elbi, PCIE1_ELBI_STATUS), pcie1_rd(pcie1_dm, 0x80u));

    for (unsigned i = 0; i < 3000; ++i) {
        uint32_t elbi = pcie1_rd(pcie1_elbi, PCIE1_ELBI_STATUS);
        uint32_t dbi = pcie1_rd(pcie1_dm, 0x80u);
        if ((elbi & PCIE1_XMLH_LINK_UP) && (dbi & PCIE1_DBI_LINK_UP)) {
            pcie1_link_up_ns = pcie1_now_ns();
            uint32_t id = pcie1_rd(pcie1_conf, 0x00u);
            uint32_t class = pcie1_rd(pcie1_conf, 0x08u);
            uint32_t link = pcie1_rd(pcie1_dm, 0x80u);
            printf("SWEET PCIE1: LINK UP ELBI=%#x DBI=%#x vendor=%04x device=%04x class=%#x speed=%u width=x%u\n",
                elbi, dbi, id & 0xffffu, id >> 16, class,
                (link >> 16) & 0xfu, (link >> 20) & 0x3fu);
            printf("SWEET PCIE1: LINK UP timestamp=%llu ns\n", pcie1_link_up_ns);
            if ((id & 0xffffu) != 0x17cbu || (id >> 16) != 0x0306u) {
                printf("SWEET PCIE1: unexpected endpoint identity; leaving BARs unassigned\n");
                return false;
            }
            return true;
        }
        delay(1000);
    }
    printf("SWEET PCIE1: link timeout ELBI=%#x DBI=%#x LTSSM=%#x PHY=%#x\n",
        pcie1_rd(pcie1_elbi, PCIE1_ELBI_STATUS), pcie1_rd(pcie1_dm, 0x80u),
        pcie1_rd(pcie1_parf, 0x1b0u), pcie1_rd(pcie1_phy, PCIE1_PHY_STATUS));
    pcie1_gpio(PCIE1_PERST, 0, 1, true, false); /* re-assert active-low PERST */
    printf("SWEET PCIE1: endpoint returned to reset after link failure\n");
    return false;
}

void
sweet_pcie1_start(void)
{
    int enabled = 1;
    pcie1_dma_opt_in = 0;
    pcie1_sync_steps = 0;
    pcie1_stop_after = 0;
    (void)PE_parse_boot_argn("sweetpcie1dma", &pcie1_dma_opt_in, sizeof(pcie1_dma_opt_in));
    (void)PE_parse_boot_argn("sweetpcie1sync", &pcie1_sync_steps, sizeof(pcie1_sync_steps));
    (void)PE_parse_boot_argn("sweetpcie1stop", &pcie1_stop_after, sizeof(pcie1_stop_after));
    (void)PE_parse_boot_argn("sweetpcie1", &enabled, sizeof(enabled));
    if (!sweet_board_is("hotdogg")) {   /* the only phone here with the external 5G modem (SDX55) on this link */
        printf("SWEET PCIE1: skipped (no external modem on this phone)\n");
        return;
    }
    if (!enabled) {
        printf("SWEET PCIE1: disabled by sweetpcie1=0\n");
        return;
    }
    printf("SWEET PCIE1: hotdogg RC1 staged bring-up; modem/link/BHI deferred to /dev/sweetmhi write\n");
    pcie1_step(1, "maps+GPIO");
    pcie1_gcc = ml_io_map(PCIE1_GCC_PA, PCIE1_GCC_SIZE);
    pcie1_parf = ml_io_map(PCIE1_PARF_PA, PCIE1_PARF_SIZE);
    pcie1_phy = ml_io_map(PCIE1_PHY_PA, PCIE1_PHY_SIZE);
    pcie1_dm = ml_io_map(PCIE1_DM_PA, PCIE1_DM_SIZE);
    pcie1_elbi = ml_io_map(PCIE1_ELBI_PA, PCIE1_ELBI_SIZE);
    pcie1_iatu = ml_io_map(PCIE1_IATU_PA, PCIE1_IATU_SIZE);
    pcie1_conf = ml_io_map(PCIE1_CONF_PA, PCIE1_CONF_SIZE);
    pcie1_tlmm_north = ml_io_map(PCIE1_TLMM_NORTH_PA, PCIE1_TLMM_NORTH_SIZE);
    pcie1_tlmm_south = ml_io_map(PCIE1_TLMM_SOUTH_PA, PCIE1_TLMM_SOUTH_SIZE);
    if (!pcie1_gcc || !pcie1_parf || !pcie1_phy || !pcie1_dm || !pcie1_elbi ||
        !pcie1_iatu || !pcie1_conf || !pcie1_tlmm_north || !pcie1_tlmm_south) {
        printf("SWEET PCIE1: MMIO map failed gcc=%p parf=%p phy=%p dm=%p elbi=%p iatu=%p conf=%p tlmmN=%p tlmmS=%p\n",
            (void *)pcie1_gcc, (void *)pcie1_parf, (void *)pcie1_phy, (void *)pcie1_dm,
            (void *)pcie1_elbi, (void *)pcie1_iatu, (void *)pcie1_conf,
            (void *)pcie1_tlmm_north, (void *)pcie1_tlmm_south);
        return;
    }
    printf("SWEET PCIE1: TLMM maps ready north=%p south=%p\n",
        (void *)pcie1_tlmm_north, (void *)pcie1_tlmm_south);
    printf("SWEET PCIE1: North cfg PERST=%#x CLKREQ=%#x WAKE=%#x\n",
        pcie1_rd(pcie1_tlmm_north, PCIE1_GPIO_CFG(PCIE1_PERST)),
        pcie1_rd(pcie1_tlmm_north, PCIE1_GPIO_CFG(PCIE1_CLKREQ)),
        pcie1_rd(pcie1_tlmm_north, PCIE1_GPIO_CFG(PCIE1_WAKE)));
    static const unsigned tlmm_pins[] = {
        PCIE1_PERST, PCIE1_CLKREQ, PCIE1_WAKE,
        PCIE1_MDM2AP_ERRFATAL, PCIE1_AP2MDM_STATUS,
        PCIE1_AP2MDM_ERRFATAL, PCIE1_MDM2AP_STATUS
    };
    for (unsigned i = 0; i < sizeof(tlmm_pins) / sizeof(tlmm_pins[0]); ++i) {
        if (!pcie1_tlmm_check_pin(tlmm_pins[i])) return;
    }
    if (!pcie1_gpio(PCIE1_PERST, 0, 1, true, false)) return; /* assert active-low PERST */
    if (!pcie1_gpio(PCIE1_CLKREQ, 1, 3, false, false)) return; /* PCIe1 CLKREQ mux */
    if (!pcie1_gpio(PCIE1_WAKE, 0, 3, false, false)) return; /* input, pull-up */
    if (pcie1_modem_reset_hold() != 0) return;
    if (pcie1_stop_step(1)) return;
    pcie1_step(2, "RPMh rails cx/ldoc3/ldoa5");
    if (pcie1_power_rails() != 0) return;
    if (pcie1_stop_step(2)) return;
    pcie1_step(3, "GDSC");
    if (!pcie1_power_domain()) return;
    if (pcie1_stop_step(3)) return;
    pcie1_step(4, "resets+clocks");
    pcie1_reset_blocks();
    if (!pcie1_power_clocks()) return;
    if (pcie1_stop_step(4)) return;
    pcie1_step(5, "PHY");
    pcie1_apply_phy();
    if (!pcie1_wait_phy()) return;
    pcie1_prepared = true;
    pcie1_make_device();
    if (pcie1_stop_step(5)) return;
    printf("SWEET PCIE1: PCIe RC prepared; GPIO9 reset held and PERST asserted; /dev/sweetmhi ready for on-demand SBL upload\n");
}
#else
void sweet_pcie1_start(void) {}
#endif
