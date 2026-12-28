/*
 * GUACAMOLE (OnePlus 7 Pro, SM8150) rear main camera, step 1: power the Sony IMX586 the way Android does and read
 * its chip ID over the camera I2C controller (CCI). Nothing is streamed yet.
 *
 * Facts (NOTES.md "Real camera bring-up"; outputs/android-camera/ from tools/android-camera-recon.sh and
 * tools/android-camera-trace.sh; research/oneplus-sm8150-camera/ = OnePlus's GPL camera_8150_op driver,
 * drivers/clk/qcom/camcc-sm8150.c, gcc-sm8150.c, pinctrl-sm8150.c):
 *  - sensor: DT qcom,cam-sensor@0 under cci@ac4a000 (CCI 0), cci-master 1, slave 0x34 (7-bit 0x1a), word address,
 *    chip ID at 0x0016 = 0x0586.
 *  - Android's power-up, in order (trace, cam_sensor_core_power_up seq types): VANA (pm8150l_bob 3.3 V + TLMM 11
 *    high), CUSTOM_GPIO1 (TLMM 29 high), VDIG (pm8009_l1 1.104 V), CUSTOM_GPIO2 (PM8150L GPIO 1 high, the DVDD
 *    switch), VIO (pm8150l_l1 1.8 V), MCLK (TLMM 14 function cam_mclk, 19.2 MHz), RESET (TLMM 30 high).
 *  - clocks: GCC camera_ahb 0xb008, hf_axi 0xb030, sf_axi 0xb034, camera_xo 0xb044; CAMCC (0xad00000)
 *    titan_top GDSC 0xc1bc; RCGs slow_ahb 0x7058, camnoc_axi 0xc170, cci_0 0xc108, mclk1 0x5024 (all from XO,
 *    source 0, no divider: the CCI at 19.2 MHz rather than Android's 37.5, so the I2C timings below are Android's
 *    standard-mode ones halved); branches cpas_ahb 0xc168, camnoc_axi 0xc18c, core_ahb 0xc1c8, cci_0 0xc120,
 *    mclk1 0x503c.
 *  - CCI registers: cam_cci_hwreg.h; the read is cam_cci_read()'s queue sequence on master 1, queue 1.
 *
 * Boot-arg sweetcamhw: 0 (default) off; 1 power the sensor, read the ID, power the sensor down (rails stay on: the
 * apps RPMh vote is shared, and bob is not only the camera's). sweetcamhwdelay: seconds after boot (default 40).
 * sysctl kern.sweet_camhw: write 1 to run the probe again; reads the last ID (0 none, -errno failed).
 *
 * STEP 2a (sysctl kern.sweet_camhw=2): the same, then the sensor streams for half a second into CSIPHY 1 and CSID 1,
 * and the CSID's receive counters are read: packets, CRC/ECC errors, the captured long-packet header (expect word
 * count 5000 = 4000 RAW10 pixels, data type 0x2b) and the RX interrupt status. Nothing is written to memory yet.
 *  - from Android (outputs/android-camera/trace-isp.txt, trace-phy.txt): C-PHY, 3 trios, CSIPHY 1 ("qcom,csiphy-v1.1"),
 *    settle count 0x0e, lane enable 0x2a; CSID 1 (0xacba000, v1.75.101) rx cfg0 0x01102102 (3 lanes, lane cfg 0x210,
 *    C-PHY, phy 1), VC 0, DT 0x2b, 4000x3000; Android then takes it on IFE 1 RDI0 (write master 0).
 *  - CSIPHY register lists: PixelExperience kernel twelve cam_csiphy_1_1_hwreg.h (the trace matches it write for
 *    write); CSID 175 registers: cam_ife_csid175.h; camcc PLL0 (trion, 1200 MHz: even 600, odd 400) and RCGs:
 *    camcc-sm8150.c; cphy_rx 400 MHz, csi1phytimer 300 MHz, ife_1_csid 400 MHz as Android sets them.
 *  - the IMX586 writes: sweet_camhw_imx586.h (2800, Android's own sequence, stream on last).
 *
 * STEP 2b + 3 (sysctl kern.sweet_camhw=3): step 2a plus one frame into memory. CSID 1 RDI0 passes VC 0 / DT 0x2b
 * through as received (decode format 0xf) to IFE 1 (0xacb6000, VFE 175), whose write master 0 writes it frame-based
 * (MIPI RAW: width/stride 0xff01, height 0, cfg 3, cam_vfe_bus_ver2.c) to IOVA 0x10000000. IFE at 400 MHz from
 * CAMCC PLL4 (0x4000, L 0x29 alpha 0xaaaa, even /2), CAMNOC AXI 400 MHz (PLL0 /3). The IFE's streams (0x840, mask
 * 0x620) get an apps SMMU (0x15000000) context bank with stage-1 tables of our own (4K granule, 32-bit IOVA, 16 MB
 * of wired kernel pages), since the IFE addresses only 32 bits and XNU's RAM is above 4 GB. Logged: WM0 buffer
 * done, the CSID RDI and IFE status, SMMU faults, and how much of the buffer was written.
 * sysctl kern.sweet_camhw_frame: the frame (15,000,000 bytes, 4000x3000 MIPI RAW10).
 */
#if defined(ARM64_BOARD_CONFIG_SWEET)
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/errno.h>
#include <sys/sysctl.h>
#include <kern/clock.h>
#include <kern/thread.h>
#include <kern/sched_prim.h>
#include <kern/locks.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>
#include <vm/pmap.h>
#include <vm/vm_kern.h>
#include <vm/vm_kern_xnu.h>
#include <arm/caches_internal.h>
#include <libkern/libkern.h>
#include <string.h>
#include <sys/conf.h>
#include <sys/uio.h>
#include <sys/proc.h>
#include <miscfs/devfs/devfs.h>
#include <mach/mach_time.h>
#include "sweet_spmi.h"
#include "sweet_hakios_camera.h"

extern ppnum_t pmap_find_phys(pmap_t pmap, addr64_t va);

extern vm_offset_t ml_io_map(vm_offset_t, vm_size_t);
extern int sweet_rpmh_write(const char *res, unsigned n, const uint32_t *offsets, const uint32_t *values);
void sweet_camhw_init(void);

#define CH_GCC_PA      0x00100000u
#define CH_CAMCC_PA    0x0ad00000u
#define CH_CCI_PA      0x0ac4a000u
#define CH_NORTH_PA    0x03900000u
#define CH_EAST_PA     0x03500000u
#define CH_SOUTH_PA    0x03d00000u

/* GCC branches */
#define GCC_CAMERA_AHB    0xb008u
#define GCC_CAMERA_HF_AXI 0xb030u
#define GCC_CAMERA_SF_AXI 0xb034u
#define GCC_CAMERA_XO     0xb044u
/* CAMCC */
#define CC_TITAN_GDSC     0xc1bcu
#define CC_SLOW_AHB_RCG   0x7058u
#define CC_CAMNOC_RCG     0xc170u
#define CC_CCI0_RCG       0xc108u
#define CC_MCLK1_RCG      0x5024u
#define CC_CPAS_AHB       0xc168u
#define CC_CAMNOC_AXI     0xc18cu
#define CC_CORE_AHB       0xc1c8u
#define CC_CCI0           0xc120u
#define CC_MCLK1          0x503cu

/* TLMM: north 11, 14, 19, 20; east 29, 30 */
#define PIN_VANA    11u
#define PIN_MCLK    14u
#define PIN_SDA1    19u
#define PIN_SCL1    20u
#define PIN_VANA2   29u
#define PIN_RESET   30u
/* the front camera (IMX471, DT cam-sensor@2): north 12 reset, 15 MCLK2, 31/32 CCI 1 master 0 */
#define PIN_RESET_F 12u
#define PIN_MCLK_F  15u
#define PIN_SDA_F   31u
#define PIN_SCL_F   32u
/* the ultra-wide (device tree slot 3) and the telephoto (slot 1): north unless said otherwise */
#define PIN_MCLK_U  16u
#define PIN_RESET_U 23u             /* east */
#define PIN_SDA_U   33u
#define PIN_SCL_U   34u
#define PMG_VANA_U  2u              /* PM8150L GPIOs */
#define PMG_VAF_U   4u
#define PIN_MCLK_T  13u
#define PIN_RESET_T 28u             /* east */
#define PIN_SDA_T   17u
#define PIN_SCL_T   18u
#define PIN_VANA_T  148u            /* south */
#define PIN_VAF_T   35u
#define TLMM_CFG(n) ((uint32_t)(n) * 0x1000u)
#define TLMM_IO(n)  (TLMM_CFG(n) + 4u)

/* PM8150L (SID 4) GPIO 1: the DVDD switch */
#define PMIC_SID       4u
#define PMIC_GPIO1     0xc000u
#define PG_MODE_CTL    0x40u
#define PG_DIG_VIN     0x41u
#define PG_DIG_PULL    0x42u
#define PG_OUT_SRC     0x44u
#define PG_OUT_CTL     0x45u
#define PG_EN_CTL      0x46u

/* CCI (cam_cci_hwreg.h) */
#define CCI_HW_VERSION      0x000u
#define CCI_RESET_CMD       0x004u
#define CCI_RESET_RMSK      0x0f73f3f7u
#define CCI_QUEUE_START     0x008u
#define CCI_M1_SCL_CTL      0x200u
#define CCI_M1_SDA_CTL_0    0x204u
#define CCI_M1_SDA_CTL_1    0x208u
#define CCI_M1_SDA_CTL_2    0x20cu
#define CCI_M1_MISC_CTL     0x210u
#define CCI_M1_READ_DATA    0x218u
#define CCI_M1_READ_LEVEL   0x21cu
#define CCI_M0_RD_THRESHOLD 0x120u
#define CCI_M1_RD_THRESHOLD 0x220u
#define CCI_Q_EXEC_WORDS    0x300u   /* + master * 0x200 + queue * 0x100 */
#define CCI_Q_CUR_WORDS     0x304u
#define CCI_Q_LOAD_DATA     0x310u
#define CCI_IRQ_GLOBAL_CLR  0xc00u
#define CCI_IRQ_MASK_0      0xc04u
#define CCI_IRQ_CLEAR_0     0xc08u
#define CCI_IRQ_STATUS_0    0xc0cu
#define CCI_IRQ_MASK_1      0xc10u
#define CCI_IRQ_CLEAR_1     0xc14u
#define CCI_IRQ_STATUS_1    0xc18u
#define CCI_ST0_RST_DONE    0x1000000u
#define CCI_ST0_M1_RD_DONE  0x1000u
#define CCI_ST0_M1_ERROR    0x60ee6000u
#define CCI_QUEUE           1u
/* the controller and master in use (cc): CCI 0 master 1 for the rear sensor and its lens, CCI 1 master 0 for the front */
static struct {
	vm_offset_t base;
	unsigned m;
	bool fast;                      /* 400 kHz, else 100 */
} cc;
#define CCI_QOFF            (cc.m * 0x200u + CCI_QUEUE * 0x100u)
#define CCI_MR(off)         (0x100u + cc.m * 0x100u + (off))     /* SCL, SDA 0-2, MISC, READ_DATA, READ_LEVEL */
#define CCI_RD_DONE         (cc.m ? 0x1000u : 0x1u)
#define CCI_Q0_REPORT       (cc.m ? 0x10000u : 0x10u)
#define CCI_ERR             (cc.m ? 0x60ee6000u : 0x18000ee6u)
#define CCI_MRESET          (cc.m ? 0x3f001u : 0x3f1u)
/* queue commands (cam_cci_dev.h) */
#define CMD_SET_PARAM       1u
#define CMD_LOCK            6u
#define CMD_UNLOCK          7u
#define CMD_READ            10u
#define CMD_WRITE_DISABLE_P 11u

#define CH_CSIPHY1_PA  0x0ac66000u
#define CH_CSIPHY2_PA  0x0ac67000u
#define CH_CCI1_PA     0x0ac4b000u
#define CH_CSID1_PA    0x0acba000u
#define CH_IFE1_PA     0x0acb6000u
#define CH_SMMU_PA     0x15000000u
#define CH_SMMU_SIZE   0x00100000u
/* IFE streams on the apps SMMU (DT msm_cam_smmu_ife: 0x840..0xe60 / mask 0x620, one SMR covers all eight) */
#define IFE_SID        0x840u
#define IFE_SID_MASK   0x620u
/* the frame: one 4000x3000 MIPI RAW10 frame, 5000 bytes a line, written as received (RDI frame-based mode) */
#define FRAME_PITCH    5008u           /* the WM writes each 5000-byte line padded to 16 bytes (camhw6 frame) */
#define FRAME_BYTES    (FRAME_PITCH * 3000u)
#define FRAME_ALLOC    (22u << 20)      /* the ultra-wide's 5824 x 3496 */
#define FRAME_L3       (FRAME_ALLOC >> 21)     /* page tables a buffer takes: 2 MB each */
#define FRAME_IOVA     0x10000000u     /* buffer n at FRAME_IOVA + n * FRAME_ALLOC */
#define NBUF           4u              /* streaming: one being written, one latched next, the newest done, one being read */
/*
 * The IMX586's focus pixels (2026-12-26): the 4000x3000 mode sends them as a second picture, VC 0 / DT 0x34, RAW10, 992x1488: for each
 * 16x16 of the picture's pixels 4 across and 8 down, left and right halves by turns (the phone's own sensor module file). As Android
 * was recorded doing: CSID 1 RDI1, CID 1, to write master 1; here as received, like the frame. One buffer beside each frame's.
 */
#define PD_PITCH       1248u            /* 1240 bytes a line, padded to 16 */
#define PD_LINES       1488u
#define PD_ALLOC       (2u << 20)
#define PD_IOVA        (FRAME_IOVA + NBUF * FRAME_ALLOC)
#define TABLE_PAGES    (2u + NBUF * (FRAME_L3 + 1u))
#define WM1(reg)       ((reg) + 0x100u) /* write master 1's, from write master 0's name */
#define CSID_RDI1(reg) ((reg) + 0x100u) /* the same for CSID_RDI0_CFG0 .. LINE_PER */
/* more CAMCC (step 2b) */
#define CC_PLL4           0x4000u
#define CC_CAMNOC_AXI_RCG 0xc170u
/* IFE 175 (cam_vfe175.h): top */
#define IFE_HW_VERSION    0x0000u
#define IFE_GLOBAL_RESET  0x0018u
#define IFE_IRQ_GLOBAL_CLR 0x0058u
#define IFE_IRQ_MASK0     0x005cu
#define IFE_IRQ_MASK1     0x0060u
#define IFE_IRQ_CLR0      0x0064u
#define IFE_IRQ_CLR1      0x0068u
#define IFE_IRQ_ST0       0x006cu
#define IFE_IRQ_ST1       0x0070u
#define IFE_VIOLATION     0x007cu
#define IFE_REG_UPDATE    0x04acu
/* IFE bus (ver2) and write master 0 (RDI0) */
#define BUS_HW_VERSION    0x2000u
#define BUS_CGC_OVD       0x200cu
#define BUS_IRQ_MASK0     0x2044u
#define BUS_IRQ_MASK1     0x2048u
#define BUS_IRQ_MASK2     0x204cu
#define BUS_IRQ_CLR0      0x2050u
#define BUS_IRQ_CLR1      0x2054u
#define BUS_IRQ_CLR2      0x2058u
#define BUS_IRQ_ST0       0x205cu
#define BUS_IRQ_ST1       0x2060u
#define BUS_IRQ_ST2       0x2064u
#define BUS_IRQ_GLOBAL_CLR 0x2068u
#define WM0_STATUS0       0x2200u
#define WM0_STATUS1       0x2204u
#define WM0_CFG           0x2208u
#define WM0_IMAGE_ADDR    0x2214u
#define WM0_IMAGE_OFFSET  0x2218u
#define WM0_WIDTH         0x221cu
#define WM0_HEIGHT        0x2220u
#define WM0_PACKER        0x2224u
#define WM0_STRIDE        0x2228u
#define WM0_SUB_PERIOD    0x2248u
#define WM0_SUB_PATTERN   0x224cu
#define WM0_DROP_PERIOD   0x2250u
#define WM0_DROP_PATTERN  0x2254u
#define WM0_FRAME_INC     0x2258u
#define WM0_BURST_LIMIT   0x225cu
/* CSID 175 RDI0 */
#define CSID_RDI0_IRQ_ST   0x040u
#define CSID_RDI0_IRQ_MASK 0x044u
#define CSID_RDI0_IRQ_CLR  0x048u
#define CSID_RDI0_CFG0     0x300u
#define CSID_RDI0_CFG1     0x304u
#define CSID_RDI0_CTRL     0x308u
#define CSID_RDI0_DROP_PAT 0x30cu
#define CSID_RDI0_DROP_PER 0x310u
#define CSID_RDI0_SUB_PAT  0x314u
#define CSID_RDI0_SUB_PER  0x318u
#define CSID_RDI0_PIX_PAT  0x324u
#define CSID_RDI0_PIX_PER  0x328u
#define CSID_RDI0_LINE_PAT 0x32cu
#define CSID_RDI0_LINE_PER 0x330u
#define CSID_RDI0_STATUS   0x350u
#define CSID_RDI0_MEASURE_CFG0 0x370u
#define CSID_RDI0_MEASURE0 0x378u
#define CSID_RDI0_BYTES_PING 0x3e0u
/* more CAMCC (step 2a) */
#define CC_PLL0           0x0000u
#define CC_IFE1_GDSC      0xb004u
#define CC_CPHY_RX_RCG    0xa064u
#define CC_CSI1PHYTMR_RCG 0x6028u
#define CC_IFE1_CSID_RCG  0xb034u
#define CC_IFE1_RCG       0xb010u
#define CC_CSIPHY1        0x6044u
#define CC_CSI1PHYTMR     0x6040u
#define CC_IFE1_CSID      0xb04cu
#define CC_IFE1_CPHY_RX   0xb054u
#define CC_IFE1           0xb028u
#define CC_IFE1_AXI       0xb058u
/* front camera (camcc-sm8150.c) */
#define CC_CCI1_RCG       0xc124u
#define CC_CCI1           0xc13cu
#define CC_MCLK2_RCG      0x5044u
#define CC_MCLK2          0x505cu
#define CC_CSI2PHYTMR_RCG 0x604cu
#define CC_CSI2PHYTMR     0x6064u
#define CC_CSIPHY2        0x6068u
/* the ultra-wide (MCLK3, CSIPHY 3) and the telephoto (MCLK0, CSIPHY 0): camcc-sm8150's offsets */
#define CC_MCLK0_RCG      0x5004u
#define CC_MCLK0          0x501cu
#define CC_MCLK3_RCG      0x5064u
#define CC_MCLK3          0x507cu
#define CC_CSI0PHYTMR_RCG 0x6004u
#define CC_CSI0PHYTMR     0x601cu
#define CC_CSIPHY0        0x6020u
#define CC_CSI3PHYTMR_RCG 0x6070u
#define CC_CSI3PHYTMR     0x6088u
#define CC_CSIPHY3        0x608cu
#define IMX471_SID        0x10u         /* 8-bit 0x20 */
#define IMX471_ID         0x0471u
#define IMX481_SID        0x1au
#define IMX481_ID         0x0481u
#define S5K3M5_SID        0x10u         /* 8-bit 0x20, on another bus than the front's */
#define S5K3M5_ID         0x30d5u       /* register 0 */
/* CSID 175 */
#define CSID_HW_VERSION   0x000u
#define CSID_RST_STROBES  0x010u
#define CSID_TOP_IRQ_ST   0x070u
#define CSID_TOP_IRQ_CLR  0x078u
#define CSID_IRQ_CMD      0x080u
#define CSID_RX_IRQ_ST    0x020u
#define CSID_RX_IRQ_MASK  0x024u
#define CSID_RX_IRQ_CLR   0x028u
#define CSID_RX_CFG0      0x100u
#define CSID_RX_CFG1      0x104u
#define CSID_RX_CAPTURE   0x108u
#define CSID_RX_RST       0x110u
#define CSID_RX_LONG0     0x130u
#define CSID_RX_LONG1     0x134u
#define CSID_RX_CPHY_HDR  0x13cu
#define CSID_RX_PKTS      0x160u
#define CSID_RX_ECC       0x164u
#define CSID_RX_CRC       0x168u

#define IMX586_SID     0x1au
#define IMX586_ID_REG  0x0016u
#define IMX586_ID      0x0586u

#include "sweet_camhw_imx586.h"
#include "sweet_camhw_imx471.h"
#include "sweet_camhw_imx481.h"
#include "sweet_camhw_s5k3m5.h"

/* CSIPHY v1.1 C-PHY lane settings, lanes 0-2 (cam_csiphy_1_1_hwreg.h csiphy_3ph_v1_1_reg) */
enum { P_DEF, P_SETTLE_LO, P_SETTLE_HI };
static const struct { uint16_t reg; uint8_t val, kind; } cphy_lane[3][43] = {
	{
		{ 0x0144, 0xb6, P_DEF },
		{ 0x015c, 0x40, P_DEF },
		{ 0x0990, 0x00, P_DEF },
		{ 0x0994, 0x00, P_DEF },
		{ 0x0998, 0x00, P_DEF },
		{ 0x0990, 0x48, P_DEF },
		{ 0x0994, 0x0f, P_DEF },
		{ 0x0998, 0x0a, P_DEF },
		{ 0x098c, 0x50, P_DEF },
		{ 0x098c, 0x5f, P_DEF },
		{ 0x0168, 0x8e, P_DEF },
		{ 0x016c, 0x59, P_DEF },
		{ 0x0104, 0x06, P_DEF },
		{ 0x010c, 0x12, P_SETTLE_LO },
		{ 0x0108, 0x00, P_SETTLE_HI },
		{ 0x0114, 0x20, P_DEF },
		{ 0x0150, 0x00, P_DEF },
		{ 0x0188, 0x00, P_DEF },
		{ 0x018c, 0x7f, P_DEF },
		{ 0x0190, 0x7f, P_DEF },
		{ 0x0118, 0x3e, P_DEF },
		{ 0x011c, 0x41, P_DEF },
		{ 0x0120, 0x41, P_DEF },
		{ 0x0124, 0x7f, P_DEF },
		{ 0x0128, 0x00, P_DEF },
		{ 0x012c, 0x00, P_DEF },
		{ 0x0144, 0x32, P_DEF },
		{ 0x0160, 0x02, P_DEF },
		{ 0x01cc, 0x41, P_DEF },
		{ 0x0164, 0x00, P_DEF },
		{ 0x01dc, 0x50, P_DEF },
		{ 0x09b0, 0x40, P_DEF },
		{ 0x015c, 0x40, P_DEF },
		{ 0x09b0, 0x40, P_DEF },
		{ 0x0980, 0x00, P_DEF },
		{ 0x09b0, 0x23, P_DEF },
		{ 0x015c, 0x40, P_DEF },
		{ 0x0984, 0x00, P_DEF },
		{ 0x0988, 0x04, P_DEF },
		{ 0x09ac, 0x55, P_DEF },
		{ 0x01dc, 0xa0, P_DEF },
		{ 0x0164, 0x2b, P_DEF },
		{ 0x0800, 0x02, P_DEF },
	},
	{
		{ 0x0344, 0xb6, P_DEF },
		{ 0x035c, 0x40, P_DEF },
		{ 0x0a90, 0x00, P_DEF },
		{ 0x0a94, 0x00, P_DEF },
		{ 0x0a98, 0x00, P_DEF },
		{ 0x0a90, 0x48, P_DEF },
		{ 0x0a94, 0x0f, P_DEF },
		{ 0x0a98, 0x0a, P_DEF },
		{ 0x0a8c, 0x50, P_DEF },
		{ 0x0a8c, 0x5f, P_DEF },
		{ 0x0368, 0x8e, P_DEF },
		{ 0x036c, 0x59, P_DEF },
		{ 0x0304, 0x06, P_DEF },
		{ 0x030c, 0x12, P_SETTLE_LO },
		{ 0x0308, 0x00, P_SETTLE_HI },
		{ 0x0314, 0x20, P_DEF },
		{ 0x0350, 0x00, P_DEF },
		{ 0x0388, 0x00, P_DEF },
		{ 0x038c, 0x7f, P_DEF },
		{ 0x0390, 0x7f, P_DEF },
		{ 0x0318, 0x3e, P_DEF },
		{ 0x031c, 0x41, P_DEF },
		{ 0x0320, 0x41, P_DEF },
		{ 0x0324, 0x7f, P_DEF },
		{ 0x0328, 0x00, P_DEF },
		{ 0x032c, 0x00, P_DEF },
		{ 0x0344, 0x32, P_DEF },
		{ 0x0360, 0x02, P_DEF },
		{ 0x03cc, 0x41, P_DEF },
		{ 0x0364, 0x00, P_DEF },
		{ 0x03dc, 0x50, P_DEF },
		{ 0x0ab0, 0x40, P_DEF },
		{ 0x035c, 0x40, P_DEF },
		{ 0x0ab0, 0x40, P_DEF },
		{ 0x0a80, 0x00, P_DEF },
		{ 0x0ab0, 0x23, P_DEF },
		{ 0x035c, 0x40, P_DEF },
		{ 0x0a84, 0x00, P_DEF },
		{ 0x0a88, 0x04, P_DEF },
		{ 0x0aac, 0x55, P_DEF },
		{ 0x03dc, 0xa0, P_DEF },
		{ 0x0364, 0x2b, P_DEF },
		{ 0x0800, 0x02, P_DEF },
	},
	{
		{ 0x0544, 0xb6, P_DEF },
		{ 0x055c, 0x40, P_DEF },
		{ 0x0b90, 0x00, P_DEF },
		{ 0x0b94, 0x00, P_DEF },
		{ 0x0b98, 0x00, P_DEF },
		{ 0x0b90, 0x48, P_DEF },
		{ 0x0b94, 0x0f, P_DEF },
		{ 0x0b98, 0x0a, P_DEF },
		{ 0x0b8c, 0x50, P_DEF },
		{ 0x0b8c, 0x5f, P_DEF },
		{ 0x0568, 0x8e, P_DEF },
		{ 0x056c, 0x59, P_DEF },
		{ 0x0504, 0x06, P_DEF },
		{ 0x050c, 0x12, P_SETTLE_LO },
		{ 0x0508, 0x00, P_SETTLE_HI },
		{ 0x0514, 0x20, P_DEF },
		{ 0x0550, 0x00, P_DEF },
		{ 0x0588, 0x00, P_DEF },
		{ 0x058c, 0x7f, P_DEF },
		{ 0x0590, 0x7f, P_DEF },
		{ 0x0518, 0x3e, P_DEF },
		{ 0x051c, 0x41, P_DEF },
		{ 0x0520, 0x41, P_DEF },
		{ 0x0524, 0x7f, P_DEF },
		{ 0x0528, 0x00, P_DEF },
		{ 0x052c, 0x00, P_DEF },
		{ 0x0544, 0x32, P_DEF },
		{ 0x0560, 0x02, P_DEF },
		{ 0x05cc, 0x41, P_DEF },
		{ 0x0564, 0x00, P_DEF },
		{ 0x05dc, 0x50, P_DEF },
		{ 0x0bb0, 0x40, P_DEF },
		{ 0x055c, 0x40, P_DEF },
		{ 0x0bb0, 0x40, P_DEF },
		{ 0x0b80, 0x00, P_DEF },
		{ 0x0bb0, 0x23, P_DEF },
		{ 0x055c, 0x40, P_DEF },
		{ 0x0b84, 0x00, P_DEF },
		{ 0x0b88, 0x04, P_DEF },
		{ 0x0bac, 0x55, P_DEF },
		{ 0x05dc, 0xa0, P_DEF },
		{ 0x0564, 0x2b, P_DEF },
		{ 0x0800, 0x02, P_DEF },
	},
};
#define CPHY_SETTLE 0x0eu      /* Android's settle count on this phone */
#define CPHY_LANE_ENABLE 0x2au /* trios 0-2 */

static struct {
	vm_offset_t gcc, camcc, cci, cci1, north, east, south, csiphy, csiphys[4], csid, ife, smmu;
	vm_offset_t buf[NBUF];          /* FRAME_ALLOC bytes each, wired */
	vm_offset_t frame;              /* buf[0]: the test capture's, for sysctl kern.sweet_camhw_frame */
	vm_offset_t pd;                 /* PD_ALLOC bytes for each of them: its focus pixels */
	vm_offset_t tables;             /* 4K pages: L1, L2, FRAME_L3 L3 per buffer */
	uint64_t tables_pa;
	unsigned frame_len;             /* bytes of the last frame (0 none) */
	lck_grp_t *grp;
	lck_mtx_t *lock;
	int last;               /* the last ID read, or -errno */
} ch;
static int ch_sleep_chan;
static unsigned ch_slow;                /* 1 << sensor: it did not start at 400 kHz, 100 from then on (cs_start) */
/* the sensors, numbered as /dev/hakios-camera numbers them (hakios.camera.h) */
enum { CAM_WIDE = 1, CAM_FRONT = 2, CAM_ULTRA = 3, CAM_TELE = 4 };
static unsigned ch_cam = CAM_WIDE;      /* the one being set up */

/* the receive side of each: its CSIPHY, D-PHY settle count (0: C-PHY), clocks, and the lines of its frames */
static const struct ch_rx {
	uint32_t phy_pa, phy, settle, csid_cfg, timer_rcg, timer, phy_clk, frame_inc;
} ch_rx[5] = {
	[CAM_WIDE]  = { 0x0ac66000u, 1, 0,    0x01102102u, CC_CSI1PHYTMR_RCG, CC_CSI1PHYTMR, CC_CSIPHY1, FRAME_BYTES },
	[CAM_FRONT] = { 0x0ac67000u, 2, 0x0e, 0x00232103u, CC_CSI2PHYTMR_RCG, CC_CSI2PHYTMR, CC_CSIPHY2, FRAME_BYTES },
	[CAM_ULTRA] = { 0x0ac68000u, 3, 0x0e, 0x00332103u, CC_CSI3PHYTMR_RCG, CC_CSI3PHYTMR, CC_CSIPHY3, 5824u * 3496u },
	[CAM_TELE]  = { 0x0ac65000u, 0, 0x10, 0x00032103u, CC_CSI0PHYTMR_RCG, CC_CSI0PHYTMR, CC_CSIPHY0, 5264u * 3120u },
};

/* MMIO as single base-register LDR/STR (as sweet_gpu.c): the hypervisor traps the apps SMMU and decodes only that */
static uint32_t
ch_rd(vm_offset_t base, uint32_t off)
{
	uint32_t v;
	volatile uint32_t *p = (volatile uint32_t *)(base + off);
	__asm__ volatile("ldr %w0, [%1]" : "=r"(v) : "r"(p) : "memory");
	__asm__ volatile("dmb oshld" ::: "memory");
	return v;
}

static void
ch_wr(vm_offset_t base, uint32_t off, uint32_t val)
{
	volatile uint32_t *p = (volatile uint32_t *)(base + off);
	__asm__ volatile("dmb oshst" ::: "memory");
	__asm__ volatile("str %w0, [%1]" : : "r"(val), "r"(p) : "memory");
	__asm__ volatile("dsb osh" ::: "memory");
}

static void
ch_wait(unsigned ms)
{
	uint64_t deadline;
	clock_interval_to_deadline(ms, NSEC_PER_MSEC, &deadline);
	(void)assert_wait_deadline(&ch_sleep_chan, THREAD_UNINT, deadline);
	thread_block(THREAD_CONTINUE_NULL);
}

/* poll (base + off) & mask until it is (set ? mask : 0), up to us microseconds */
static bool
ch_poll(vm_offset_t base, uint32_t off, uint32_t mask, bool set, unsigned us)
{
	for (unsigned i = 0; i < us; ++i) {
		uint32_t v = ch_rd(base, off) & mask;
		if (set ? v == mask : v == 0) {
			return true;
		}
		delay(1);
	}
	return false;
}

/*
 * a branch clock on: CBCR bit 0, then CLK_OFF (bit 31) clear -- except the BRANCH_HALT_DELAY ones (gcc camera_ahb
 * and camera_xo, which are also hardware-gated, and camcc core_ahb), whose CLK_OFF does not follow: a short wait.
 * (TEST camhw-1: gcc_camera_ahb read 0x80000003 -- enabled, HW_CTL -- and was taken for a failure.)
 */
static bool
ch_branch_check(vm_offset_t base, uint32_t cbcr, const char *name, bool check)
{
	ch_wr(base, cbcr, ch_rd(base, cbcr) | 1u);
	if (!check) {
		delay(10);
		return true;
	}
	bool ok = ch_poll(base, cbcr, 1u << 31, false, 2000);
	if (!ok) {
		printf("SWEET CAMHW: clock %s did not come on (cbcr %#x)\n", name, ch_rd(base, cbcr));
	}
	return ok;
}

static bool
ch_branch(vm_offset_t base, uint32_t cbcr, const char *name)
{
	return ch_branch_check(base, cbcr, name, true);
}

static void
ch_branch_off(vm_offset_t base, uint32_t cbcr)
{
	ch_wr(base, cbcr, ch_rd(base, cbcr) & ~1u);
}

/* an RCG on XO (source 0, divider bypassed, no M/N): CFG_RCGR = 0, then CMD_RCGR UPDATE */
static bool
ch_rcg_xo(uint32_t cmd_rcgr, const char *name)
{
	ch_wr(ch.camcc, cmd_rcgr + 4u, 0);
	ch_wr(ch.camcc, cmd_rcgr, ch_rd(ch.camcc, cmd_rcgr) | 1u);
	bool ok = ch_poll(ch.camcc, cmd_rcgr, 1u, false, 2000);
	if (!ok) {
		printf("SWEET CAMHW: rcg %s update stuck (cmd %#x)\n", name, ch_rd(ch.camcc, cmd_rcgr));
	}
	return ok;
}

/* TLMM: pull (0 none, 1 down, 3 up), function, drive code (0 = 2 mA), output enable, level */
static void
ch_gpio(vm_offset_t tile, unsigned pin, unsigned pull, unsigned func, bool out, bool high)
{
	if (out) {
		ch_wr(tile, TLMM_IO(pin), high ? 2u : 0u);
	}
	ch_wr(tile, TLMM_CFG(pin), pull | (func << 2) | (0u << 6) | (out ? 1u << 9 : 0u));
	if (out) {
		ch_wr(tile, TLMM_IO(pin), high ? 2u : 0u);
	}
}

/* RPMh rail votes (cmd-db names): LDOs at HPM (7), bob without a mode vote */
static int
ch_ldo(const char *res, unsigned mv)
{
	const uint32_t offsets[3] = { 0, 8, 4 };
	const uint32_t values[3] = { mv, 7, 1 };
	int e = sweet_rpmh_write(res, 3, offsets, values);
	printf("SWEET CAMHW: rail %s %u mV -> %d\n", res, mv, e);
	return e;
}

static int
ch_bob(unsigned mv)
{
	const uint32_t offsets[2] = { 0, 4 };
	const uint32_t values[2] = { mv, 1 };
	int e = sweet_rpmh_write("bobc1", 2, offsets, values);
	printf("SWEET CAMHW: rail bobc1 %u mV -> %d\n", mv, e);
	return e;
}

/* PM8150L GPIO 1 as a digital output (VIN0, no pull), high or low */
static int
ch_pmic_gpio(bool high)
{
	int e = 0;
	if (sweet_spmi_init() != 0) {
		return -1;
	}
	e |= sweet_spmi_write(PMIC_SID, PMIC_GPIO1 + PG_MODE_CTL, 0x01);       /* digital output */
	e |= sweet_spmi_write(PMIC_SID, PMIC_GPIO1 + PG_DIG_VIN, 0x00);        /* VIN0 */
	e |= sweet_spmi_write(PMIC_SID, PMIC_GPIO1 + PG_DIG_PULL, 0x05);       /* no pull */
	e |= sweet_spmi_write(PMIC_SID, PMIC_GPIO1 + PG_OUT_SRC, high ? 0x80 : 0x00);  /* invert of constant low */
	e |= sweet_spmi_write(PMIC_SID, PMIC_GPIO1 + PG_EN_CTL, 0x80);
	uint8_t mode = 0xff, src = 0xff, en = 0xff;
	(void)sweet_spmi_read(PMIC_SID, PMIC_GPIO1 + PG_MODE_CTL, &mode);
	(void)sweet_spmi_read(PMIC_SID, PMIC_GPIO1 + PG_OUT_SRC, &src);
	(void)sweet_spmi_read(PMIC_SID, PMIC_GPIO1 + PG_EN_CTL, &en);
	printf("SWEET CAMHW: PM8150L GPIO1 %s -> %d (mode %#x src %#x en %#x)\n", high ? "high" : "low", e, mode, src, en);
	return e;
}


/* ---------------------------------------------------------------- the front camera's pop-up motor (step 5)
 *
 * A stepper behind a TI DRV8834 (Android: oneplus_motor + drv8834; NOTES.md "Front camera"): STEP = PM8150L GPIO 10
 * in func1 from the PM8150L (SID 5) LPG channel 2 (0xbd00), DIR = PM8150L GPIO 11 (low up, high down), M1 = PM8150L GPIO 8 (high)
 * and M0 = PM8150B GPIO 5 (high impedance): 1/32 microsteps; nSLEEP = PM8150 GPIO 10, the motor supply's boost =
 * PM8150B GPIO 12. Android moves it by time (outputs/android-frontcam/): 100 ms at a 104166 ns step period, then
 * 12000 ns, stopped by a timer at 618 ms going up and 626 ms going down; the LPG settings are what pwm-qti-lpg.c
 * makes of those periods (19.2 MHz clock, prediv 1, 6-bit size: exponent 5 = 106496 ns, exponent 2 = 13312 ns, 50 %).
 * The pin order is the DRV8834 datasheet's (no source for OnePlus's driver): boost on, mode/direction set, nSLEEP high,
 * 2 ms, steps; off in reverse. The hall sensors (MXM1120 on QUP SE1) are not read yet: where the camera is, is what
 * this code last did (it is down at boot as Android leaves it).
 * sysctl kern.sweet_popup: reads 0 down, 1 up, -1 unknown (a move failed); write 1 raise (from down), 2 lower (from
 * up), 3 nudge (from down: 100 ms up at the slow rate, about 2 % of the travel, then the same down), 4 lower whatever
 * it was (recovery).
 */
#define PG_SID_PM8150   0u
#define PG_SID_PM8150B  2u
#define PG_SID_PM8150L  4u
#define LPG_SID         5u
#define LPG2            0xbd00u
#define PGB(n)          (0xc000u + ((unsigned)(n) - 1u) * 0x100u)

static int pop_pos = 0;                 /* 0 down, 1 up, -1 unknown */

/* a PMIC GPIO (LV/MV): mode 0x40, VIN 0x41, pull 0x42, output source 0x44 (bit 7 invert, low bits function),
 * output control 0x45 (buffer type << 4 | strength), enable 0x46 (bit 7) -- as pinctrl-spmi-gpio.c writes them */
static int
pop_gpio(unsigned sid, unsigned n, uint8_t mode, uint8_t pull, uint8_t src, uint8_t strength, bool enable)
{
	unsigned b = PGB(n);
	int e = 0;
	e |= sweet_spmi_write(sid, b + 0x41, 0x00);
	e |= sweet_spmi_write(sid, b + 0x42, pull);
	e |= sweet_spmi_write(sid, b + 0x45, strength);
	e |= sweet_spmi_write(sid, b + 0x40, mode);
	e |= sweet_spmi_write(sid, b + 0x44, src);
	e |= sweet_spmi_write(sid, b + 0x46, enable ? 0x80 : 0x00);
	return e;
}

static int
pop_out(unsigned sid, unsigned n, bool high, uint8_t pull, uint8_t strength)
{
	return pop_gpio(sid, n, 0x01, pull, high ? 0x80 : 0x00, strength, true);
}

/* the LPG channel: period by exponent (6-bit, 19.2 MHz, prediv 1), 50 %, out on or off */
static int
pop_pwm(unsigned exponent, bool on)
{
	int e = 0;
	if (on) {
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x41, 0x03);              /* size 6 bits, clock 19.2 MHz */
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x42, (uint8_t)exponent); /* prediv 1 */
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x43, 0x20);              /* glitch removal */
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x44, 32);                /* 50 % of 64 */
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x45, 0);
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x47, 0x01);              /* sync */
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x46, 0x84);              /* out on, source the PWM value */
	} else {
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x46, 0x04);              /* out off */
	}
	return e;
}

/* everything as Android leaves it between moves: driver asleep, boost off, M1 high, M0 open, DIR low, STEP on the LPG */
static int
pop_idle(void)
{
	int e = pop_pwm(0, false);
	e |= pop_out(PG_SID_PM8150, 10, false, 0x05, 0x03);             /* nSLEEP low */
	e |= pop_out(PG_SID_PM8150B, 12, false, 0x04, 0x03);            /* boost off */
	e |= pop_out(PG_SID_PM8150L, 8, true, 0x05, 0x01);              /* M1 high */
	e |= pop_gpio(PG_SID_PM8150B, 5, 0x00, 0x05, 0x00, 0x01, false); /* M0 high impedance */
	e |= pop_out(PG_SID_PM8150L, 11, false, 0x05, 0x01);            /* DIR low */
	e |= pop_gpio(PG_SID_PM8150L, 10, 0x01, 0x05, 0x02, 0x01, true); /* STEP: func1 (the LPG) */
	return e;
}

/* one move: up (true) or down, for total_ms; slow_only stops after the 100 ms slow part */
static int
pop_move(bool up, unsigned total_ms, bool slow_only)
{
	uint64_t t0, t1, t2, ns;
	int e = pop_idle();
	if (e) {
		printf("SWEET POPUP: the pins could not be set (SPMI) -- not moving\n");
		return EIO;
	}
	e |= pop_out(PG_SID_PM8150B, 12, true, 0x04, 0x03);             /* boost on */
	ch_wait(5);
	e |= pop_out(PG_SID_PM8150L, 11, !up, 0x05, 0x01);              /* DIR: low raises (camhw10: high lowered it) */
	e |= pop_out(PG_SID_PM8150, 10, true, 0x05, 0x03);              /* nSLEEP high */
	ch_wait(2);
	if (e) {
		(void)pop_idle();
		printf("SWEET POPUP: driver power-up failed (SPMI) -- not moving\n");
		return EIO;
	}
	t0 = mach_absolute_time();
	e = pop_pwm(5, true);                                           /* 106496 ns */
	ch_wait(100);
	t1 = mach_absolute_time();
	if (!slow_only && e == 0) {
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x42, 0x02);      /* 13312 ns */
		e |= sweet_spmi_write(LPG_SID, LPG2 + 0x47, 0x01);
		absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
		if (e == 0 && ns / 1000000u < total_ms) {
			ch_wait(total_ms - (unsigned)(ns / 1000000u));
		}
	}
	t2 = mach_absolute_time();
	int e2 = pop_pwm(0, false);                                     /* steps off first, whatever happened */
	e2 |= pop_out(PG_SID_PM8150, 10, false, 0x05, 0x03);            /* nSLEEP low */
	e2 |= pop_out(PG_SID_PM8150B, 12, false, 0x04, 0x03);           /* boost off */
	uint64_t slow_ns, all_ns;
	absolutetime_to_nanoseconds(t1 - t0, &slow_ns);
	absolutetime_to_nanoseconds(t2 - t0, &all_ns);
	printf("SWEET POPUP: %s%s: slow %llu ms, all %llu ms -> %d/%d\n", up ? "up" : "down", slow_only ? " (nudge)" : "",
	    slow_ns / 1000000ull, all_ns / 1000000ull, e, e2);
	return (e || e2) ? EIO : 0;
}

static int
pop_command(int what)
{
	if (sweet_spmi_init() != 0) {
		return ENODEV;
	}
	int e;
	switch (what) {
	case 1:
		if (pop_pos != 0) {
			return EBUSY;
		}
		e = pop_move(true, 618, false);
		pop_pos = e ? -1 : 1;
		return e;
	case 2:
		if (pop_pos != 1) {
			return EBUSY;
		}
		e = pop_move(false, 626, false);
		pop_pos = e ? -1 : 0;
		return e;
	case 3:
		if (pop_pos != 0) {
			return EBUSY;
		}
		e = pop_move(true, 0, true);
		ch_wait(300);
		if (e == 0) {
			e = pop_move(false, 0, true);
		}
		pop_pos = e ? -1 : 0;
		return e;
	case 4:
		e = pop_move(false, 626, false);
		pop_pos = e ? -1 : 0;
		return e;
	default:
		return EINVAL;
	}
}

static bool
ch_clocks_on(void)
{
	bool ok = true;
	(void)ch_branch_check(ch.gcc, GCC_CAMERA_AHB, "gcc_camera_ahb", false);
	(void)ch_branch_check(ch.gcc, GCC_CAMERA_XO, "gcc_camera_xo", false);
	/* the AXI clocks are for frames, not for the CCI: logged, not fatal (they may want a bus vote first) */
	(void)ch_branch(ch.gcc, GCC_CAMERA_HF_AXI, "gcc_camera_hf_axi");
	(void)ch_branch(ch.gcc, GCC_CAMERA_SF_AXI, "gcc_camera_sf_axi");
	/* titan_top GDSC: clear SW_COLLAPSE, wait PWR_ON */
	uint32_t g = ch_rd(ch.camcc, CC_TITAN_GDSC);
	ch_wr(ch.camcc, CC_TITAN_GDSC, g & ~1u);
	if (!ch_poll(ch.camcc, CC_TITAN_GDSC, 1u << 31, true, 5000)) {
		printf("SWEET CAMHW: titan_top GDSC did not power on (%#x -> %#x)\n", g, ch_rd(ch.camcc, CC_TITAN_GDSC));
		return false;
	}
	ok &= ch_rcg_xo(CC_SLOW_AHB_RCG, "slow_ahb");
	ok &= ch_rcg_xo(CC_CAMNOC_RCG, "camnoc_axi");
	ok &= ch_rcg_xo(CC_CCI0_RCG, "cci_0");
	ok &= ch_branch(ch.camcc, CC_CPAS_AHB, "cpas_ahb");
	(void)ch_branch(ch.camcc, CC_CAMNOC_AXI, "camnoc_axi");
	(void)ch_branch_check(ch.camcc, CC_CORE_AHB, "core_ahb", false);
	ok &= ch_branch(ch.camcc, CC_CCI0, "cci_0");
	printf("SWEET CAMHW: clocks: gcc ahb %#x xo %#x hf %#x sf %#x; cpas %#x camnoc %#x core %#x cci %#x -> %s\n",
	    ch_rd(ch.gcc, GCC_CAMERA_AHB), ch_rd(ch.gcc, GCC_CAMERA_XO), ch_rd(ch.gcc, GCC_CAMERA_HF_AXI),
	    ch_rd(ch.gcc, GCC_CAMERA_SF_AXI), ch_rd(ch.camcc, CC_CPAS_AHB), ch_rd(ch.camcc, CC_CAMNOC_AXI),
	    ch_rd(ch.camcc, CC_CORE_AHB), ch_rd(ch.camcc, CC_CCI0), ok ? "ok" : "FAILED");
	return ok;
}

/* the CCI: reset, interrupts masked in (status polled), standard-mode timings for 19.2 MHz on master 1 */
static bool
ch_cci_init(void)
{
	uint32_t ver = ch_rd(cc.base, CCI_HW_VERSION);
	printf("SWEET CAMHW: CCI hw version %#x (Android's 0x10070000)\n", ver);
	if (ver == 0 || ver == 0xffffffffu) {
		return false;
	}
	ch_wr(cc.base, CCI_IRQ_MASK_0, 0x7fff7ff7u);
	ch_wr(cc.base, CCI_IRQ_MASK_1, 0x00110000u);
	ch_wr(cc.base, CCI_IRQ_CLEAR_0, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_CLEAR_1, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_GLOBAL_CLR, 1u);
	ch_wr(cc.base, CCI_RESET_CMD, CCI_RESET_RMSK);
	ch_wr(cc.base, CCI_RESET_CMD, 1u);
	if (!ch_poll(cc.base, CCI_IRQ_STATUS_0, CCI_ST0_RST_DONE, true, 100000)) {
		printf("SWEET CAMHW: CCI reset not acknowledged (status %#x)\n", ch_rd(cc.base, CCI_IRQ_STATUS_0));
		return false;
	}
	ch_wr(cc.base, CCI_IRQ_CLEAR_0, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_CLEAR_1, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_GLOBAL_CLR, 1u);
	ch_wr(cc.base, CCI_M0_RD_THRESHOLD, 0x30u);
	ch_wr(cc.base, CCI_M1_RD_THRESHOLD, 0x30u);
	/* Android's standard mode at 37.5 MHz (thigh 201, tlow 174, tsu_sto 204, tsu_sta 231, thd_dat 22,
	 * thd_sta 162, tbuf 227, trdhld 6, tsp 3), halved for 19.2 MHz: about 100 kHz */
	if (cc.fast) {
		/* fast mode the same way (its 38, 56, 40, 40, 22, 35, 62, halved): about 400 kHz */
		ch_wr(cc.base, CCI_MR(0x00u), (20u << 16) | 29u);
		ch_wr(cc.base, CCI_MR(0x04u), (21u << 16) | 21u);
		ch_wr(cc.base, CCI_MR(0x08u), (12u << 16) | 18u);
		ch_wr(cc.base, CCI_MR(0x0cu), 32u);
	} else {
		ch_wr(cc.base, CCI_MR(0x00u), (103u << 16) | 89u);
		ch_wr(cc.base, CCI_MR(0x04u), (105u << 16) | 118u);
		ch_wr(cc.base, CCI_MR(0x08u), (12u << 16) | 83u);
		ch_wr(cc.base, CCI_MR(0x0cu), 116u);
	}
	ch_wr(cc.base, CCI_MR(0x10u), (0u << 8) | (3u << 4) | 2u);
	return true;
}

/* read n (<= 3) bytes from a 16-bit register address: cam_cci_read()'s queue sequence */
static bool ch_cci_quiet;              /* reads not logged (the lens controller's status polls) */

static int
ch_cci_read_at(unsigned sid, uint32_t address, unsigned reg, unsigned n, uint8_t *out)
{
	uint32_t words[5] = {
		CMD_SET_PARAM | (sid << 4) | (3u << 16),
		CMD_LOCK,
		address,
		CMD_READ | (n << 4),
		CMD_UNLOCK,
	};
	ch_wr(cc.base, CCI_IRQ_CLEAR_0, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_CLEAR_1, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_GLOBAL_CLR, 1u);
	for (unsigned i = 0; i < 5; ++i) {
		ch_wr(cc.base, CCI_Q_LOAD_DATA + CCI_QOFF, words[i]);
	}
	uint32_t cnt = ch_rd(cc.base, CCI_Q_CUR_WORDS + CCI_QOFF);
	ch_wr(cc.base, CCI_Q_EXEC_WORDS + CCI_QOFF, cnt);
	ch_wr(cc.base, CCI_QUEUE_START, 1u << (cc.m * 2u + CCI_QUEUE));
	uint32_t st = 0;
	for (unsigned i = 0; i < 100000; ++i) {
		st = ch_rd(cc.base, CCI_IRQ_STATUS_0);
		if (st & (CCI_RD_DONE | CCI_ERR)) {
			break;
		}
		delay(1);
	}
	uint32_t level = ch_rd(cc.base, CCI_MR(0x1cu));
	bool bad = !(st & CCI_RD_DONE) || (st & CCI_ERR);
	if (!ch_cci_quiet || bad) {
		printf("SWEET CAMHW: CCI read sid %#x reg %#x: queue words %u, status0 %#x status1 %#x, fifo %u\n",
		    sid, reg, cnt, st, ch_rd(cc.base, CCI_IRQ_STATUS_1), level);
	}
	if (bad) {
		for (unsigned i = 0; i < level && i < 8; ++i) {
			(void)ch_rd(cc.base, CCI_MR(0x18u));
		}
		ch_wr(cc.base, CCI_RESET_CMD, CCI_MRESET);      /* CCI_M1_RESET_RMSK: clear master 1 */
		return (st & CCI_ERR) ? EIO : ETIMEDOUT;
	}
	/* the first byte of the FIFO is the slave id; the data follow, little-endian within each word */
	unsigned got = 0;
	bool first = true;
	for (unsigned w = 0; w < level && w < 8; ++w) {
		uint32_t v = ch_rd(cc.base, CCI_MR(0x18u));
		for (unsigned b = 0; b < 4 && got < n; ++b) {
			if (first) {
				first = false;
				continue;
			}
			out[got++] = (uint8_t)(v >> (8 * b));
		}
	}
	ch_wr(cc.base, CCI_IRQ_CLEAR_0, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_CLEAR_1, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_GLOBAL_CLR, 1u);
	return got == n ? 0 : EIO;
}

static int
ch_cci_read(unsigned sid, unsigned reg, unsigned n, uint8_t *out)
{
	return ch_cci_read_at(sid, CMD_WRITE_DISABLE_P | (2u << 4) | (((reg >> 8) & 0xffu) << 8) | ((reg & 0xffu) << 16), reg, n, out);
}

/* a byte from an 8-bit register address (the focus motors') */
static int
ch_cci_read8(unsigned sid, unsigned reg, uint8_t *out)
{
	return ch_cci_read_at(sid, CMD_WRITE_DISABLE_P | (1u << 4) | ((reg & 0xffu) << 8), reg, 1, out);
}

/* RCG: source select / half-divider as CFG_RCGR (src << 8 | hid), then UPDATE */
static bool
ch_rcg(uint32_t cmd_rcgr, uint32_t cfg, const char *name)
{
	ch_wr(ch.camcc, cmd_rcgr + 4u, cfg);
	ch_wr(ch.camcc, cmd_rcgr, ch_rd(ch.camcc, cmd_rcgr) | 1u);
	bool ok = ch_poll(ch.camcc, cmd_rcgr, 1u, false, 2000);
	printf("SWEET CAMHW: rcg %s cfg %#x -> %s (cmd %#x)\n", name, cfg, ok ? "ok" : "STUCK", ch_rd(ch.camcc, cmd_rcgr));
	return ok;
}

/* CAMCC PLL0 (trion): 1200 MHz from 19.2 MHz (L 62, alpha 0x8000), even /2 600, odd /3 400 (clk_trion_pll_configure
 * + clk_trion_pll_enable, cam_cc_pll0_config_sm8150_v2) */
static bool
ch_pll(uint32_t off, uint32_t l, uint32_t alpha, uint32_t user_ctl, const char *name)
{
	vm_offset_t b = ch.camcc + off;
	uint32_t mode = ch_rd(b, 0x0);
	if ((mode & (1u << 31)) && (mode & 1u)) {
		printf("SWEET CAMHW: %s already running (mode %#x L %#x)\n", name, mode, ch_rd(b, 0x4));
		return true;
	}
	ch_wr(b, 0x04, l);              /* L */
	ch_wr(b, 0x08, 0x44);           /* CAL_L */
	ch_wr(b, 0x40, alpha);          /* ALPHA */
	ch_wr(b, 0x18, 0x20485699);     /* CONFIG_CTL */
	ch_wr(b, 0x1c, 0x00002267);     /* CONFIG_CTL_U */
	ch_wr(b, 0x20, 0x00000024);     /* CONFIG_CTL_U1 */
	ch_wr(b, 0x0c, user_ctl);       /* USER_CTL: post dividers */
	ch_wr(b, 0x10, 0x00000805);     /* USER_CTL_U */
	ch_wr(b, 0x14, 0x000000d0);     /* USER_CTL_U1 */
	ch_wr(b, 0x2c, 0x00000020);     /* TEST_CTL_U1 */
	ch_wr(b, 0x0, (ch_rd(b, 0x0) | (1u << 23)) & ~1u);   /* HW_UPDATE_LOGIC_BYPASS, outputs off */
	ch_wr(b, 0x38, 0);              /* OPMODE standby */
	ch_wr(b, 0x0, ch_rd(b, 0x0) | (1u << 2));             /* RESET_N */
	ch_wr(b, 0x38, 1);              /* OPMODE run */
	if (!ch_poll(b, 0x0, 1u << 31, true, 2000)) {
		printf("SWEET CAMHW: %s did not lock (mode %#x status %#x)\n", name, ch_rd(b, 0x0), ch_rd(b, 0x30));
		return false;
	}
	ch_wr(b, 0x0c, ch_rd(b, 0x0c) | 7u);                  /* main, even, odd outputs */
	ch_wr(b, 0x0, ch_rd(b, 0x0) | 1u);                    /* OUTCTRL */
	printf("SWEET CAMHW: %s locked (mode %#x)\n", name, ch_rd(b, 0x0));
	return true;
}

static bool
ch_pll0(void)
{
	return ch_pll(CC_PLL0, 0x3e, 0x8000, 0x3100, "PLL0");    /* 1200 MHz: even 600, odd 400 */
}

static bool
ch_gdsc(uint32_t off, const char *name)
{
	uint32_t g = ch_rd(ch.camcc, off);
	ch_wr(ch.camcc, off, g & ~1u);
	bool ok = ch_poll(ch.camcc, off, 1u << 31, true, 5000);
	printf("SWEET CAMHW: GDSC %s %#x -> %#x %s\n", name, g, ch_rd(ch.camcc, off), ok ? "on" : "NOT ON");
	return ok;
}

/* CSIPHY 1 for C-PHY, 3 trios (cam_csiphy_reset + cam_csiphy_config_dev + cam_csiphy_cphy_irq_config, v1.1) */
static void
ch_csiphy_on(void)
{
	static const uint8_t irq[11] = { 0xff, 0xff, 0xfb, 0xff, 0x7f, 0xff, 0xff, 0xef, 0xff, 0xff, 0xff };
	vm_offset_t p = ch.csiphy;

	/* reset */
	ch_wr(p, 0x814, 0);
	ch_wr(p, 0x818, 0);
	ch_wr(p, 0x81c, 0);
	ch_wr(p, 0x800, 1);
	ch_wait(1);
	ch_wr(p, 0x800, 0);
	/* common */
	ch_wr(p, 0x814, CPHY_LANE_ENABLE);
	ch_wr(p, 0x818, 1);
	ch_wr(p, 0x81c, 2);
	ch_wr(p, 0x800, 1);
	ch_wait(1);
	ch_wr(p, 0x800, 0);
	for (unsigned l = 0; l < 3; ++l) {
		for (unsigned i = 0; i < 43; ++i) {
			uint32_t v = cphy_lane[l][i].val;
			if (cphy_lane[l][i].kind == P_SETTLE_LO) {
				v = CPHY_SETTLE & 0xffu;
			} else if (cphy_lane[l][i].kind == P_SETTLE_HI) {
				v = (CPHY_SETTLE >> 8) & 0xffu;
			}
			ch_wr(p, cphy_lane[l][i].reg, v);
		}
	}
	for (unsigned i = 0; i < 11; ++i) {
		ch_wr(p, 0x82cu + 4u * i, irq[i]);
	}
	printf("SWEET CAMHW: CSIPHY 1 set for C-PHY x3 (settle %#x); status0 %#x\n", CPHY_SETTLE, ch_rd(p, 0x8b0));
}

/* a CSIPHY for D-PHY, 4 data lanes + clock (all but the main camera; the values are the front's, CSIPHY 2): cam_csiphy_1_1_hwreg.h csiphy_2ph_v1_1_reg (DNP entries
 * left out), common lane enable 0xd5, settle 0x0e there -- exactly the writes in Android's trace-front-phy.txt */
static void
ch_csiphy_dphy_on(void)
{
	static const uint16_t lanes[5] = { 0x000, 0x700, 0x200, 0x400, 0x600 };
	static const uint16_t irq[11] = { 0xff, 0xff, 0xfb, 0xff, 0x7f, 0xff, 0xff, 0xef, 0xff, 0xff, 0xff };
	vm_offset_t p = ch.csiphy;
	ch_wr(p, 0x814, 0);
	ch_wr(p, 0x818, 0);
	ch_wr(p, 0x81c, 0);
	ch_wr(p, 0x800, 1);
	ch_wait(1);
	ch_wr(p, 0x800, 0);
	ch_wr(p, 0x814, 0xd5);
	ch_wr(p, 0x818, 1);
	ch_wr(p, 0x81c, 2);
	ch_wr(p, 0x800, 1);
	ch_wait(1);
	ch_wr(p, 0x800, 0);
	for (unsigned l = 0; l < 5; ++l) {
		uint32_t b = lanes[l];
		bool clk = b == 0x700;
		ch_wr(p, b + 0x04, 0x0c);
		ch_wr(p, b + 0x2c, 0x01);
		ch_wr(p, b + 0x34, 0x0f);
		ch_wr(p, b + 0x1c, 0x0a);
		ch_wr(p, b + 0x14, 0x60);
		if (clk) {
			ch_wr(p, b + 0x28, 0x04);
		}
		ch_wr(p, b + 0x3c, 0xb8);
		ch_wr(p, b + 0x00, clk ? 0x80 : 0x90);
		ch_wr(p, b + 0x08, ch_rx[ch_cam].settle);
		if (clk) {
			ch_wr(p, b + 0x0c, 0xa5);
		}
		ch_wr(p, b + 0x10, 0x52);
		ch_wr(p, b + 0x38, clk ? 0x1f : 0xfe);
		ch_wr(p, b + 0x60, 0x00);
		ch_wr(p, b + 0x64, 0x7f);
	}
	for (unsigned i = 0; i < 11; ++i) {
		ch_wr(p, 0x82cu + 4u * i, irq[i]);
	}
	printf("SWEET CAMHW: CSIPHY %u set for D-PHY x4 (settle %#x); status0 %#x\n", ch_rx[ch_cam].phy, ch_rx[ch_cam].settle, ch_rd(p, 0x8b0));
}

/* CSID 1: global reset, then CSI-2 RX for C-PHY 3 lanes from PHY 1, packet capture on, all RX interrupts unmasked */
static bool
ch_csid_on(void)
{
	vm_offset_t c = ch.csid;
	printf("SWEET CAMHW: CSID 1 hw version %#x\n", ch_rd(c, CSID_HW_VERSION));
	ch_wr(c, CSID_RX_IRQ_MASK, 0);
	ch_wr(c, CSID_TOP_IRQ_CLR, 1);
	ch_wr(c, CSID_RX_IRQ_CLR, 0xfffffffu);
	ch_wr(c, CSID_IRQ_CMD, 1);
	ch_wr(c, CSID_RX_CFG1, 0x80);
	ch_wr(c, CSID_RST_STROBES, 0x1e);
	if (!ch_poll(c, CSID_TOP_IRQ_ST, 1u, true, 100000)) {
		printf("SWEET CAMHW: CSID reset not done (top %#x)\n", ch_rd(c, CSID_TOP_IRQ_ST));
		return false;
	}
	ch_wr(c, CSID_TOP_IRQ_CLR, 1);
	ch_wr(c, CSID_IRQ_CMD, 1);
	ch_wr(c, CSID_RST_STROBES, 1);          /* register reset */
	(void)ch_poll(c, CSID_TOP_IRQ_ST, 1u, true, 100000);
	ch_wr(c, CSID_TOP_IRQ_CLR, 1);
	ch_wr(c, CSID_IRQ_CMD, 1);
	/* rear: 3 lanes, lane cfg 0x210, C-PHY, PHY 1; the others: 4 lanes, lane cfg 0x3210, D-PHY, PHY << 20 */
	ch_wr(c, CSID_RX_CFG0, ch_rx[ch_cam].csid_cfg);
	ch_wr(c, CSID_RX_CFG1, (1u << 6) | 1u); /* MISR, ECC correction */
	/* capture: long packets of DT 0x2b VC 0, short packets, C-PHY headers of DT 0x2b */
	ch_wr(c, CSID_RX_CAPTURE, 1u | (1u << 1) | (1u << 2) | (0x2bu << 4) | (0x2bu << 20));
	ch_wr(c, CSID_RX_IRQ_MASK, 0xfffffffu);
	ch_wr(c, CSID_RX_IRQ_CLR, 0xfffffffu);
	ch_wr(c, CSID_IRQ_CMD, 1);
	return true;
}

/* one batch on master 1 queue 0: SET_PARAM, LOCK, the words, UNLOCK, REPORT; waits for the REPORT */
static int
ch_cci_run(unsigned sid, const uint32_t *words, unsigned n)
{
	const uint32_t qoff = cc.m * 0x200u;       /* queue 0 */
	ch_wr(cc.base, CCI_IRQ_CLEAR_0, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_CLEAR_1, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_GLOBAL_CLR, 1u);
	ch_wr(cc.base, CCI_Q_LOAD_DATA + qoff, CMD_SET_PARAM | (sid << 4) | (3u << 16));
	ch_wr(cc.base, CCI_Q_LOAD_DATA + qoff, CMD_LOCK);
	for (unsigned i = 0; i < n; ++i) {
		ch_wr(cc.base, CCI_Q_LOAD_DATA + qoff, words[i]);
	}
	ch_wr(cc.base, CCI_Q_LOAD_DATA + qoff, CMD_UNLOCK);
	ch_wr(cc.base, CCI_Q_LOAD_DATA + qoff, 8u | (1u << 8));     /* REPORT */
	ch_wr(cc.base, CCI_Q_EXEC_WORDS + qoff, ch_rd(cc.base, CCI_Q_CUR_WORDS + qoff));
	ch_wr(cc.base, CCI_QUEUE_START, 1u << (cc.m * 2u));
	uint32_t st = 0;
	unsigned t;
	for (t = 0; t < 200000; ++t) {
		st = ch_rd(cc.base, CCI_IRQ_STATUS_0);
		if (st & (CCI_Q0_REPORT | CCI_ERR)) {       /* M1 Q0 REPORT, or an error */
			break;
		}
		delay(1);
	}
	if (!(st & CCI_Q0_REPORT) || (st & CCI_ERR)) {
		printf("SWEET CAMHW: CCI batch to sid %#x (%u words, first %#x) failed: status0 %#x after %u us\n",
		    sid, n, n ? words[0] : 0, st, t);
		ch_wr(cc.base, CCI_RESET_CMD, CCI_MRESET);
		return EIO;
	}
	ch_wr(cc.base, CCI_IRQ_CLEAR_0, 0xffffffffu);
	ch_wr(cc.base, CCI_IRQ_GLOBAL_CLR, 1u);
	return 0;
}

/* sensor writes (16-bit address, 8-bit data), 16 to a batch */
static int
ch_cci_write(unsigned sid, const uint16_t (*regs)[2], unsigned n)
{
	uint32_t w[16];
	unsigned done = 0;
	while (done < n) {
		unsigned k = n - done < 16 ? n - done : 16;
		for (unsigned i = 0; i < k; ++i) {
			uint32_t reg = regs[done + i][0], val = regs[done + i][1];
			w[i] = 9u | (3u << 4) | (((reg >> 8) & 0xffu) << 8) | ((reg & 0xffu) << 16) | ((val & 0xffu) << 24);
		}
		int e = ch_cci_run(sid, w, k);
		if (e) {
			printf("SWEET CAMHW: CCI write batch at %u (reg %#x) failed\n", done, regs[done][0]);
			return e;
		}
		done += k;
	}
	return 0;
}

/* sensor writes of one or two bytes (16-bit address): {register, value, bytes | milliseconds to wait after << 8} */
static int
ch_cci_write16(unsigned sid, const uint16_t (*regs)[3], unsigned n)
{
	uint32_t w[16];
	unsigned k = 0;
	for (unsigned i = 0; i < n; ++i) {
		uint32_t reg = regs[i][0], val = regs[i][1], two = (regs[i][2] & 0xffu) == 2u;
		/* the command's byte, then the register's two and the value's, the high ones first */
		w[k++] = 9u | ((two ? 4u : 3u) << 4) | ((reg >> 8) << 8) | ((reg & 0xffu) << 16) |
		    ((two ? val >> 8 : val & 0xffu) << 24);
		if (two) {
			w[k++] = val & 0xffu;
		}
		if (k > 14 || i + 1 == n || regs[i][2] >> 8) {
			int e = ch_cci_run(sid, w, k);
			if (e) {
				printf("SWEET CAMHW: CCI write at %u (reg %#x) failed\n", i, reg);
				return e;
			}
			k = 0;
			if (regs[i][2] >> 8) {
				ch_wait(regs[i][2] >> 8);
			}
		}
	}
	return 0;
}

/* one I2C write of n bytes (the device's address bytes first) as one transaction: WRITE commands of 11 bytes that
 * leave the bus held (length 0xf, Android's sequential write: cam_cci_data_queue), the last one with the stop */
static int
ch_cci_burst(unsigned sid, const uint8_t *b, unsigned n)
{
	uint32_t w[100];
	unsigned nw = 0;
	if (n == 0 || n > 11u * 30u) {
		return EINVAL;
	}
	while (n > 0) {
		unsigned k = n > 11u ? 11u : n;
		uint8_t c[12];
		c[0] = (uint8_t)(9u | ((n > 11u ? 0xfu : k) << 4));
		memcpy(c + 1, b, k);
		for (unsigned i = 0; i < k + 1u; i += 4) {
			uint32_t v = 0;
			for (unsigned j = 0; j < 4 && i + j < k + 1u; ++j) {
				v |= (uint32_t)c[i + j] << (8 * j);
			}
			w[nw++] = v;
		}
		b += k;
		n -= k;
	}
	return ch_cci_run(sid, w, nw);
}

static void
ch_csid_report(const char *when)
{
	vm_offset_t c = ch.csid;
	uint32_t st = ch_rd(c, CSID_RX_IRQ_ST);
	printf("SWEET CAMHW: CSID %s: rx irq %#x, packets %u, ecc %#x, crc %u; long pkt %#x/%#x, cphy hdr %#x; "
	    "CSIPHY status0 %#x\n", when, st, ch_rd(c, CSID_RX_PKTS), ch_rd(c, CSID_RX_ECC), ch_rd(c, CSID_RX_CRC),
	    ch_rd(c, CSID_RX_LONG0), ch_rd(c, CSID_RX_LONG1), ch_rd(c, CSID_RX_CPHY_HDR), ch_rd(ch.csiphy, 0x8b0));
	ch_wr(c, CSID_RX_IRQ_CLR, st);
	ch_wr(c, CSID_IRQ_CMD, 1);
}

/* ---------------------------------------------------------------- step 2b + 3: one frame into memory */

static uint64_t
ch_pa(vm_offset_t va)
{
	ppnum_t pn = pmap_find_phys(kernel_pmap, (addr64_t)va);
	return pn ? ptoa_64(pn) + (va & PAGE_MASK) : 0;
}

static bool
ch_sid_match(uint32_t smr, uint32_t sid, uint32_t mask)
{
	uint32_t id = smr & 0x7fffu, m = (smr >> 16) & 0x7fffu;
	return ((id ^ sid) & ~(m | mask) & 0x7fffu) == 0;
}

static struct {
	uint32_t psize, npage;
	int smr, cb;
} chs = { 0, 0, -1, -1 };

static vm_offset_t
ch_cbp(int cb)
{
	return ch.smmu + (vm_offset_t)chs.npage * chs.psize + (vm_offset_t)cb * chs.psize;
}

/* the frame buffer and the stage-1 tables: IOVA FRAME_IOVA..+FRAME_ALLOC -> the buffer's pages, 4K granule,
 * 32-bit input (walk starts at level 1), L1[0] -> L2, L2[128..] -> FRAME_L3 L3 tables a buffer */
static bool
ch_dma_alloc(void)
{
	if (ch.buf[0] && ch.tables) {
		return true;
	}
	for (unsigned b = 0; b < NBUF; ++b) {
		if (kmem_alloc(kernel_map, &ch.buf[b], FRAME_ALLOC, KMA_DATA | KMA_ZERO | KMA_PERMANENT,
		    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
			ch.buf[b] = 0;
			printf("SWEET CAMHW: no memory for frame buffer %u\n", b);
			return false;
		}
	}
	if (!ch.pd && kmem_alloc(kernel_map, &ch.pd, NBUF * PD_ALLOC, KMA_DATA | KMA_ZERO | KMA_PERMANENT, VM_KERN_MEMORY_IOKIT) !=
	    KERN_SUCCESS) {
		ch.pd = 0;
		printf("SWEET CAMHW: no memory for the focus pixels: none taken\n");
	}
	ch.frame = ch.buf[0];
	if (kmem_alloc(kernel_map, &ch.tables, round_page(TABLE_PAGES * 4096u), KMA_DATA | KMA_ZERO | KMA_PERMANENT,
	    VM_KERN_MEMORY_IOKIT) != KERN_SUCCESS) {
		ch.tables = 0;
		printf("SWEET CAMHW: no memory for the page tables\n");
		return false;
	}
	uint64_t *l1 = (uint64_t *)ch.tables, *l2 = (uint64_t *)(ch.tables + 4096u);
	l1[(FRAME_IOVA >> 30) & 3u] = ch_pa(ch.tables + 4096u) | 3u;
	for (unsigned t = 0; t < NBUF * (FRAME_L3 + (ch.pd ? 1u : 0u)); ++t) {
		const bool pd = t >= NBUF * FRAME_L3;
		vm_offset_t l3va = ch.tables + (2u + t) * 4096u;
		vm_offset_t buf = pd ? ch.pd + (vm_offset_t)(t - NBUF * FRAME_L3) * PD_ALLOC :
		    ch.buf[t / FRAME_L3] + (vm_offset_t)(t % FRAME_L3) * PD_ALLOC;      /* (2 MB a table, either) */
		uint64_t *l3 = (uint64_t *)l3va;
		l2[((FRAME_IOVA >> 21) & 511u) + t] = ch_pa(l3va) | 3u;
		for (unsigned i = 0; i < 512; ++i) {
			uint64_t pa = ch_pa(buf + (vm_offset_t)i * 4096u);
			if (!pa) {
				printf("SWEET CAMHW: buffer %u page %u has no physical address\n", t / FRAME_L3, (t % FRAME_L3) * 512u + i);
				return false;
			}
			/* page, AttrIndx 0 (MAIR 0x44, normal non-cacheable), AP RW, outer shareable, AF */
			l3[i] = pa | 0x643u;
		}
	}
	ch.tables_pa = ch_pa(ch.tables);
	flush_dcache64((addr64_t)ch.tables, TABLE_PAGES * 4096u, FALSE);
	printf("SWEET CAMHW: %u frame buffers of %u MB (IOVA %#x + n * %#x), tables pa %#llx\n", NBUF, FRAME_ALLOC >> 20,
	    FRAME_IOVA, FRAME_ALLOC, (unsigned long long)ch.tables_pa);
	return true;
}

/* the IFE streams on the apps SMMU: a free SMR + context bank with stage-1 translation through our tables
 * (MMIO single base-register, see ch_rd; free slot choice as userland/wland/radio.c smmu_wlan_identity) */
static bool
ch_smmu_setup(void)
{
	vm_offset_t s = ch.smmu;
	uint32_t id0 = ch_rd(s, 0x20), id1 = ch_rd(s, 0x24);
	uint32_t nsmr = id0 & 0xffu, ncb = id1 & 0xffu;
	chs.psize = (id1 >> 31) ? 0x10000u : 0x1000u;
	chs.npage = 1u << (((id1 >> 28) & 7u) + 1u);
	uint64_t used[4] = { 0, 0, 0, 0 };
	int slot = -1, cb = -1;

	for (uint32_t i = 0; i < nsmr && i < 128; ++i) {
		uint32_t smr = ch_rd(s, 0x800u + 4u * i), s2cr = ch_rd(s, 0xc00u + 4u * i);
		if (!(smr >> 31)) {
			if (slot < 0 && (int)i != chs.smr) {
				slot = (int)i;
			}
			continue;
		}
		if (((s2cr >> 16) & 3u) == 0) {
			used[(s2cr & 0xffu) / 64u] |= 1ull << ((s2cr & 0xffu) % 64u);
		}
		if (ch_sid_match(smr, IFE_SID, IFE_SID_MASK) && (int)i != chs.smr) {
			printf("SWEET CAMHW: smmu SMR%u %#x already matches the IFE (S2CR %#x): not touching it\n", i, smr, s2cr);
			return false;
		}
	}
	if (chs.smr >= 0 && chs.cb >= 0) {
		slot = chs.smr;         /* ours from an earlier run */
		cb = chs.cb;
	} else {
		for (uint32_t c = 0; c < ncb && c < 256; ++c) {
			if (!(used[c / 64u] & (1ull << (c % 64u))) && !(ch_rd(ch_cbp((int)c), 0) & 1u) &&
			    ch_rd(s + chs.psize, 4u * c) == 0) {
				cb = (int)c;
				break;
			}
		}
	}
	if (slot < 0 || cb < 0 || (uint64_t)(chs.npage + (uint32_t)cb + 1u) * chs.psize > CH_SMMU_SIZE) {
		printf("SWEET CAMHW: smmu: no free SMR/bank (SMR %d, bank %d; %u SMRs, %u banks)\n", slot, cb, nsmr, ncb);
		return false;
	}
	vm_offset_t gr1 = s + chs.psize, cbp = ch_cbp(cb);
	ch_wr(cbp, 0x0, 0);                              /* SCTLR off while it changes */
	ch_wr(cbp, 0x58, 0xffffffffu);                   /* FSR */
	ch_wr(cbp, 0x20, (uint32_t)ch.tables_pa);        /* TTBR0, ASID 0 */
	ch_wr(cbp, 0x24, (uint32_t)(ch.tables_pa >> 32));
	ch_wr(cbp, 0x30, 0x00802020u);                   /* TCR: T0SZ 32, non-cacheable walks, SH0 outer, 4K, EPD1 */
	ch_wr(cbp, 0x10, 0x00038001u);                   /* TCR2: 36-bit PA, SEP upstream */
	ch_wr(cbp, 0x38, 0x00000044u);                   /* MAIR0: attr0 normal non-cacheable */
	ch_wr(cbp, 0x3c, 0);
	ch_wr(gr1, 0x800u + 4u * (uint32_t)cb, 1u);      /* CBA2R: AArch64 */
	ch_wr(gr1, 4u * (uint32_t)cb, 0x0001f000u);      /* CBAR: stage 1, stage 2 bypass */
	ch_wr(cbp, 0x618, 0);                            /* TLBIALL */
	ch_wr(cbp, 0x7f0, 0);                            /* TLBSYNC */
	(void)ch_poll(cbp, 0x7f4, 1u, false, 10000);
	ch_wr(cbp, 0x0, 0x27u);                          /* SCTLR: M, TRE, AFE, CFRE (faults terminate, no stall) */
	ch_wr(s, 0xc00u + 4u * (uint32_t)slot, (uint32_t)cb);   /* S2CR: translate through this bank */
	ch_wr(s, 0x800u + 4u * (uint32_t)slot, (1u << 31) | (IFE_SID_MASK << 16) | IFE_SID);
	ch_wr(s, 0x70, 0);                               /* sTLBGSYNC */
	(void)ch_poll(s, 0x74, 1u, false, 10000);
	uint32_t smr = ch_rd(s, 0x800u + 4u * (uint32_t)slot), s2cr = ch_rd(s, 0xc00u + 4u * (uint32_t)slot);
	bool ok = (smr >> 31) && ch_sid_match(smr, IFE_SID, IFE_SID_MASK) && ((s2cr >> 16) & 3u) == 0 &&
	    (s2cr & 0xffu) == (uint32_t)cb && (ch_rd(cbp, 0) & 1u) && ch_rd(cbp, 0x20) == (uint32_t)ch.tables_pa;
	printf("SWEET CAMHW: smmu (ID0 %#x ID1 %#x) IFE %#x/%#x -> CB%d via SMR%d: SMR %#x S2CR %#x SCTLR %#x TCR %#x "
	    "TTBR0 %#x%08x CBAR %#x -> %s\n", id0, id1, IFE_SID, IFE_SID_MASK, cb, slot, smr, s2cr, ch_rd(cbp, 0),
	    ch_rd(cbp, 0x30), ch_rd(cbp, 0x24), ch_rd(cbp, 0x20), ch_rd(gr1, 4u * (uint32_t)cb), ok ? "ok" : "NOT as written");
	if (ok) {
		chs.smr = slot;
		chs.cb = cb;
	}
	return ok;
}

static void
ch_smmu_report(const char *when)
{
	if (chs.cb < 0) {
		return;
	}
	vm_offset_t cbp = ch_cbp(chs.cb);
	uint32_t fsr = ch_rd(cbp, 0x58);
	printf("SWEET CAMHW: smmu %s: FSR %#x FAR %#x%08x FSYNR0 %#x CBFRSYNRA %#x\n", when, fsr, ch_rd(cbp, 0x64),
	    ch_rd(cbp, 0x60), ch_rd(cbp, 0x68), ch_rd(ch.smmu + chs.psize, 0x400u + 4u * (uint32_t)chs.cb));
	if (fsr) {
		ch_wr(cbp, 0x58, fsr);
	}
}

/* the focus pixels' way: after ch_capture_prepare(), before the sensor starts; the write master is enabled with the frames' (cs_start_at) */
static void
ch_pd_on(void)
{
	vm_offset_t c = ch.csid, f = ch.ife;
	const uint32_t cfg0 = (0x34u << 16) | (1u << 27) | (0xfu << 12) | (1u << 2) | 3u;

	ch_wr(f, WM1(WM0_BURST_LIMIT), 0xf);
	ch_wr(f, WM1(WM0_WIDTH), 0xff01u);
	ch_wr(f, WM1(WM0_HEIGHT), 0);
	ch_wr(f, WM1(WM0_PACKER), 0);
	ch_wr(f, WM1(WM0_STRIDE), 0xff01u);
	ch_wr(f, WM1(WM0_SUB_PERIOD), 0);
	ch_wr(f, WM1(WM0_SUB_PATTERN), 1);
	ch_wr(f, WM1(WM0_DROP_PERIOD), 0);
	ch_wr(f, WM1(WM0_DROP_PATTERN), 1);
	ch_wr(f, WM1(WM0_IMAGE_OFFSET), 0);
	ch_wr(f, WM1(WM0_IMAGE_ADDR), PD_IOVA);
	ch_wr(f, WM1(WM0_FRAME_INC), PD_PITCH * PD_LINES);
	ch_wr(f, WM1(WM0_CFG), 0);
	ch_wr(f, IFE_REG_UPDATE, 0x4);          /* RDI1 */
	ch_wr(c, CSID_RDI1(CSID_RDI0_CFG0), cfg0);
	ch_wr(c, CSID_RDI1(CSID_RDI0_CFG1), 2);
	ch_wr(c, CSID_RDI1(CSID_RDI0_DROP_PER), 1);
	ch_wr(c, CSID_RDI1(CSID_RDI0_DROP_PAT), 0);
	ch_wr(c, CSID_RDI1(CSID_RDI0_SUB_PER), 1);
	ch_wr(c, CSID_RDI1(CSID_RDI0_SUB_PAT), 0);
	ch_wr(c, CSID_RDI1(CSID_RDI0_PIX_PAT), 0);
	ch_wr(c, CSID_RDI1(CSID_RDI0_PIX_PER), 1);
	ch_wr(c, CSID_RDI1(CSID_RDI0_LINE_PAT), 0);
	ch_wr(c, CSID_RDI1(CSID_RDI0_LINE_PER), 1);
	ch_wr(c, CSID_RDI1(CSID_RDI0_CTRL), 0);
	ch_wr(c, CSID_RDI1(CSID_RDI0_CFG0), cfg0 | (1u << 31));
	ch_wr(c, CSID_RDI1(CSID_RDI0_CTRL), 1); /* resume at frame boundary */
}

/* IFE 1: reset (registers too), bus init as cam_vfe_bus_init_hw, write master 0 for RDI0 frame-based MIPI RAW
 * (cam_vfe_bus_start_wm / update_wm with CAM_FORMAT_MIPI_RAW_10), then RDI0 reg update to latch it */
static bool
ch_ife_on(void)
{
	vm_offset_t f = ch.ife;
	printf("SWEET CAMHW: IFE 1 hw version %#x, bus %#x\n", ch_rd(f, IFE_HW_VERSION), ch_rd(f, BUS_HW_VERSION));
	ch_wr(f, IFE_IRQ_CLR0, 0xffffffffu);
	ch_wr(f, IFE_IRQ_CLR1, 0xffffffffu);
	ch_wr(f, IFE_IRQ_GLOBAL_CLR, 1);
	ch_wr(f, IFE_IRQ_MASK0, 1u << 31);
	ch_wr(f, IFE_GLOBAL_RESET, 0x3f9fu);
	bool rst = ch_poll(f, IFE_IRQ_ST0, 1u << 31, true, 100000);
	printf("SWEET CAMHW: IFE reset %s (status0 %#x)\n", rst ? "done" : "NOT DONE", ch_rd(f, IFE_IRQ_ST0));
	ch_wr(f, IFE_IRQ_CLR0, 0xffffffffu);
	ch_wr(f, IFE_IRQ_CLR1, 0xffffffffu);
	ch_wr(f, IFE_IRQ_GLOBAL_CLR, 1);
	if (!rst) {
		return false;
	}
	/* top: RDI0 SOF, RDI0 reg update, bus; all of status1 (errors) */
	ch_wr(f, IFE_IRQ_MASK0, 0x08000000u | 0x20u | (1u << 9));
	ch_wr(f, IFE_IRQ_MASK1, 0xffffffffu);
	/* bus init */
	ch_wr(f, 0x226c, 0x82);                  /* debug_status_cfg */
	ch_wr(f, 0x2080, 0);                     /* addr_sync_frame_hdr */
	ch_wr(f, BUS_CGC_OVD, 0xfffffu);         /* no clock gating at the bus input */
	ch_wr(f, 0x211c, 0);                     /* test bus ctrl */
	ch_wr(f, 0x2084, (1u << 24) - 1u);       /* addr_sync_no_sync */
	ch_wr(f, BUS_IRQ_MASK0, 0xffffffffu);
	ch_wr(f, BUS_IRQ_MASK1, 0xffffffffu);
	ch_wr(f, BUS_IRQ_MASK2, 0xffffffffu);
	ch_wr(f, BUS_IRQ_CLR0, 0xffffffffu);
	ch_wr(f, BUS_IRQ_CLR1, 0xffffffffu);
	ch_wr(f, BUS_IRQ_CLR2, 0xffffffffu);
	ch_wr(f, BUS_IRQ_GLOBAL_CLR, 1);
	/* WM0 */
	ch_wr(f, WM0_BURST_LIMIT, 0xf);
	ch_wr(f, WM0_WIDTH, 0xff01u);
	ch_wr(f, WM0_HEIGHT, 0);
	ch_wr(f, WM0_PACKER, 0);
	ch_wr(f, WM0_STRIDE, 0xff01u);
	ch_wr(f, WM0_SUB_PERIOD, 0);
	ch_wr(f, WM0_SUB_PATTERN, 1);
	ch_wr(f, WM0_DROP_PERIOD, 0);
	ch_wr(f, WM0_DROP_PATTERN, 1);
	ch_wr(f, WM0_IMAGE_OFFSET, 0);
	ch_wr(f, WM0_IMAGE_ADDR, FRAME_IOVA);
	ch_wr(f, WM0_FRAME_INC, ch_rx[ch_cam].frame_inc);
	ch_wr(f, WM0_CFG, 0);                    /* enabled later, once the sensor has settled (ch_capture_wait) */
	ch_wr(f, IFE_REG_UPDATE, 0x2);           /* RDI0 */
	ch_wait(1);
	printf("SWEET CAMHW: IFE WM0 set: addr %#x cfg %#x width %#x stride %#x; top status0 %#x status1 %#x\n",
	    ch_rd(f, WM0_IMAGE_ADDR), ch_rd(f, WM0_CFG), ch_rd(f, WM0_WIDTH), ch_rd(f, WM0_STRIDE), ch_rd(f, IFE_IRQ_ST0),
	    ch_rd(f, IFE_IRQ_ST1));
	return true;
}

/* CSID 1 RDI0: VC 0, DT 0x2b (RAW10) passed through as received (decode format 0xf), no crop, no drop
 * (cam_ife_csid_init_config_rdi_path + cam_ife_csid_enable_rdi_path) */
static void
ch_csid_rdi_on(void)
{
	vm_offset_t c = ch.csid;
	uint32_t cfg0 = (0u << 22) | (0x2bu << 16) | (0u << 27) | (0xfu << 12) | (0u << 10) | (1u << 2) | 3u;
	ch_wr(c, CSID_RDI0_CFG0, cfg0);
	ch_wr(c, CSID_RDI0_CFG1, 2);             /* timestamp strobe POST_IRQ */
	ch_wr(c, CSID_RDI0_DROP_PER, 1);
	ch_wr(c, CSID_RDI0_DROP_PAT, 0);
	ch_wr(c, CSID_RDI0_SUB_PER, 1);
	ch_wr(c, CSID_RDI0_SUB_PAT, 0);
	ch_wr(c, CSID_RDI0_PIX_PAT, 0);
	ch_wr(c, CSID_RDI0_PIX_PER, 1);
	ch_wr(c, CSID_RDI0_LINE_PAT, 0);
	ch_wr(c, CSID_RDI0_LINE_PER, 1);
	ch_wr(c, CSID_RDI0_CTRL, 0);
	ch_wr(c, CSID_RDI0_CFG0, cfg0 | (1u << 31));
	ch_wr(c, CSID_RDI0_MEASURE_CFG0, ch_rd(c, CSID_RDI0_MEASURE_CFG0) | 0xcu);
	ch_wr(c, CSID_RDI0_IRQ_CLR, 0x7fffu);
	ch_wr(c, CSID_RDI0_IRQ_MASK, 0x7fffu);
	ch_wr(c, CSID_IRQ_CMD, 1);
	ch_wr(c, CSID_RDI0_CTRL, 1);             /* resume at frame boundary */
	printf("SWEET CAMHW: CSID RDI0 on: cfg0 %#x status %#x\n", ch_rd(c, CSID_RDI0_CFG0), ch_rd(c, CSID_RDI0_STATUS));
}

static void
ch_capture_report(const char *when)
{
	vm_offset_t f = ch.ife, c = ch.csid;
	printf("SWEET CAMHW: %s: CSID RDI0 irq %#x status %#x measure %#x bytes %u; IFE top %#x/%#x viol %#x; "
	    "bus %#x/%#x/%#x; WM0 status %#x/%#x\n", when, ch_rd(c, CSID_RDI0_IRQ_ST), ch_rd(c, CSID_RDI0_STATUS),
	    ch_rd(c, CSID_RDI0_MEASURE0), ch_rd(c, CSID_RDI0_BYTES_PING), ch_rd(f, IFE_IRQ_ST0), ch_rd(f, IFE_IRQ_ST1),
	    ch_rd(f, IFE_VIOLATION), ch_rd(f, BUS_IRQ_ST0), ch_rd(f, BUS_IRQ_ST1), ch_rd(f, BUS_IRQ_ST2),
	    ch_rd(f, WM0_STATUS0), ch_rd(f, WM0_STATUS1));
	ch_smmu_report(when);
}

/* what reached memory: 64-bit words changed from the fill, the last one changed, the first bytes, a rough level */
static void
ch_frame_report(void)
{
	flush_dcache64((addr64_t)ch.frame, FRAME_ALLOC, FALSE);
	const uint64_t *w = (const uint64_t *)ch.frame;
	unsigned changed = 0, last = 0, first = ~0u;
	for (unsigned i = 0; i < FRAME_ALLOC / 8u; ++i) {
		if (w[i] != 0x5a5a5a5a5a5a5a5aull) {
			changed++;
			last = i;
			if (first == ~0u) {
				first = i;
			}
		}
	}
	const uint8_t *b = (const uint8_t *)ch.frame;
	printf("SWEET CAMHW: frame memory: %u of %u words written (first %u, last at byte %u); bytes 0..15: "
	    "%02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x %02x\n", changed, FRAME_ALLOC / 8u,
	    first == ~0u ? 0 : first * 8u, changed ? last * 8u + 7u : 0, b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7],
	    b[8], b[9], b[10], b[11], b[12], b[13], b[14], b[15]);
	if (!changed) {
		ch.frame_len = 0;
		return;
	}
	/* RAW10 packs 4 pixels in 5 bytes, the first 4 the high 8 bits: average them on 8 rows spread down the frame */
	for (unsigned r = 0; r < 8; ++r) {
		unsigned row = 187u + r * 375u, sum = 0, n = 0;
		const uint8_t *p = b + (size_t)row * FRAME_PITCH;
		for (unsigned x = 0; x < 5000u; x += 5u) {
			sum += p[x] + p[x + 1] + p[x + 2] + p[x + 3];
			n += 4;
		}
		printf("SWEET CAMHW: row %u: mean %u/255\n", row, sum / n);
	}
	ch.frame_len = FRAME_BYTES;
}

/* step 2b + 3: after ch_csiphy_on/ch_csid_on, with the sensor not yet started */
static bool
ch_capture_prepare(void)
{
	if (!ch.ife || !ch.smmu) {
		printf("SWEET CAMHW: IFE/SMMU io map failed\n");
		return false;
	}
	/* IFE at 400 MHz from PLL4 even, CAMNOC AXI at 400 MHz from PLL0 main /3 */
	if (!ch_pll(CC_PLL4, 0x29, 0xaaaa, 0x100, "PLL4")) {
		return false;
	}
	if (!ch_rcg(CC_IFE1_RCG, (6u << 8) | 1u, "ife_1 400") || !ch_rcg(CC_CAMNOC_AXI_RCG, (1u << 8) | 5u, "camnoc_axi 400")) {
		return false;
	}
	if (!ch_dma_alloc()) {
		return false;
	}
	memset((void *)ch.frame, 0x5a, FRAME_ALLOC);
	flush_dcache64((addr64_t)ch.frame, FRAME_ALLOC, FALSE);
	ch.frame_len = 0;
	if (!ch_smmu_setup()) {
		return false;
	}
	ch_smmu_report("before");
	if (!ch_ife_on()) {
		return false;
	}
	ch_csid_rdi_on();
	return true;
}

/* with the sensor streaming: wait up to 2 s for WM0's buffer done (bus status1 bit 0) or a fault, then stop the WM */
static void
ch_capture_wait(void)
{
	vm_offset_t f = ch.ife;
	unsigned t;
	uint32_t st1 = 0;
	/* camhw6's frame was the first after stream on, and black (all at the black level 64): let the sensor run for
	 * 400 ms, log what it says it is doing, then enable WM0 (latched at the next RDI0 SOF by the reg update) */
	for (unsigned i = 0; i < 4; ++i) {
		ch_wait(100);
		uint8_t fc = 0, ex[2] = { 0, 0 }, ag[2] = { 0, 0 }, dg[2] = { 0, 0 };
		(void)ch_cci_read(IMX586_SID, 0x0005, 1, &fc);
		(void)ch_cci_read(IMX586_SID, 0x0202, 2, ex);
		(void)ch_cci_read(IMX586_SID, 0x0204, 2, ag);
		(void)ch_cci_read(IMX586_SID, 0x020e, 2, dg);
		printf("SWEET CAMHW: sensor at %u ms: frame count %u, integration %u lines, analog gain code %u, digital gain %#x\n",
		    (i + 1u) * 100u, fc, (ex[0] << 8) | ex[1], (ag[0] << 8) | ag[1], (dg[0] << 8) | dg[1]);
	}
	ch_csid_report("settled");
	ch_wr(f, BUS_IRQ_CLR0, 0xffffffffu);
	ch_wr(f, BUS_IRQ_CLR1, 0xffffffffu);
	ch_wr(f, BUS_IRQ_CLR2, 0xffffffffu);
	ch_wr(f, BUS_IRQ_GLOBAL_CLR, 1);
	ch_wr(f, WM0_IMAGE_ADDR, FRAME_IOVA);
	ch_wr(f, WM0_CFG, 3);                    /* enable, frame based */
	ch_wr(f, IFE_REG_UPDATE, 0x2);
	for (t = 0; t < 200; ++t) {
		ch_wait(10);
		st1 = ch_rd(f, BUS_IRQ_ST1);
		/* FSR bits 10:9 are FORMAT (2 = AArch64), not a fault */
		if ((st1 & 1u) || (chs.cb >= 0 && (ch_rd(ch_cbp(chs.cb), 0x58) & ~0x600u))) {
			break;
		}
		if (t == 9 || t == 49 || t == 99) {
			ch_csid_report("waiting");
			ch_capture_report("waiting");
		}
	}
	printf("SWEET CAMHW: %s after %u ms (bus status1 %#x)\n", (st1 & 1u) ? "WM0 BUFFER DONE" : "no buffer done",
	    (t + 1u) * 10u, st1);
	ch_capture_report("after");
	ch_wr(f, WM0_CFG, 0);                    /* stop writing */
	ch_wr(f, IFE_REG_UPDATE, 0x2);
	ch_wr(ch.csid, CSID_RDI0_CTRL, 2);       /* halt immediately */
	ch_wr(ch.csid, CSID_RDI0_CFG0, ch_rd(ch.csid, CSID_RDI0_CFG0) & ~(1u << 31));
}

/* step 2a: with the sensor up, the receive side on, the sensor started as Android starts it, counters read;
 * with capture (step 2b + 3), one frame through CSID RDI0 and IFE WM0 into memory behind the SMMU */
/* the receive side: camcc PLL0, ife_1 GDSC, the CSIPHY/CSID/IFE clocks, CSIPHY 1 and CSID 1 RX */
static bool
ch_rx_setup(void)
{
	bool ok = ch_pll0();
	ok = ok && ch_gdsc(CC_IFE1_GDSC, "ife_1");
	ok = ok && ch_rcg(CC_CPHY_RX_RCG, (3u << 8) | 1u, "cphy_rx 400");
	ok = ok && ch_rcg(ch_rx[ch_cam].timer_rcg, (2u << 8) | 3u, "csiNphytimer 300");
	ok = ok && ch_rcg(CC_IFE1_CSID_RCG, (3u << 8) | 1u, "ife_1_csid 400");
	ok = ok && ch_rcg(CC_IFE1_RCG, 0, "ife_1 xo");
	if (!ok) {
		return false;
	}
	ok = ch_branch(ch.camcc, ch_rx[ch_cam].phy_clk, "csiphyN");
	ok &= ch_branch(ch.camcc, ch_rx[ch_cam].timer, "csiNphytimer");
	ok &= ch_branch(ch.camcc, CC_IFE1_CSID, "ife_1_csid");
	ok &= ch_branch(ch.camcc, CC_IFE1_CPHY_RX, "ife_1_cphy_rx");
	ok &= ch_branch(ch.camcc, CC_IFE1, "ife_1");
	(void)ch_branch(ch.camcc, CC_IFE1_AXI, "ife_1_axi");
	if (!ok) {
		return false;
	}
	ch.csiphy = ch.csiphys[ch_rx[ch_cam].phy];
	if (ch_rx[ch_cam].settle) {
		ch_csiphy_dphy_on();
	} else {
		ch_csiphy_on();
	}
	if (!ch_csid_on()) {
		return false;
	}
	ch_csid_report("before");
	return true;
}

/* the sensor started with Android's own writes, stream on last */
static int
ch_sensor_start(void)
{
	if (ch_cam == CAM_ULTRA) {
		const unsigned n = (unsigned)(sizeof(imx481_start) / sizeof(imx481_start[0]));
		int e = ch_cci_write(IMX481_SID, imx481_start, IMX481_MODE_START);
		if (!e) {
			ch_wait(5);
			e = ch_cci_write(IMX481_SID, imx481_start + IMX481_MODE_START, n - IMX481_MODE_START);
		}
		printf("SWEET CAMHW: IMX481 start (%u writes) -> %d\n", n, e);
		return e;
	}
	if (ch_cam == CAM_TELE) {
		static const uint16_t on[1][2] = { { 0x0100, 0x01 } };
		const unsigned n = (unsigned)(sizeof(s5k3m5_start) / sizeof(s5k3m5_start[0]));
		int e = ch_cci_write16(S5K3M5_SID, s5k3m5_start, n);
		if (!e) {
			e = ch_cci_write(S5K3M5_SID, on, 1);
		}
		printf("SWEET CAMHW: S5K3M5 start (%u writes) -> %d\n", n, e);
		return e;
	}
	if (ch_cam == CAM_FRONT) {
		int e = ch_cci_write(IMX471_SID, imx471_start, IMX471_MODE_START);
		if (!e) {
			ch_wait(5);
			e = ch_cci_write(IMX471_SID, imx471_start + IMX471_MODE_START,
			    (unsigned)(sizeof(imx471_start) / sizeof(imx471_start[0])) - IMX471_MODE_START);
		}
		printf("SWEET CAMHW: IMX471 start (%u writes) -> %d\n", (unsigned)(sizeof(imx471_start) / sizeof(imx471_start[0])), e);
		return e;
	}
	int e = ch_cci_write(IMX586_SID, imx586_start, IMX586_MODE_START);
	if (!e) {
		ch_wait(5);
		e = ch_cci_write(IMX586_SID, imx586_start + IMX586_MODE_START,
		    (unsigned)(sizeof(imx586_start) / sizeof(imx586_start[0])) - IMX586_MODE_START);
	}
	printf("SWEET CAMHW: IMX586 start (%u writes) -> %d\n", (unsigned)(sizeof(imx586_start) / sizeof(imx586_start[0])), e);
	return e;
}

static int
ch_stream_test(bool capture)
{
	if (!ch_rx_setup()) {
		return EIO;
	}
	if (capture && !ch_capture_prepare()) {
		return EIO;
	}
	int e = ch_sensor_start();
	if (e) {
		return e;
	}
	if (capture) {
		ch_capture_wait();
	} else {
		for (unsigned i = 0; i < 5; ++i) {
			ch_wait(100);
			ch_csid_report("streaming");
		}
	}
	static const uint16_t stop[1][2] = { { 0x0100, 0x00 } };
	(void)ch_cci_write(IMX586_SID, stop, 1);
	ch_wait(50);
	ch_csid_report("stopped");
	if (capture) {
		ch_frame_report();
	}
	return 0;
}

static void
ch_sensor_off(void)
{
	ch_gpio(ch.east, PIN_RESET, 0, 0, true, false);
	ch_wait(1);
	ch_gpio(ch.north, PIN_MCLK, 1, 0, false, false);         /* MCLK pin back to a pulled-down input */
	ch_branch_off(ch.camcc, CC_MCLK1);
	(void)ch_pmic_gpio(false);
	ch_gpio(ch.east, PIN_VANA2, 0, 0, true, false);
	ch_gpio(ch.north, PIN_VANA, 0, 0, true, false);
	printf("SWEET CAMHW: sensor reset held, MCLK off, switches off (rails left voted)\n");
}

static bool
ch_map(void)
{
	if (!ch.gcc) {
		for (unsigned i = 1; i < 5; ++i) {
			ch.csiphys[ch_rx[i].phy] = ml_io_map(ch_rx[i].phy_pa, 0x1000);
		}
		ch.csiphy = ch.csiphys[1];
		ch.csid = ml_io_map(CH_CSID1_PA, 0x1000);
		ch.ife = ml_io_map(CH_IFE1_PA, 0x4000);
		ch.smmu = ml_io_map(CH_SMMU_PA, CH_SMMU_SIZE);
		ch.gcc = ml_io_map(CH_GCC_PA, 0x10000);
		ch.camcc = ml_io_map(CH_CAMCC_PA, 0x10000);
		ch.cci = ml_io_map(CH_CCI_PA, 0x1000);
		ch.cci1 = ml_io_map(CH_CCI1_PA, 0x1000);
		ch.north = ml_io_map(CH_NORTH_PA, TLMM_CFG(PIN_VAF_T + 1));
		ch.east = ml_io_map(CH_EAST_PA, TLMM_CFG(PIN_RESET + 1));
		vm_offset_t pin = ml_io_map(CH_SOUTH_PA + TLMM_CFG(PIN_VANA_T), 0x1000);
		ch.south = pin ? pin - TLMM_CFG(PIN_VANA_T) : 0;
	}
	if (!ch.gcc || !ch.camcc || !ch.cci || !ch.cci1 || !ch.north || !ch.east || !ch.csiphys[0] || !ch.csiphys[1] || !ch.csiphys[2] ||
	    !ch.csiphys[3] || !ch.south || !ch.csid) {
		printf("SWEET CAMHW: io map failed\n");
		return false;
	}
	return true;
}

/* power the sensor up as Android does and read its ID: the ID, or -errno (the sensor is left powered on success) */
static int
ch_power_up(void)
{
	if (!ch_map()) {
		return -ENOMEM;
	}
	cc.base = ch.cci;
	cc.m = 1;
	cc.fast = !(ch_slow & (1u << ch_cam));
	printf("SWEET CAMHW: TLMM before: 11 %#x/%#x 14 %#x 19 %#x 20 %#x 29 %#x/%#x 30 %#x/%#x; GDSC %#x\n",
	    ch_rd(ch.north, TLMM_CFG(PIN_VANA)), ch_rd(ch.north, TLMM_IO(PIN_VANA)), ch_rd(ch.north, TLMM_CFG(PIN_MCLK)),
	    ch_rd(ch.north, TLMM_CFG(PIN_SDA1)), ch_rd(ch.north, TLMM_CFG(PIN_SCL1)),
	    ch_rd(ch.east, TLMM_CFG(PIN_VANA2)), ch_rd(ch.east, TLMM_IO(PIN_VANA2)),
	    ch_rd(ch.east, TLMM_CFG(PIN_RESET)), ch_rd(ch.east, TLMM_IO(PIN_RESET)), ch_rd(ch.camcc, CC_TITAN_GDSC));

	/* reset low first, the CCI pins to the controller (pull-up, 2 mA) */
	ch_gpio(ch.east, PIN_RESET, 0, 0, true, false);
	ch_gpio(ch.north, PIN_SDA1, 3, 1, false, false);
	ch_gpio(ch.north, PIN_SCL1, 3, 1, false, false);

	if (!ch_clocks_on()) {
		return -EIO;
	}
	if (!ch_cci_init()) {
		return -EIO;
	}

	/* Android's order (seq types 1, 10, 2, 11, 3, 0, 8) */
	if (ch_bob(3300) != 0) {
		return -EIO;
	}
	ch_gpio(ch.north, PIN_VANA, 0, 0, true, true);
	ch_wait(2);
	ch_gpio(ch.east, PIN_VANA2, 0, 0, true, true);
	ch_wait(1);
	if (ch_ldo("ldof1", 1104) != 0) {
		ch_sensor_off();
		return -EIO;
	}
	ch_wait(2);
	(void)ch_pmic_gpio(true);
	ch_wait(1);
	if (ch_ldo("ldoc1", 1800) != 0) {
		ch_sensor_off();
		return -EIO;
	}
	ch_wait(5);
	(void)ch_rcg_xo(CC_MCLK1_RCG, "mclk1");
	(void)ch_branch(ch.camcc, CC_MCLK1, "mclk1");
	ch_gpio(ch.north, PIN_MCLK, 0, 1, false, false);          /* function cam_mclk, 2 mA, no bias */
	ch_wait(3);
	ch_gpio(ch.east, PIN_RESET, 0, 0, true, true);
	ch_wait(20);

	uint8_t id[2] = { 0, 0 };
	int e = ch_cci_read(IMX586_SID, IMX586_ID_REG, 2, id);
	unsigned v = ((unsigned)id[0] << 8) | id[1];
	if (e == 0) {
		printf("SWEET CAMHW: IMX586 chip ID %#06x %s\n", v, v == IMX586_ID ? "(right)" : "(NOT 0x0586)");
	} else {
		printf("SWEET CAMHW: IMX586 chip ID read failed (%d)\n", e);
	}
	return e == 0 ? (int)v : -e;
}

/* the front camera's power (Android's 5 steps: VANA = bob + PM8150L GPIO 12, VDIG = ldof3 1.056 V, VIO = ldoc1,
 * MCLK2, RESET) and its ID over CCI 1 master 0: the ID, or -errno (left powered on success). Not with the rear's. */
static int pop_out(unsigned sid, unsigned n, bool high, uint8_t pull, uint8_t strength);

static void
ch_front_off(void)
{
	ch_gpio(ch.north, PIN_RESET_F, 0, 0, true, false);
	ch_wait(1);
	ch_gpio(ch.north, PIN_MCLK_F, 1, 0, false, false);
	ch_branch_off(ch.camcc, CC_MCLK2);
	(void)pop_out(PG_SID_PM8150L, 12, false, 0x05, 0x01);   /* VANA switch off */
	const uint32_t off[1] = { 4 }, zero[1] = { 0 };
	(void)sweet_rpmh_write("ldof3", 1, off, zero);
	printf("SWEET CAMHW: front sensor reset held, MCLK2 off, VANA switch and VDIG off\n");
}

static int
ch_front_power_up(void)
{
	if (!ch_map()) {
		return -ENOMEM;
	}
	cc.base = ch.cci1;
	cc.m = 0;
	cc.fast = !(ch_slow & (1u << ch_cam));
	ch_gpio(ch.north, PIN_RESET_F, 0, 0, true, false);
	ch_gpio(ch.north, PIN_SDA_F, 3, 1, false, false);
	ch_gpio(ch.north, PIN_SCL_F, 3, 1, false, false);
	if (!ch_clocks_on()) {
		return -EIO;
	}
	(void)ch_rcg_xo(CC_CCI1_RCG, "cci_1");
	if (!ch_branch(ch.camcc, CC_CCI1, "cci_1") || !ch_cci_init()) {
		return -EIO;
	}
	if (ch_bob(3300) != 0 || sweet_spmi_init() != 0) {
		return -EIO;
	}
	int e = pop_out(PG_SID_PM8150L, 12, true, 0x05, 0x01);  /* VANA switch */
	printf("SWEET CAMHW: PM8150L GPIO12 (front VANA) high -> %d\n", e);
	ch_wait(2);
	if (ch_ldo("ldof3", 1056) != 0) {
		ch_front_off();
		return -EIO;
	}
	ch_wait(2);
	if (ch_ldo("ldoc1", 1800) != 0) {
		ch_front_off();
		return -EIO;
	}
	ch_wait(5);
	(void)ch_rcg_xo(CC_MCLK2_RCG, "mclk2");
	(void)ch_branch(ch.camcc, CC_MCLK2, "mclk2");
	ch_gpio(ch.north, PIN_MCLK_F, 0, 1, false, false);      /* cam_mclk */
	ch_wait(3);
	ch_gpio(ch.north, PIN_RESET_F, 0, 0, true, true);
	ch_wait(20);
	uint8_t id[2] = { 0, 0 };
	e = ch_cci_read(IMX471_SID, IMX586_ID_REG, 2, id);
	unsigned v = ((unsigned)id[0] << 8) | id[1];
	printf("SWEET CAMHW: IMX471 chip ID %#06x -> %d %s\n", v, e, e == 0 && v == IMX471_ID ? "(right)" : "(NOT 0x0471)");
	return e == 0 ? (int)v : -e;
}

#define LENS_FW_MAX     16384u

static struct {
	bool powered, ok;
	bool kept;                      /* left on with its program while another back sensor has the frames (cs_stop_for) */
	uint32_t focus;                 /* 0..1023 as last set */
	unsigned motor;                 /* the focus motor's bus address; 0: none has answered */
	bool ak, wide_ak;               /* it is an AK7374, not an LC898217XC; the main camera's was */
	unsigned fw_len;
	uint8_t fw[LENS_FW_MAX];
} cl;

/*
 * The ultra-wide (IMX481) and the telephoto (S5K3M5): Android's steps for both are VANA (bob behind a switch), VDIG 1.056 V (its own
 * rail), VIO, MCLK, RESET. The focus motor's switch (VAF) comes on with them. The ultra-wide's motor is an AK7374; the telephoto's an
 * LC898217XC or an AK7374 behind a second stabilizer, which gets its rails (the motor's too) but no program: its lens stays where its
 * springs hold it.
 */
static void
ch_aux_off(void)
{
	const uint32_t off[1] = { 4 }, zero[1] = { 0 };
	if (ch_cam == CAM_ULTRA) {
		ch_gpio(ch.east, PIN_RESET_U, 0, 0, true, false);
		ch_wait(1);
		ch_gpio(ch.north, PIN_MCLK_U, 1, 0, false, false);
		ch_branch_off(ch.camcc, CC_MCLK3);
		(void)pop_out(PG_SID_PM8150L, PMG_VAF_U, false, 0x05, 0x01);
		(void)pop_out(PG_SID_PM8150L, PMG_VANA_U, false, 0x05, 0x01);
		(void)sweet_rpmh_write("ldof4", 1, off, zero);
	} else {
		ch_gpio(ch.east, PIN_RESET_T, 0, 0, true, false);
		ch_wait(1);
		ch_gpio(ch.north, PIN_MCLK_T, 1, 0, false, false);
		ch_branch_off(ch.camcc, CC_MCLK0);
		ch_gpio(ch.north, PIN_VAF_T, 0, 0, true, false);
		ch_gpio(ch.south, PIN_VANA_T, 0, 0, true, false);
		(void)sweet_rpmh_write("ldof2", 1, off, zero);
		if (!cl.kept) {                 /* (the main camera's lens is on the same two) */
			(void)sweet_rpmh_write("ldof5", 1, off, zero);
			(void)sweet_rpmh_write("ldof6", 1, off, zero);
		}
	}
	cl.motor = 0;
	printf("SWEET CAMHW: %s sensor off\n", ch_cam == CAM_ULTRA ? "ultra-wide" : "telephoto");
}

/* ch_cam's sensor up, its ID read: 0 if it is the right one (left powered) */
static int
ch_aux_power_up(unsigned *id_read)
{
	const bool ultra = ch_cam == CAM_ULTRA;
	*id_read = 0;
	if (!ch_map()) {
		return ENOMEM;
	}
	cc.base = ultra ? ch.cci1 : ch.cci;
	cc.m = ultra ? 1 : 0;
	cc.fast = !(ch_slow & (1u << ch_cam));
	ch_gpio(ch.east, ultra ? PIN_RESET_U : PIN_RESET_T, 0, 0, true, false);
	ch_gpio(ch.north, ultra ? PIN_SDA_U : PIN_SDA_T, 3, 1, false, false);
	ch_gpio(ch.north, ultra ? PIN_SCL_U : PIN_SCL_T, 3, 1, false, false);
	if (!ch_clocks_on()) {
		return EIO;
	}
	if (ultra) {
		(void)ch_rcg_xo(CC_CCI1_RCG, "cci_1");
		if (!ch_branch(ch.camcc, CC_CCI1, "cci_1")) {
			return EIO;
		}
	}
	if (!ch_cci_init() || ch_bob(3300) != 0 || sweet_spmi_init() != 0) {
		return EIO;
	}
	if (ultra) {
		int a = pop_out(PG_SID_PM8150L, PMG_VANA_U, true, 0x05, 0x01), f = pop_out(PG_SID_PM8150L, PMG_VAF_U, true, 0x05, 0x01);
		if (a != 0 || f != 0) {
			printf("SWEET CAMHW: ultra-wide: its switches NOT set (PM8150L GPIO 2 -> %d, 4 -> %d)\n", a, f);
		}
		if (a != 0) {
			return EIO;
		}
	} else {
		ch_gpio(ch.south, PIN_VANA_T, 0, 0, true, true);
		(void)ch_ldo("ldof6", 2856);
		(void)ch_ldo("ldof5", 2800);
		ch_gpio(ch.north, PIN_VAF_T, 0, 0, true, true);
	}
	ch_wait(2);
	if (ch_ldo(ultra ? "ldof4" : "ldof2", 1056) != 0) {
		return EIO;
	}
	ch_wait(2);
	if (ch_ldo("ldoc1", 1800) != 0) {
		return EIO;
	}
	ch_wait(5);
	(void)ch_rcg_xo(ultra ? CC_MCLK3_RCG : CC_MCLK0_RCG, "mclk");
	(void)ch_branch(ch.camcc, ultra ? CC_MCLK3 : CC_MCLK0, "mclk");
	ch_gpio(ch.north, ultra ? PIN_MCLK_U : PIN_MCLK_T, 0, 1, false, false);        /* cam_mclk */
	ch_wait(3);
	ch_gpio(ch.east, ultra ? PIN_RESET_U : PIN_RESET_T, 0, 0, true, true);
	ch_wait(20);

	const unsigned sid = ultra ? IMX481_SID : S5K3M5_SID, want = ultra ? IMX481_ID : S5K3M5_ID;
	uint8_t id[2] = { 0, 0 };
	int e = ch_cci_read(sid, ultra ? IMX586_ID_REG : 0, 2, id);
	*id_read = ((unsigned)id[0] << 8) | id[1];
	printf("SWEET CAMHW: %s chip ID %#06x -> %d %s, at %u kHz\n", ultra ? "IMX481" : "S5K3M5", *id_read, e,
	    e == 0 && *id_read == want ? "(right)" : "(NOT the one)", cc.fast ? 400 : 100);
	return e ? e : *id_read == want ? 0 : ENODEV;
}

static void ch_lens_motor(void);

static int
ch_probe(int mode)
{
	if (mode == 5) {                /* the front sensor's ID only (it reads with the camera down) */
		ch_cam = CAM_FRONT;
		int v = ch_front_power_up();
		ch_front_off();
		ch_cam = CAM_WIDE;
		return v;
	}
	if (mode == 6 || mode == 7) {   /* the ultra-wide's, the telephoto's, and its focus motor */
		unsigned id = 0;
		ch_cam = mode == 6 ? CAM_ULTRA : CAM_TELE;
		int e = ch_aux_power_up(&id);
		if (e == 0) {
			ch_lens_motor();
		}
		if (ch.south) {
			ch_aux_off();
		}
		ch_cam = CAM_WIDE;
		return e == 0 || e == ENODEV ? (int)id : -e;
	}
	int v = ch_power_up();
	if (mode >= 2 && v == IMX586_ID) {
		int se = ch_stream_test(mode == 3);
		printf("SWEET CAMHW: stream test -> %d\n", se);
		if (se) {
			v = -se;
		}
	}
	ch_sensor_off();
	return v;
}

/* ---------------------------------------------------------------- the lens: LC898124EP3 (OIS + AF), step 4
 *
 * The main camera's lens is moved by its OIS controller, an ON Semi LC898124EP3 on the same CCI master as the
 * IMX586 (7-bit 0x3e; DT qcom,ois@02: vio pm8150l_l1, vdig pm8009_l6 2.856 V, vaf pm8009_l5 2.8 V; qcom,actuator@7:
 * VAF bob + TLMM 25 CAM_VAF_0). Its program is RAM, downloaded at every power-up as OnePlus's GPL cam_ois_core.c
 * does (DownloadToEP3; the program from tools/lc898124-fw.py, handed in by ISP.mediacapture as
 * HAKIOS_CAMERA_LENS_FIRMWARE); then the writes Android's trace shows (gyro/accel coefficients, 0x8970, 0xf111,
 * 0xf000, servo on 0xf010 = 3, OIS on 0xf012 = 1, still mode 0xf013 = 1). That is the stabilizer only.
 *
 * Focus is another chip's (2026-12-25; before, positions went to the stabilizer's CMD_AF_POSITION, which moves nothing here): the
 * sensor modules' actuator, by module maker (com.qti.sensormodule.*_imx586: actuatorName), on the same bus:
 *   LC898217XC (Semco), 7-bit 0x72: the position, 0..1023, as 16 bits (high byte first) to register 0x84. The 7 Pro's Android trace:
 *     84 is polled, then positions from 97 to 1000 while Camera focuses.
 *   AK7374 (O-Film; the ultra-wide's by either maker): register 2 = 0 makes it active, then the position, 9 bits at the top of the 16 of register 0.
 * Which one it is, is asked at every power-up. focus 0..1023 is the LC898217XC's scale; the AK7374 gets half of it.
 */
#define LENS_SID        0x3eu
/* the motors' bus addresses, by camera, from the modules' files (com.qti.sensormodule.*: actuatorDriver); 0: none of that make */
static const struct { unsigned lc, ak; } lens_sids[5] = {
	[CAM_WIDE]  = { 0x72, 0x2d },
	[CAM_ULTRA] = { 0, 0x0c },
	[CAM_TELE]  = { 0x74, 0x74 },   /* the same for either: the maker's, who made the main camera beside it (cl.wide_ak) */
};
#define PIN_VAF         25u             /* east tile */


static int
ch_lens_rd(uint32_t addr, uint32_t *v)
{
	uint8_t b[4] = { 0, 0, 0, 0 };
	ch_cci_quiet = true;
	int e = ch_cci_read(LENS_SID, addr, 4, b);
	ch_cci_quiet = false;
	*v = ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8) | b[3];
	return e;
}

static int
ch_lens_wr(uint32_t addr, uint32_t v)
{
	uint8_t b[6] = { (uint8_t)(addr >> 8), (uint8_t)addr, (uint8_t)(v >> 24), (uint8_t)(v >> 16), (uint8_t)(v >> 8),
		         (uint8_t)v };
	return ch_cci_burst(LENS_SID, b, 6);
}

/* CMD_READ_STATUS 0xf100: busy while READ_STATUS_INI (bit 24) */
static bool
ch_lens_idle(unsigned ms)
{
	uint32_t v = 0;
	for (unsigned i = 0; i <= ms; ++i) {
		if (ch_lens_rd(0xf100, &v) == 0 && !(v & 0x01000000u)) {
			return true;
		}
		ch_wait(1);
	}
	printf("SWEET CAMHW: lens: still busy after %u ms (status %#x)\n", ms, v);
	return false;
}

/* ch.lock held: the position, 0..1023 */
static int
ch_lens_focus(uint32_t focus)
{
	focus = focus > 1023u ? 1023u : focus;
	uint8_t b[3];
	if (cl.motor && !cl.ak) {
		b[0] = 0x84;
		b[1] = (uint8_t)(focus >> 8);
		b[2] = (uint8_t)focus;
	} else if (cl.motor) {
		uint32_t v = (focus >> 1) << 7;
		b[0] = 0;
		b[1] = (uint8_t)(v >> 8);
		b[2] = (uint8_t)v;
	} else {
		return ENODEV;
	}
	int e = ch_cci_burst(cl.motor, b, 3);
	if (e == 0) {
		cl.focus = focus;
	}
	return e;
}

/* ch.lock held, just powered: which focus motor answers, and the lens to where a search may begin */
static void
ch_lens_motor(void)
{
	static const uint8_t active[2] = { 0x02, 0x00 };
	uint8_t lc = 0, ak = 0;
	int el, ea = -1, e = -1;

	const unsigned lsid = lens_sids[ch_cam].lc, asid = lens_sids[ch_cam].ak;
	const bool only_ak = lsid == asid && cl.wide_ak;

	cl.motor = 0;
	cl.ak = false;
	ch_cci_quiet = true;
	el = lsid && !only_ak ? ch_cci_read8(lsid, 0x84, &lc) : -1;
	if (el != 0) {
		ch_wait(2);
		ea = asid && (lsid != asid || only_ak) ? ch_cci_read8(asid, 0x02, &ak) : -1;
		ch_wait(2);
	}
	ch_cci_quiet = false;
	if (el == 0) {
		cl.motor = lsid;
	} else if (ea == 0 && ch_cci_burst(asid, active, 2) == 0) {
		cl.motor = asid;
		cl.ak = true;
		ch_wait(5);
	}
	if (ch_cam == CAM_WIDE && cl.motor) {
		cl.wide_ak = cl.ak;
	}
	if (cl.motor) {
		e = ch_lens_focus(300);
	}
	printf("SWEET CAMHW: focus motor: %s (LC898217XC %#x -> %d reads %#x, AK7374 %#x -> %d reads %#x); to 300 -> %d\n",
	    !cl.motor ? "NONE answers" : cl.ak ? "AK7374" : "LC898217XC", lsid, el, lc, asid, ea, ak, e);
}

/* ch.lock held: power and check it answers (ROM code version, CMD_ROMVER 0xf00f) */
static void
ch_lens_power(bool on)
{
	if (on) {
		(void)ch_ldo("ldof6", 2856);    /* vdig */
		(void)ch_ldo("ldof5", 2800);    /* vaf */
		ch_gpio(ch.east, PIN_VAF, 0, 0, true, true);
		if (cl.kept) {
			/* 2026-12-26: on since the zoom went to another sensor: a value of its start still there, and the program is, too */
			uint32_t coef = 0;
			int ke = ch_lens_rd(0x86a8, &coef);
			cl.kept = false;
			cl.powered = cl.ok = ke == 0 && coef == 0x7fffffffu;
			printf("SWEET CAMHW: lens controller %s (%#x -> %d)\n", cl.ok ? "still running" : "lost its program: loaded again",
			    coef, ke);
			if (cl.ok) {
				ch_lens_motor();
				return;
			}
		}
		ch_wait(20);
		uint32_t rom = 0;
		int e = ch_lens_rd(0xf00f, &rom);
		cl.powered = e == 0;
		printf("SWEET CAMHW: lens controller (LC898124EP3, 0x3e): ROM version %#x -> %d%s\n", rom, e,
		    e ? " (NOT answering)" : "");
		ch_lens_motor();
	} else {
		if (cl.ok) {
			(void)ch_lens_wr(0xf012, 0);    /* OIS off */
			(void)ch_lens_wr(0xf010, 0);    /* servo off */
			ch_wait(5);
		}
		ch_gpio(ch.east, PIN_VAF, 0, 0, true, false);
		const uint32_t off[1] = { 4 }, zero[1] = { 0 };
		(void)sweet_rpmh_write("ldof5", 1, off, zero);
		(void)sweet_rpmh_write("ldof6", 1, off, zero);
		cl.powered = cl.ok = cl.kept = false;
		cl.motor = 0;
	}
}

/* ch.lock held: DownloadToEP3 + Android's start (cam_ois_fw_download and the trace) from cl.fw */
static int
ch_lens_start(void)
{
	const uint8_t *f = cl.fw;
	uint32_t hdr[4], v = 0;
	if (!cl.powered) {
		return ENODEV;
	}
	if (cl.fw_len < 24 || memcmp(f, "LC124FW1", 8) != 0) {
		printf("SWEET CAMHW: lens: not a program (tools/lc898124-fw.py makes it)\n");
		return EINVAL;
	}
	memcpy(hdr, f + 8, sizeof(hdr));
	uint32_t pm_words = hdr[0], dma = hdr[1], dmb = hdr[2], parity = hdr[3];
	uint32_t pm_bytes = pm_words * 5u, dma_bytes = dma * 6u / 4u, dmb_bytes = dmb * 6u / 4u;
	if (24u + pm_bytes + dma_bytes + dmb_bytes > cl.fw_len) {
		printf("SWEET CAMHW: lens: program short (%u bytes)\n", cl.fw_len);
		return EINVAL;
	}
	const uint8_t *pm = f + 24, *dm = pm + pm_bytes;
	uint64_t t0 = mach_absolute_time(), ns;

	/* 0. the boot program: ROM (0x0a) runs as it is, RAM (0x01) is reset first */
	int e = ch_lens_rd(0xf00f, &v);
	if (e || v == 0x20161121u) {
		printf("SWEET CAMHW: lens: ROM version %#x (%d): old or not answering\n", v, e);
		return EIO;
	}
	(void)ch_lens_wr(0xc000, 0x00e0500cu);           /* CMD_IO_ADR_ACCESS = ROMINFO */
	(void)ch_lens_rd(0xd000, &v);                    /* CMD_IO_DAT_ACCESS */
	if ((v & 0xffu) == 0x01) {
		static const uint8_t remap[10] = { 0xc0, 0x00, 0x00, 0xd0, 0x00, 0xac, 0x00, 0x00, 0x10, 0x00 };
		(void)ch_cci_burst(LENS_SID, remap, 10);    /* SYSDSP_REMAP = 0x1000: CORE_RST */
		ch_wait(6);
	} else if ((v & 0xffu) != 0x0a) {
		printf("SWEET CAMHW: lens: ROMINFO %#x: not runnable\n", v);
		return EIO;
	}
	/* 1. the program: PM address 0x00100000, then 0x40 + 12 words a write, then the checksum command */
	static const uint8_t pm_at[5] = { 0x30, 0x00, 0x10, 0x00, 0x00 };
	e = ch_cci_burst(LENS_SID, pm_at, 5);
	uint8_t b[61];
	for (uint32_t o = 0; e == 0 && o < pm_bytes; o += 60u) {
		uint32_t k = pm_bytes - o < 60u ? pm_bytes - o : 60u;
		b[0] = 0x40;
		memcpy(b + 1, pm + o, k);
		e = ch_cci_burst(LENS_SID, b, k + 1u);
	}
	if (e == 0) {
		uint8_t sum[4] = { 0xf0, 0x0a, (uint8_t)(pm_words >> 8), (uint8_t)pm_words };
		e = ch_cci_burst(LENS_SID, sum, 4);
	}
	/* 2. the tables: DMA then DMB, 60 bytes (10 records) a write, as they are */
	if (e == 0) {
		(void)ch_lens_wr(0x0100, 0);             /* DMA parity clear */
		(void)ch_lens_wr(0x0104, 0);             /* DMB parity clear */
	}
	for (uint32_t o = 0; e == 0 && o < dma_bytes + dmb_bytes; ) {
		uint32_t end = o < dma_bytes ? dma_bytes : dma_bytes + dmb_bytes;
		uint32_t k = end - o < 60u ? end - o : 60u;
		e = ch_cci_burst(LENS_SID, dm + o, k);
		o += k;
	}
	/* 3. verify */
	uint32_t vpm = 0, vdma = 0, vdmb = 0;
	if (e == 0) {
		(void)ch_lens_rd(0x0110, &vpm);
		(void)ch_lens_rd(0x0100, &vdma);
		(void)ch_lens_rd(0x0104, &vdmb);
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	printf("SWEET CAMHW: lens program: %u PM words, DM %u + %u bytes in %llu ms -> %d; sums PM %#x DMA %#x DMB %#x "
	    "(%#x, want %#x)\n", pm_words, dma_bytes, dmb_bytes, ns / 1000000ull, e, vpm, vdma, vdmb, vpm + vdma + vdmb, parity);
	if (e || vpm + vdma + vdmb != parity) {
		return EIO;
	}
	/* Android's after the download: SetGyroAccelCoef for SO2820 (as the trace writes it), 0xf000, 0x8970, 0xf111 */
	static const uint32_t coef[10][2] = {
		{ 0x86a4, 0 }, { 0x86a8, 0x7fffffff }, { 0x86ac, 0 }, { 0x86b0, 0x7fffffff }, { 0x86c8, 0x7fffffff },
		{ 0x86b4, 0 }, { 0x86b8, 0x7fffffff }, { 0x867c, 0 }, { 0x8680, 0x7fffffff }, { 0x8684, 0x7fffffff },
	};
	for (unsigned i = 0; i < 10; ++i) {
		(void)ch_lens_wr(coef[i][0], coef[i][1]);
	}
	(void)ch_lens_wr(0xf000, 0);
	(void)ch_lens_wr(0x8970, 1);
	(void)ch_lens_wr(0xf111, 1);
	/* then its OIS start (the trace): 0xf000, wait idle, servo on, OIS on, still mode */
	(void)ch_lens_wr(0xf000, 0);
	(void)ch_lens_idle(200);
	e = ch_lens_wr(0xf010, 3);
	(void)ch_lens_idle(100);
	(void)ch_lens_wr(0xf012, 1);
	(void)ch_lens_idle(100);
	(void)ch_lens_wr(0xf013, 1);
	(void)ch_lens_idle(100);
	cl.ok = e == 0;
	printf("SWEET CAMHW: lens: servo and OIS on -> %d\n", e);
	return cl.ok ? 0 : EIO;
}

/* ch.lock held: 16 looks over some 40 ms at the gyro (0x310, 0x314) and at where the lens is (hall, 0x268, 0x26c), least and most */
static void
ch_lens_report(const char *when)
{
	static const uint16_t at[4] = { 0x0310, 0x0314, 0x0268, 0x026c };
	int32_t lo[4] = { INT32_MAX, INT32_MAX, INT32_MAX, INT32_MAX }, hi[4] = { INT32_MIN, INT32_MIN, INT32_MIN, INT32_MIN };
	uint32_t v = 0, gyro = 0, gain[2] = { 0, 0 }, on = 0;
	unsigned bad = 0;
	for (unsigned n = 0; n < 16; ++n) {
		for (unsigned i = 0; i < 4; ++i) {
			if (ch_lens_rd(at[i], &v)) {
				bad++;
				continue;
			}
			int32_t w = (int32_t)v >> 16;
			lo[i] = w < lo[i] ? w : lo[i];
			hi[i] = w > hi[i] ? w : hi[i];
		}
		ch_wait(2);
	}
	(void)ch_lens_rd(0xf112, &gyro);
	(void)ch_lens_rd(0x82b8, &gain[0]);
	(void)ch_lens_rd(0x8318, &gain[1]);
	(void)ch_lens_rd(0xf012, &on);
	printf("SWEET CAMHW: stabilizer %s (0xf012 reads %u): gyro id %#x (Android's 0x6a), x %d..%d y %d..%d; lens x %d..%d y %d..%d; "
	    "gains %#x %#x; %u reads failed\n", when, on, gyro, lo[0], hi[0], lo[1], hi[1], lo[2], hi[2], lo[3], hi[3], gain[0], gain[1], bad);
}

/* ch.lock held */
static int
ch_lens_ois(bool on, bool report)
{
	if (!cl.ok) {
		return ENODEV;
	}
	int e = ch_lens_wr(0xf012, on ? 1u : 0u);
	(void)ch_lens_idle(50);
	if (report) {
		ch_lens_report(on ? "on" : "off");
	}
	return e;
}

/* ---------------------------------------------------------------- /dev/hakios-camera: the frames, for ISP.mediacapture
 *
 * As userland/camera/hakios.camera.h says (HakiOS's device, here the copy sweet_hakios_camera.h): the first open
 * powers the IMX586 up and starts it (Android's 4000x3000 mode, as in step 2b), the last close stops it and powers it
 * down. Frames go round NBUF buffers behind the SMMU: a thread polls the IFE every 3 ms (nothing takes the camera's
 * interrupts) -- at each RDI0 reg update done (the SOF that latched the address given) the next free buffer is given
 * to WM0 for the frame after; at each WM0 buffer done the oldest latched buffer is the newest frame. A read waits
 * (at most a second) for a frame newer than the last read and copies the header and the RAW10 lines (pitch 5008). A
 * write takes HAKIOS_CAMERA_EXPOSURE (lines, gain with 256 for 1x, frame lines), written to the sensor under group
 * hold; HAKIOS_CAMERA_SENSOR: 1 the wide, 2 the front, 3 the ultra-wide, 4 the telephoto (others ENODEV);
 * KEEP is taken and ignored.
 */
#define CS_BLACK       64u
#define CS_GAIN_UNITY  256u
#define CS_GAIN_MAX    (CS_GAIN_UNITY * 16u)  /* analog gain code 960 */
#define CS_MARGIN      48u

/* the cameras' modes: the frames as the WM writes them (lines padded to 16 bytes), the shortest frame (30 a
 * second), a line's time until measured (1/30 s over it), and Android's last exposure as the start */
static const struct cs_mode {
	uint32_t sensor, sid, width, height, pitch, fl_min, line_ns, lines, gain, fl;
	const char *name;
} cs_modes[5] = {
	[1] = { 1, IMX586_SID, 4000, 3000, 5008, 3695, 9021, 6672, CS_GAIN_MAX, 6720, "rear IMX586" },
	[2] = { 2, IMX471_SID, 2328, 1748, 2912, 2685, 12415, 4040, CS_GAIN_UNITY * 1024u / (1024u - 0x391u), 4058,
	        "front IMX471" },
	/* their files' 30 a second modes; no recording of Android's exposure: the usual start */
	[3] = { 3, IMX481_SID, 4656, 3496, 5824, 3566, 9304, 3518, CS_GAIN_UNITY * 2u, 3566, "ultra-wide IMX481" },
	[4] = { 4, S5K3M5_SID, 4208, 3120, 5264, 3303, 10060, 3255, CS_GAIN_UNITY * 2u, 3303, "telephoto S5K3M5" },
};
#define CS_FL_MIN      (cs.md->fl_min)
#define CS_FL_MAX      (cs.md->fl_min * 4u)

static struct {
	lck_mtx_t *mtx;
	bool on, stop, polling, fault;
	int queue[2];                   /* buffers latched by the WM (being written), oldest first */
	unsigned queued;
	int pending;                    /* given to the WM, waiting for the next SOF */
	int ready, reading;
	uint64_t seq, ready_seq, read_seq, ready_time, last_done;
	uint32_t lines, gain, frame_lines, line_ns, bayer, bayer_front, bayer_ultra, bayer_tele;
	unsigned frames, drops, opens;
	bool pd;                        /* the focus pixels come with the frames */
	unsigned pds;
	uint32_t want;                  /* the camera the next start is for (HAKIOS_CAMERA_SENSOR) */
	const struct cs_mode *md;       /* the one streaming */
} cs = { .bayer = 3, .bayer_front = 0, .bayer_ultra = 3, .bayer_tele = 2, .want = 1, .md = &cs_modes[1] };  /* rear BGGR: blue Gatorade came out orange with RGGB */

/* IMX586 analog gain: 1024 / (1024 - code), code 0..960 */
static uint32_t
cs_gain_code(uint32_t gain)
{
	if (gain <= CS_GAIN_UNITY) {
		return 0;
	}
	uint32_t code = 1024u - (1024u * CS_GAIN_UNITY + gain / 2u) / gain;
	return code > 960u ? 960u : code;
}

/* ch.lock held */
static int
cs_exposure(uint32_t lines, uint32_t gain, uint32_t fl)
{
	if (lines < 1) {
		lines = 1;
	}
	if (fl == 0) {
		fl = lines + CS_MARGIN > CS_FL_MIN ? lines + CS_MARGIN : CS_FL_MIN;
	}
	fl = fl < CS_FL_MIN ? CS_FL_MIN : fl > CS_FL_MAX ? CS_FL_MAX : fl;
	lines = lines > fl - CS_MARGIN ? fl - CS_MARGIN : lines;
	if (cs.md->sensor == CAM_TELE) {        /* 16-bit registers, the gain 32 for 1x */
		uint32_t code = gain / 8u < 32u ? 32u : gain / 8u > 512u ? 512u : gain / 8u;
		const uint16_t w[5][3] = {
			{ 0x0104, 1, 1 }, { 0x0340, (uint16_t)fl, 2 }, { 0x0202, (uint16_t)lines, 2 }, { 0x0204, (uint16_t)code, 2 },
			{ 0x0104, 0, 1 },
		};
		int e = ch_cci_write16(cs.md->sid, w, 5);
		if (e == 0) {
			lck_mtx_lock(cs.mtx);
			cs.lines = lines;
			cs.gain = code * 8u;
			cs.frame_lines = fl;
			lck_mtx_unlock(cs.mtx);
		}
		return e;
	}
	uint32_t code = cs_gain_code(gain);
	uint16_t w[8][2] = {
		{ 0x0104, 1 },
		{ 0x0340, (uint16_t)(fl >> 8) }, { 0x0341, (uint16_t)(fl & 0xffu) },
		{ 0x0202, (uint16_t)(lines >> 8) }, { 0x0203, (uint16_t)(lines & 0xffu) },
		{ 0x0204, (uint16_t)(code >> 8) }, { 0x0205, (uint16_t)(code & 0xffu) },
		{ 0x0104, 0 },
	};
	int e = ch_cci_write(cs.md->sid, w, 8);
	if (e == 0) {
		lck_mtx_lock(cs.mtx);
		cs.lines = lines;
		cs.gain = CS_GAIN_UNITY * 1024u / (1024u - code);
		cs.frame_lines = fl;
		lck_mtx_unlock(cs.mtx);
	}
	return e;
}

/* cs.mtx held */
static int
cs_free(void)
{
	for (int b = 0; b < (int)NBUF; ++b) {
		bool busy = b == cs.ready || b == cs.reading || b == cs.pending;
		for (unsigned q = 0; q < cs.queued; ++q) {
			busy |= b == cs.queue[q];
		}
		if (!busy) {
			return b;
		}
	}
	return -1;
}

/* cs.mtx held: the next free buffer to WM0, latched at the next SOF */
static void
cs_give(void)
{
	if (cs.pending >= 0) {
		return;
	}
	int b = cs_free();
	if (b >= 0) {
		ch_wr(ch.ife, WM0_IMAGE_ADDR, FRAME_IOVA + (uint32_t)b * FRAME_ALLOC);
		if (cs.pd) {
			ch_wr(ch.ife, WM1(WM0_IMAGE_ADDR), PD_IOVA + (uint32_t)b * PD_ALLOC);
		}
		ch_wr(ch.ife, IFE_REG_UPDATE, cs.pd ? 0x6 : 0x2);
		cs.pending = b;
	}
}

static void
cs_poll(void *arg, wait_result_t result)
{
	(void)arg;
	(void)result;
	vm_offset_t f = ch.ife;
	uint64_t log_at = mach_absolute_time(), ns;
	uint32_t errs1 = 0, errs2 = 0, bus0 = 0;
	unsigned regs = 0, dones = 0;
	while (!cs.stop) {
		ch_wait(3);
		uint32_t t0 = ch_rd(f, IFE_IRQ_ST0), t1 = ch_rd(f, IFE_IRQ_ST1);
		uint32_t b0 = ch_rd(f, BUS_IRQ_ST0), b1 = ch_rd(f, BUS_IRQ_ST1), b2 = ch_rd(f, BUS_IRQ_ST2);
		if (t0 | t1) {
			ch_wr(f, IFE_IRQ_CLR0, t0);
			ch_wr(f, IFE_IRQ_CLR1, t1);
			ch_wr(f, IFE_IRQ_GLOBAL_CLR, 1);
		}
		if (b0 | b1 | b2) {
			ch_wr(f, BUS_IRQ_CLR0, b0);
			ch_wr(f, BUS_IRQ_CLR1, b1);
			ch_wr(f, BUS_IRQ_CLR2, b2);
			ch_wr(f, BUS_IRQ_GLOBAL_CLR, 1);
		}
		errs1 |= t1;
		errs2 |= b2;
		bus0 |= b0;
		uint32_t fsr = chs.cb >= 0 ? ch_rd(ch_cbp(chs.cb), 0x58) & ~0x600u : 0;
		uint64_t now = mach_absolute_time();
		lck_mtx_lock(cs.mtx);
		cs.pds += (b1 >> 1) & 1u;
		if ((b1 & 1u) && cs.queued) {   /* WM0 buffer done: the oldest latched buffer is the newest frame */
			int b = cs.queue[0];
			cs.queue[0] = cs.queue[1];
			cs.queued--;
			if (cs.last_done) {
				absolutetime_to_nanoseconds(now - cs.last_done, &ns);
				uint64_t want = (uint64_t)cs.frame_lines * cs.line_ns;
				if (ns > want / 2u && ns < want * 3u / 2u) {
					uint32_t l = (uint32_t)(ns / cs.frame_lines);
					cs.line_ns = l < 5000u ? 5000u : l > 20000u ? 20000u : l;
				}
			}
			cs.last_done = now;
			cs.ready = b;
			cs.ready_seq = ++cs.seq;
			cs.ready_time = now;
			cs.frames++;
			dones++;
			wakeup(&cs.ready_seq);
		}
		if (t0 & 0x20u) {               /* RDI0 reg update done: the pending buffer is latched */
			regs++;
			if (cs.pending >= 0) {
				if (cs.queued == 2) {
					cs.queue[0] = cs.queue[1];
					cs.queued = 1;
					cs.drops++;
				}
				cs.queue[cs.queued++] = cs.pending;
				cs.pending = -1;
			}
		}
		cs_give();
		if (fsr && !cs.fault) {
			cs.fault = true;
			wakeup(&cs.ready_seq);
			printf("SWEET CAMHW: SMMU FAULT while streaming: FSR %#x FAR %#x%08x FSYNR0 %#x -- no more frames\n", fsr,
			    ch_rd(ch_cbp(chs.cb), 0x64), ch_rd(ch_cbp(chs.cb), 0x60), ch_rd(ch_cbp(chs.cb), 0x68));
		}
		lck_mtx_unlock(cs.mtx);
		absolutetime_to_nanoseconds(now - log_at, &ns);
		if (ns >= 10ull * NSEC_PER_SEC) {
			printf("SWEET CAMHW: streaming: %u frames (%u done, %u reg updates in 10 s), %u dropped; line %u ns, "
			    "frame %u lines, exposure %u lines, gain %u/256; focus pixels %u; IFE errors %#x, bus %#x/%#x\n", cs.frames, dones, regs,
			    cs.drops, cs.line_ns, cs.frame_lines, cs.lines, cs.gain, cs.pds, errs1, bus0, errs2);
			log_at = now;
			errs1 = errs2 = bus0 = 0;
			regs = dones = 0;
		}
	}
	lck_mtx_lock(cs.mtx);
	cs.polling = false;
	wakeup(&cs.polling);
	lck_mtx_unlock(cs.mtx);
}

/* ch.lock held: the main camera's lens off, left on for a camera that has not come back: its bus may be another's, no goodbye */
static void
cs_lens_let_go(void)
{
	if (cl.kept) {
		cl.ok = false;
		ch_lens_power(false);
	}
}

/*
 * ch.lock held. next: the camera whose frames come now, 0 none. From the main camera to the ultra-wide or the telephoto its lens
 * controller stays on: loading its program is 0.3 s of the 0.7 the way back takes (2026-12-26, the zoom goes to and fro).
 */
static void
cs_stop_for(uint32_t next)
{
	const bool keep = next == CAM_ULTRA || next == CAM_TELE;

	if (!cs.on) {
		if (!keep && next != CAM_WIDE) {
			cs_lens_let_go();
		}
		return;
	}
	lck_mtx_lock(cs.mtx);
	cs.on = false;
	cs.stop = true;
	wakeup(&cs.ready_seq);
	while (cs.polling) {
		struct timespec ts = { 0, 100 * 1000 * 1000 };
		(void)msleep(&cs.polling, cs.mtx, PRIBIO, "hakcam-stop", &ts);
	}
	lck_mtx_unlock(cs.mtx);
	static const uint16_t stop[1][2] = { { 0x0100, 0x00 } };
	(void)ch_cci_write(cs.md->sid, stop, 1);
	ch_wr(ch.ife, WM0_CFG, 0);
	if (cs.pd) {
		ch_wr(ch.ife, WM1(WM0_CFG), 0);
		ch_wr(ch.csid, CSID_RDI1(CSID_RDI0_CTRL), 2);
		ch_wr(ch.csid, CSID_RDI1(CSID_RDI0_CFG0), ch_rd(ch.csid, CSID_RDI1(CSID_RDI0_CFG0)) & ~(1u << 31));
	}
	ch_wr(ch.ife, IFE_REG_UPDATE, cs.pd ? 0x6 : 0x2);
	ch_wr(ch.csid, CSID_RDI0_CTRL, 2);
	ch_wr(ch.csid, CSID_RDI0_CFG0, ch_rd(ch.csid, CSID_RDI0_CFG0) & ~(1u << 31));
	ch_wait(40);
	if (cs.md->sensor >= CAM_ULTRA) {
		ch_aux_off();
		if (!keep && next != CAM_WIDE) {
			cs_lens_let_go();
		}
	} else if (cs.md->sensor == 2) {
		ch_front_off();
		if (pop_pos == 1) {
			(void)pop_command(2);   /* the camera back down */
		}
	} else {
		cl.kept = keep && cl.ok;
		if (cl.kept) {
			cl.motor = 0;
		} else {
			ch_lens_power(false);
		}
		ch_sensor_off();
	}
	ch_cam = CAM_WIDE;
	printf("SWEET CAMHW: /dev/hakios-camera: the %s stopped: %u frames, %u dropped\n", cs.md->name, cs.frames, cs.drops);
}

/* ch.lock held */
static void
cs_stop(void)
{
	cs_stop_for(0);
}

/* ch.lock held */
static int
cs_start_at(uint32_t which)
{
	const struct cs_mode *md = &cs_modes[which >= 1 && which <= 4 ? which : 1];
	uint64_t began = mach_absolute_time(), ns;
	ch_cam = md->sensor;
	if (md->sensor >= CAM_ULTRA) {
		unsigned id;
		if (ch_aux_power_up(&id) != 0 || !ch_rx_setup() || !ch_capture_prepare()) {
			if (ch.south) {
				ch_aux_off();
			}
			ch_cam = CAM_WIDE;
			return EIO;
		}
		ch_lens_motor();
	} else if (md->sensor == CAM_FRONT) {
		if (pop_pos == 0) {
			int pe = pop_command(1);        /* the camera up first */
			printf("SWEET CAMHW: front camera up -> %d\n", pe);
		}
		int v = ch_front_power_up();
		if (v != IMX471_ID || !ch_rx_setup() || !ch_capture_prepare()) {
			ch_front_off();
			if (pop_pos == 1) {
				(void)pop_command(2);
			}
			ch_cam = CAM_WIDE;
			return EIO;
		}
	} else {
		int v = ch_power_up();
		if (v != IMX586_ID) {
			ch_sensor_off();
			return EIO;
		}
		ch_lens_power(true);
		if (!ch_rx_setup() || !ch_capture_prepare()) {
			ch_lens_power(false);
			ch_sensor_off();
			return EIO;
		}
		if (cl.fw_len && !cl.ok) {
			(void)ch_lens_start();  /* the program ISP.mediacapture handed in before */
		}
	}
	cs.md = md;
	vm_offset_t f = ch.ife;
	lck_mtx_lock(cs.mtx);
	cs.queued = 0;
	cs.pending = cs.ready = cs.reading = -1;
	cs.seq = cs.ready_seq = cs.read_seq = cs.last_done = 0;
	cs.fault = cs.stop = false;
	cs.frames = cs.drops = cs.pds = 0;
	cs.pd = md->sensor == CAM_WIDE && ch.pd;
	cs.lines = md->lines;
	cs.gain = md->gain;
	cs.frame_lines = md->fl;
	cs.line_ns = md->line_ns;
	ch_wr(f, IFE_IRQ_CLR0, 0xffffffffu);
	ch_wr(f, IFE_IRQ_CLR1, 0xffffffffu);
	ch_wr(f, IFE_IRQ_GLOBAL_CLR, 1);
	ch_wr(f, BUS_IRQ_CLR0, 0xffffffffu);
	ch_wr(f, BUS_IRQ_CLR1, 0xffffffffu);
	ch_wr(f, BUS_IRQ_CLR2, 0xffffffffu);
	ch_wr(f, BUS_IRQ_GLOBAL_CLR, 1);
	if (cs.pd) {
		ch_pd_on();
		ch_wr(f, WM1(WM0_CFG), 3);
	}
	ch_wr(f, WM0_CFG, 3);           /* enable, frame based; buffer 0 latched at the first SOF */
	cs_give();
	cs.polling = true;
	cs.on = true;
	lck_mtx_unlock(cs.mtx);
	thread_t t;
	if (kernel_thread_start(cs_poll, NULL, &t) != KERN_SUCCESS) {
		lck_mtx_lock(cs.mtx);
		cs.polling = false;
		lck_mtx_unlock(cs.mtx);
		cs_stop();
		return ENOMEM;
	}
	thread_deallocate(t);
	int e = ch_sensor_start();
	if (e == 0) {
		e = cs_exposure(CS_FL_MIN - CS_MARGIN, CS_GAIN_UNITY * 2u, 0);      /* a start for ISP.mediacapture's AE */
	}
	if (e) {
		cs_stop();
		return EIO;
	}
	absolutetime_to_nanoseconds(mach_absolute_time() - began, &ns);
	printf("SWEET CAMHW: /dev/hakios-camera streaming the %s (%ux%u RAW10, %u buffers), started in %u ms\n", md->name, md->width,
	    md->height, NBUF, (unsigned)(ns / 1000000u));
	return 0;
}

/* ch.lock held: at 400 kHz, and if the sensor does not take that, at 100 from then on */
static int
cs_start(uint32_t which)
{
	int e = cs_start_at(which);
	if (e == EIO && !(ch_slow & (1u << which))) {
		ch_slow |= 1u << which;
		printf("SWEET CAMHW: camera %u did not start: again, with the bus at 100 kHz\n", which);
		e = cs_start_at(which);
	}
	return e;
}

/* cs.mtx held */
static void
cs_header(struct hakios_camera_frame *h, const struct cs_mode *md)
{
	memset(h, 0, sizeof(*h));
	memcpy(h->magic, HAKIOS_CAMERA_MAGIC, sizeof(h->magic));
	h->header_bytes = sizeof(*h);
	h->width = md->width;
	h->height = md->height;
	h->stride = md->pitch;
	h->format = 1;
	h->bayer = md->sensor == 2 ? cs.bayer_front : md->sensor == 3 ? cs.bayer_ultra : md->sensor == 4 ? cs.bayer_tele : cs.bayer;
	h->black = CS_BLACK;
	h->sequence = cs.ready_seq;
	h->time = cs.ready_time;
	h->exposure_lines = cs.lines;
	h->line_ns = cs.line_ns;
	h->gain = cs.gain;
	h->gain_unity = CS_GAIN_UNITY;
	h->gain_max = CS_GAIN_MAX;
	h->frame_lines = cs.frame_lines;
	h->frame_lines_min = md->fl_min;
	h->frame_lines_max = md->fl_min * 4u;
	h->margin = CS_MARGIN;
	h->sensor = md->sensor;
	if (md == cs.md && cs.on && cs.pd) {
		h->pd_stride = PD_PITCH;
		h->pd_lines = PD_LINES;
	}
	h->focus = md == cs.md && cl.motor ? cl.focus : HAKIOS_CAMERA_NO_FOCUS;
}

static int
cs_read(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct hakios_camera_frame h;
	user_ssize_t want = uio_resid(uio);
	if (want < (user_ssize_t)sizeof(h)) {
		return EINVAL;
	}
	if (!cs.on) {
		if (want == (user_ssize_t)sizeof(h)) {   /* the size of the frames to come, nothing started */
			lck_mtx_lock(cs.mtx);
			cs_header(&h, &cs_modes[cs.want]);
			lck_mtx_unlock(cs.mtx);
			return uiomove((caddr_t)&h, (int)sizeof(h), uio);
		}
		lck_mtx_lock(ch.lock);       /* the first read starts the camera asked for */
		int se = cs.on ? 0 : cs_start(cs.want);
		lck_mtx_unlock(ch.lock);
		if (se) {
			return EIO;
		}
	}
	lck_mtx_lock(cs.mtx);
	if (!cs.on || cs.fault) {
		lck_mtx_unlock(cs.mtx);
		return EIO;
	}
	if (want == (user_ssize_t)sizeof(h)) {   /* the frame's size, nothing more */
		cs_header(&h, cs.md);
		lck_mtx_unlock(cs.mtx);
		return uiomove((caddr_t)&h, (int)sizeof(h), uio);
	}
	while (cs.on && !cs.fault && (cs.ready < 0 || cs.ready_seq <= cs.read_seq)) {
		struct timespec ts = { 1, 0 };
		int e = msleep(&cs.ready_seq, cs.mtx, PRIBIO | PCATCH, "hakcam", &ts);
		if (e) {
			lck_mtx_unlock(cs.mtx);
			return e == EWOULDBLOCK ? EAGAIN : e;
		}
	}
	if (!cs.on || cs.fault) {
		lck_mtx_unlock(cs.mtx);
		return EIO;
	}
	int b = cs.ready;
	cs.reading = b;
	cs.read_seq = cs.ready_seq;
	cs_header(&h, cs.md);
	user_ssize_t bytes = (user_ssize_t)cs.md->pitch * cs.md->height;
	lck_mtx_unlock(cs.mtx);
	flush_dcache64((addr64_t)ch.buf[b], (unsigned)bytes, FALSE);  /* the WM wrote it behind the cache */
	int e = uiomove((caddr_t)&h, (int)sizeof(h), uio);
	if (e == 0) {
		user_ssize_t n = uio_resid(uio);
		e = uiomove((caddr_t)ch.buf[b], (int)(n < bytes ? n : bytes), uio);
	}
	if (e == 0 && uio_resid(uio) > 0 && h.pd_stride) {      /* room for more: the focus pixels after the frame */
		user_ssize_t n = uio_resid(uio), all = (user_ssize_t)PD_PITCH * PD_LINES;
		vm_offset_t pd = ch.pd + (vm_offset_t)b * PD_ALLOC;
		n = n < all ? n : all;
		flush_dcache64((addr64_t)pd, (unsigned)n, FALSE);
		e = uiomove((caddr_t)pd, (int)n, uio);
	}
	lck_mtx_lock(cs.mtx);
	cs.reading = -1;
	lck_mtx_unlock(cs.mtx);
	return e;
}

static int
cs_write(__unused dev_t dev, struct uio *uio, __unused int ioflag)
{
	struct hakios_camera_command c;
	if (uio_resid(uio) < (user_ssize_t)sizeof(c)) {
		return EINVAL;
	}
	int e = uiomove((caddr_t)&c, (int)sizeof(c), uio);
	if (e) {
		return e;
	}
	if (c.command == HAKIOS_CAMERA_LENS_FIRMWARE) {
		user_ssize_t n = uio_resid(uio);
		if (n <= 0 || n > (user_ssize_t)LENS_FW_MAX) {
			return EINVAL;
		}
		lck_mtx_lock(ch.lock);
		e = uiomove((caddr_t)cl.fw, (int)n, uio);
		cl.fw_len = e ? 0 : (unsigned)n;
		if (e == 0 && cs.on && cs.md->sensor == 1 && !cl.ok) {
			e = ch_lens_start();    /* (otherwise kept: the rear camera's start downloads it) */
		}
		lck_mtx_unlock(ch.lock);
		return e;
	}
	uio_update(uio, (user_size_t)uio_resid(uio));        /* what follows (KEEP's picture): not wanted */
	switch (c.command) {
	case HAKIOS_CAMERA_EXPOSURE:
		lck_mtx_lock(ch.lock);
		e = cs.on ? cs_exposure(c.a, c.b, c.c) : EIO;
		lck_mtx_unlock(ch.lock);
		return e;
	case HAKIOS_CAMERA_SENSOR:     /* the frames stop; the next read starts that one */
		if (c.a < 1 || c.a > 4) {
			return ENODEV;
		}
		lck_mtx_lock(ch.lock);
		if (cs.md->sensor != c.a || !cs.on) {
			cs_stop_for(c.a);
		}
		cs.want = c.a;
		lck_mtx_unlock(ch.lock);
		return 0;
	case HAKIOS_CAMERA_FOCUS:
		lck_mtx_lock(ch.lock);
		e = cs.on && cl.motor ? ch_lens_focus(c.a) : ENODEV;
		lck_mtx_unlock(ch.lock);
		return e;
	case HAKIOS_CAMERA_OIS:
		lck_mtx_lock(ch.lock);
		e = cs.on && cs.md->sensor == 1 ? ch_lens_ois(c.a != 0, c.b != 0) : ENODEV;
		lck_mtx_unlock(ch.lock);
		return e;
	default:
		return 0;
	}
}

static int
cs_open(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(ch.lock);
	if (cs.opens++ == 0 && !cs.on) {
		cs.want = 1;            /* the rear, unless HAKIOS_CAMERA_SENSOR says otherwise before the first read */
	}
	lck_mtx_unlock(ch.lock);
	return 0;
}

/* the last close only (no D_TRACKCLOSE) */
static int
cs_close(__unused dev_t dev, __unused int flags, __unused int type, __unused struct proc *p)
{
	lck_mtx_lock(ch.lock);
	cs_stop();
	cs.opens = 0;
	cs.want = 1;
	lck_mtx_unlock(ch.lock);
	return 0;
}

static const struct cdevsw cs_cdevsw = {
	.d_open = cs_open, .d_close = cs_close, .d_read = cs_read, .d_write = cs_write,
	.d_ioctl = eno_ioctl, .d_stop = eno_stop, .d_reset = eno_reset, .d_select = eno_select,
	.d_mmap = eno_mmap, .d_strategy = eno_strat, .d_type = 0
};

static void
ch_thread(void *arg, wait_result_t result)
{
	(void)arg;
	(void)result;
	int major = cdevsw_add(-1, &cs_cdevsw);
	if (major < 0 || devfs_make_node(makedev(major, 0), DEVFS_CHAR, UID_ROOT, GID_WHEEL, 0666, "hakios-camera") == NULL) {
		printf("SWEET CAMHW: /dev/hakios-camera cannot be made\n");
	} else {
		printf("SWEET CAMHW: /dev/hakios-camera: the rear main camera (IMX586) for ISP.mediacapture\n");
	}
	uint32_t mode = 0;
	(void)PE_parse_boot_argn("sweetcamhw", &mode, sizeof(mode));
	if (mode == 0) {
		return;
	}
	unsigned delay_s = 40;
	(void)PE_parse_boot_argn("sweetcamhwdelay", &delay_s, sizeof(delay_s));
	ch_wait(delay_s * 1000u);
	lck_mtx_lock(ch.lock);
	ch.last = ch_probe(1);
	lck_mtx_unlock(ch.lock);
}

static int
sysctl_sweet_camhw SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = ch.last;
	int err = sysctl_handle_int(oidp, &value, 0, req);
	if (err || !req->newptr) {
		return err;
	}
	if (value < 1 || value == 4 || value > 7 || !ch.lock) {
		return EINVAL;
	}
	lck_mtx_lock(ch.lock);
	if (cs.on) {
		lck_mtx_unlock(ch.lock);
		return EBUSY;   /* /dev/hakios-camera has it */
	}
	ch.last = ch_probe(value);
	lck_mtx_unlock(ch.lock);
	return 0;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_camhw, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_camhw, "I", "IMX586 bring-up: 1 reads the chip ID, 2 also streams into CSID 1, 3 also captures one frame; the chip IDs of 5 the front, 6 the ultra-wide, 7 the telephoto");

static int
sysctl_sweet_camhw_focus SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = cl.motor ? (int)cl.focus : -1;
	int err = sysctl_handle_int(oidp, &value, 0, req);
	if (err || !req->newptr) {
		return err;
	}
	if (value < 0 || value > 1023 || !ch.lock) {
		return EINVAL;
	}
	lck_mtx_lock(ch.lock);
	err = cs.on ? ch_lens_focus((uint32_t)value) : EIO;
	lck_mtx_unlock(ch.lock);
	return err;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_camhw_focus, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_camhw_focus, "I", "the rear main camera's lens, 0 (far) to 1023, while it streams (-1: no lens)");
static int
sysctl_sweet_popup SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	int value = pop_pos;
	int err = sysctl_handle_int(oidp, &value, 0, req);
	if (err || !req->newptr) {
		return err;
	}
	if (!ch.lock) {
		return ENODEV;
	}
	lck_mtx_lock(ch.lock);
	err = pop_command(value);
	lck_mtx_unlock(ch.lock);
	return err;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_popup, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_popup, "I", "front camera pop-up: reads 0 down, 1 up, -1 unknown; 1 raise, 2 lower, 3 nudge, 4 lower anyway");

SYSCTL_UINT(_kern, OID_AUTO, sweet_camhw_bayer_front, CTLFLAG_RW | CTLFLAG_LOCKED, &cs.bayer_front, 0,
    "the Bayer order of the front camera's frames (0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR)");
SYSCTL_UINT(_kern, OID_AUTO, sweet_camhw_bayer_ultra, CTLFLAG_RW | CTLFLAG_LOCKED, &cs.bayer_ultra, 0, "the ultra-wide camera's");
SYSCTL_UINT(_kern, OID_AUTO, sweet_camhw_bayer_tele, CTLFLAG_RW | CTLFLAG_LOCKED, &cs.bayer_tele, 0, "the telephoto camera's");
SYSCTL_UINT(_kern, OID_AUTO, sweet_camhw_bayer, CTLFLAG_RW | CTLFLAG_LOCKED, &cs.bayer, 0,
    "the Bayer order /dev/hakios-camera reports: 0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR (boot-arg sweetcambayer; default 3)");

/* the last captured frame as received: 4000x3000 MIPI RAW10 (5000 bytes a line), `sysctl -b kern.sweet_camhw_frame` */
static int
sysctl_sweet_camhw_frame SYSCTL_HANDLER_ARGS
{
#pragma unused(oidp, arg1, arg2)
	if (!ch.lock) {
		return ENOENT;
	}
	lck_mtx_lock(ch.lock);
	int err = ch.frame && ch.frame_len ? SYSCTL_OUT(req, (const void *)ch.frame, ch.frame_len) : ENOENT;
	lck_mtx_unlock(ch.lock);
	return err;
}
SYSCTL_PROC(_kern, OID_AUTO, sweet_camhw_frame, CTLTYPE_OPAQUE | CTLFLAG_RD | CTLFLAG_LOCKED, 0, 0,
    sysctl_sweet_camhw_frame, "S", "the last IMX586 frame (sysctl kern.sweet_camhw=3), MIPI RAW10 4000x3000");

void
sweet_camhw_init(void)
{
	ch.grp = lck_grp_alloc_init("sweet-camhw", LCK_GRP_ATTR_NULL);
	ch.lock = lck_mtx_alloc_init(ch.grp, LCK_ATTR_NULL);
	cs.mtx = lck_mtx_alloc_init(ch.grp, LCK_ATTR_NULL);
	(void)PE_parse_boot_argn("sweetcambayer", &cs.bayer, sizeof(cs.bayer));
	thread_t t;     /* makes /dev/hakios-camera; with boot-arg sweetcamhw=1 also the chip ID probe */
	if (kernel_thread_start(ch_thread, NULL, &t) == KERN_SUCCESS) {
		thread_deallocate(t);
	}
}
#endif /* ARM64_BOARD_CONFIG_SWEET */
