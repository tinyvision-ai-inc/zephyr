/*
 * SPDX-FileCopyrightText: Copyright The Zephyr Project Contributors
 * SPDX-FileCopyrightText: Copyright tinyVision.ai Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT snps_dwc3

#include <string.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>

#include <zephyr/kernel.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/usb/udc.h>
#include <zephyr/sys/device_mmio.h>
#include <zephyr/sys/util.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(dwc3, CONFIG_UDC_DRIVER_LOG_LEVEL);

#include "udc_common.h"
#include <zephyr/drivers/usb/udc/udc_dwc3_usb_engine.h>

/* TRB memory buffer fields */
#define UDC_DWC3_TRB_STATUS_BUFSIZ_MASK				GENMASK(23, 0)
#define UDC_DWC3_TRB_STATUS_PCM1_MASK				GENMASK(25, 24)
#define UDC_DWC3_TRB_STATUS_PCM1_1PKT				(0x0 << 24)
#define UDC_DWC3_TRB_STATUS_PCM1_2PKT				(0x1 << 24)
#define UDC_DWC3_TRB_STATUS_PCM1_3PKT				(0x2 << 24)
#define UDC_DWC3_TRB_STATUS_PCM1_4PKT				(0x3 << 24)
#define UDC_DWC3_TRB_STATUS_TRBSTS_MASK				GENMASK(31, 28)
#define UDC_DWC3_TRB_STATUS_TRBSTS_OK				(0x0 << 28)
#define UDC_DWC3_TRB_STATUS_TRBSTS_MISSEDISOC			(0x1 << 28)
#define UDC_DWC3_TRB_STATUS_TRBSTS_SETUPPENDING			(0x2 << 28)
#define UDC_DWC3_TRB_STATUS_TRBSTS_XFERINPROGRESS		(0x4 << 28)
#define UDC_DWC3_TRB_STATUS_TRBSTS_ZLPPENDING			(0xf << 28)
#define UDC_DWC3_TRB_CTRL_HWO					BIT(0)
#define UDC_DWC3_TRB_CTRL_LST					BIT(1)
#define UDC_DWC3_TRB_CTRL_CHN					BIT(2)
#define UDC_DWC3_TRB_CTRL_CSP					BIT(3)
#define UDC_DWC3_TRB_CTRL_TRBCTL_MASK				GENMASK(9, 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL				(0x1 << 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_SETUP			(0x2 << 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_STATUS_2		(0x3 << 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_STATUS_3		(0x4 << 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_DATA			(0x5 << 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_ISOCHRONOUS_1			(0x6 << 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_ISOCHRONOUS_N			(0x7 << 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_LINK_TRB			(0x8 << 4)
#define UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL_ZLP			(0x9 << 4)
#define UDC_DWC3_TRB_CTRL_ISP_IMI				BIT(10)
#define UDC_DWC3_TRB_CTRL_IOC					BIT(11)
#define UDC_DWC3_TRB_CTRL_PCM1_MASK				GENMASK(25, 24)
#define UDC_DWC3_TRB_CTRL_SPR					26
#define UDC_DWC3_TRB_CTRL_SIDSOFN_MASK				GENMASK(29, 14)
/*
 * Software-only marker (TRB ctrl bit 30 is reserved and ignored with HWO=0).
 * A slot handed to the UsbEngine BulkRing carries it until the ring writes
 * the real dword3. Completion paths must not retire such a slot: HWO=0 there
 * means "not armed yet", not "done".
 */
#define UDC_DWC3_TRB_CTRL_SW_PENDING				BIT(30)

/* Incomplete coverage of all fields, but suited for what this driver supports */
#define UDC_DWC3_EVT_MASK					GENMASK(11, 0)
/* XferNotReady isoc: IsocMicroFrameNum (Synopsys DEPEVT EventParam). */
#define UDC_DWC3_DEPEVT_PARAM_MASK				GENMASK(31, 16)
#define UDC_DWC3_DEPEVT_EPN_MASK				GENMASK(5, 1)
#define UDC_DWC3_DEPEVT_XFERCOMPLETE(epn)			(((epn) << 1) | (0x01 << 6))
#define UDC_DWC3_DEPEVT_XFERINPROGRESS(epn)			(((epn) << 1) | (0x02 << 6))
#define UDC_DWC3_DEPEVT_XFERNOTREADY(epn)			(((epn) << 1) | (0x03 << 6))
#define UDC_DWC3_DEPEVT_RXTXFIFOEVT(epn)			(((epn) << 1) | (0x04 << 6))
#define UDC_DWC3_DEPEVT_STREAMEVT(epn)				(((epn) << 1) | (0x06 << 6))
#define UDC_DWC3_DEPEVT_EPCMDCMPLT(epn)				(((epn) << 1) | (0x07 << 6))
/* For XferNotReady */
#define UDC_DWC3_DEPEVT_STATUS_B3_MASK				GENMASK(2, 0)
#define UDC_DWC3_DEPEVT_STATUS_B3_CONTROL_SETUP			(0x0 << 0)
#define UDC_DWC3_DEPEVT_STATUS_B3_CONTROL_DATA			(0x1 << 0)
#define UDC_DWC3_DEPEVT_STATUS_B3_CONTROL_STATUS		(0x2 << 0)
/* Bulk/interrupt XferNotReady: status nibble bit 3 (event bit 15). */
#define UDC_DWC3_DEPEVT_STATUS_TRANSFER_ACTIVE			BIT(15)
/* For XferComplete or XferInProgress */
#define UDC_DWC3_DEPEVT_STATUS_BUSERR				BIT(0)
#define UDC_DWC3_DEPEVT_STATUS_SHORT				BIT(1)
#define UDC_DWC3_DEPEVT_STATUS_IOC				BIT(2)
/* For XferComplete */
#define UDC_DWC3_DEPEVT_STATUS_LST				BIT(3)
/* For XferInProgress */
#define UDC_DWC3_DEPEVT_STATUS_MISSED_ISOC			BIT(3)
/* For StreamEvt */
#define UDC_DWC3_DEPEVT_STATUS_STREAMFOUND			0x1
#define UDC_DWC3_DEPEVT_STATUS_STREAMNOTFOUND			0x2
#define UDC_DWC3_DEVT_DISCONNEVT				(BIT(0) | (0x0 << 8))
#define UDC_DWC3_DEVT_USBRST					(BIT(0) | (0x1 << 8))
#define UDC_DWC3_DEVT_CONNECTDONE				(BIT(0) | (0x2 << 8))
#define UDC_DWC3_DEVT_ULSTCHNG					(BIT(0) | (0x3 << 8))
#define UDC_DWC3_DEVT_WKUPEVT					(BIT(0) | (0x4 << 8))
#define UDC_DWC3_DEVT_SUSPEND					(BIT(0) | (0x6 << 8))
#define UDC_DWC3_DEVT_SOF					(BIT(0) | (0x7 << 8))
#define UDC_DWC3_DEVT_ERRTICERR					(BIT(0) | (0x9 << 8))
#define UDC_DWC3_DEVT_CMDCMPLT					(BIT(0) | (0xa << 8))
#define UDC_DWC3_DEVT_EVNTOVERFLOW				(BIT(0) | (0xb << 8))
#define UDC_DWC3_DEVT_VNDRDEVTSTRCVED				(BIT(0) | (0xc << 8))

/* Device Endpoint Commands and Parameters */
#define UDC_DWC3_DEPCMDPAR2(n)					(0xc800 + 16 * (n))
#define UDC_DWC3_DEPCMDPAR1(n)					(0xc804 + 16 * (n))
#define UDC_DWC3_DEPCMDPAR0(n)					(0xc808 + 16 * (n))
#define UDC_DWC3_DEPCMD(n)					(0xc80c + 16 * (n))
/* Common fields to DEPCMD */
#define UDC_DWC3_DEPCMD_HIPRI_FORCERM				(1 << 11)
#define UDC_DWC3_DEPCMD_STATUS_MASK				GENMASK(15, 12)
#define UDC_DWC3_DEPCMD_STATUS_OK				(0 << 12)
#define UDC_DWC3_DEPCMD_STATUS_CMDERR				(1 << 12)
/* StartXfer on isoc: StartMicroFramNum already in the past. */
#define UDC_DWC3_DEPCMD_STATUS_BUSEXPIRY			(2 << 12)
#define UDC_DWC3_DEPCMD_XFERRSCIDX_MASK				GENMASK(22, 16)
/* StartXfer: StreamID / isoc StartMicroFramNum in CommandParam. */
#define UDC_DWC3_DEPCMD_CMDPARAM_MASK				GENMASK(31, 16)
/*
 * Linux dwc3 (__dwc3_gadget_start_isoc): never prestart isoc — wait for
 * XferNotReady, then StartXfer at cur_uf + N*interval. Soft-IP needs a
 * longer lead than Linux's N=4 to fill the first HWO TRB.
 */
/* Soft-IP must post HWO TRBs (with per-SI UVC headers) before the UF. */
#define UDC_DWC3_ISOC_START_UF_AHEAD				128U
#define UDC_DWC3_ISOC_START_RETRIES				8U
#define UDC_DWC3_ISOC_PRIME_SPINS				50000U

/* Soft-IP UsbManager64 doorbell_data / control (uvcmanager@b4000000). */
#define UDC_DWC3_SOFTIP_CTRL_OFF				0x10U
#define UDC_DWC3_SOFTIP_DOORBELL_DATA_OFF			0x24U
#define UDC_DWC3_SOFTIP_CTRL_ENABLE				BIT(0)
#define UDC_DWC3_SOFTIP_CTRL_SHOULD_CONT			BIT(14)
/* control_status bit 17: sink must not commit another HWO. No flush. */
#define UDC_DWC3_SOFTIP_CTRL_ARM_HOLD				BIT(17)
/* DEPCFG Command and Parameters */
#define UDC_DWC3_DEPCMD_DEPCFG					(1 << 0)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_MASK			GENMASK(2, 1)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_CTRL			(0x0 << 1)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_ISOC			(0x1 << 1)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_BULK			(0x2 << 1)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_INT			(0x3 << 1)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_MPS_MASK			GENMASK(13, 3)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_FIFONUM_MASK			GENMASK(21, 17)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_BRSTSIZ_MASK			GENMASK(25, 22)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_ACTION_MASK			GENMASK(31, 30)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_ACTION_INIT			(0x0 << 30)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_ACTION_RESTORE		(0x1 << 30)
#define UDC_DWC3_DEPCMDPAR0_DEPCFG_ACTION_MODIFY		(0x2 << 30)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_INTRNUM_MASK			GENMASK(4, 0)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERCMPLEN			BIT(8)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERINPROGEN			BIT(9)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERNRDYEN			BIT(10)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_RXTXFIFOEVTEN		BIT(11)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_STREAMEVTEN			BIT(13)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_LIMITTXDMA			BIT(15)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_BINTERVAL_MASK		GENMASK(23, 16)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_STRMCAP			BIT(24)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_EPNUMBER_MASK		GENMASK(29, 25)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_BULKBASED			BIT(30)
#define UDC_DWC3_DEPCMDPAR1_DEPCFG_FIFOBASED			BIT(31)
#define UDC_DWC3_DEPCMDPAR2_DEPCFG_EPSTATE_MASK			GENMASK(31, 0)
/* DEPXFERCFG Command and Parameters */
#define UDC_DWC3_DEPCMD_DEPXFERCFG				(0x2 << 0)
#define UDC_DWC3_DEPCMDPAR0_DEPXFERCFG_NUMXFERRES_MASK		GENMASK(15, 0)
/* Other Commands */
#define UDC_DWC3_DEPCMD_DEPGETSTATE				(0x3 << 0)
#define UDC_DWC3_DEPCMD_DEPSETSTALL				(0x4 << 0)
#define UDC_DWC3_DEPCMD_DEPCSTALL				(0x5 << 0)
#define UDC_DWC3_DEPCMD_DEPSTRTXFER				(0x6 << 0)
#define UDC_DWC3_DEPCMD_DEPUPDXFER				(0x7 << 0)
#define UDC_DWC3_DEPCMD_DEPENDXFER				(0x8 << 0)
#define UDC_DWC3_DEPCMD_DEPSTARTCFG				(0x9 << 0)
#define UDC_DWC3_DEPCMD_CMDACT					BIT(10)

/* Global USB2 (UTMI/ULPI) PHY configuration */
#define UDC_DWC3_GUSB2PHYCFG					0xC200
#define UDC_DWC3_GUSB2PHYCFG_PHYSOFTRST				BIT(31)
#define UDC_DWC3_GUSB2PHYCFG_ULPIEXTVBUSINDICATOR		BIT(18)
#define UDC_DWC3_GUSB2PHYCFG_ULPIEXTVBUSDRV			BIT(17)
#define UDC_DWC3_GUSB2PHYCFG_ULPICLKSUSM			BIT(16)
#define UDC_DWC3_GUSB2PHYCFG_ULPIAUTORES			BIT(15)
#define UDC_DWC3_GUSB2PHYCFG_USBTRDTIM_MASK			GENMASK(13, 10)
#define UDC_DWC3_GUSB2PHYCFG_USBTRDTIM_16BIT			(5 << 10)
#define UDC_DWC3_GUSB2PHYCFG_USBTRDTIM_8BIT			(9 << 10)
#define UDC_DWC3_GUSB2PHYCFG_ENBLSLPM				BIT(8)
#define UDC_DWC3_GUSB2PHYCFG_PHYSEL				BIT(7)
#define UDC_DWC3_GUSB2PHYCFG_SUSPHY				BIT(6)
#define UDC_DWC3_GUSB2PHYCFG_FSINTF				BIT(5)
#define UDC_DWC3_GUSB2PHYCFG_ULPI_UTMI_SEL			BIT(4)
#define UDC_DWC3_GUSB2PHYCFG_PHYIF				BIT(3)
#define UDC_DWC3_GUSB2PHYCFG_TOUTCAL_MASK			GENMASK(2, 0)

/* Global USB 3.0 PIPE Control Register */
#define UDC_DWC3_GUSB3PIPECTL					0xc2c0
#define UDC_DWC3_GUSB3PIPECTL_PHYSOFTRST			BIT(31)
#define UDC_DWC3_GUSB3PIPECTL_UX_EXIT_IN_PX			BIT(27)
#define UDC_DWC3_GUSB3PIPECTL_PING_ENHANCEMENT_EN		BIT(26)
#define UDC_DWC3_GUSB3PIPECTL_U1U2EXITFAIL_TO_RECOV		BIT(25)
#define UDC_DWC3_GUSB3PIPECTL_REQUEST_P1P2P3			BIT(24)
#define UDC_DWC3_GUSB3PIPECTL_STARTXDETU3RXDET			BIT(23)
#define UDC_DWC3_GUSB3PIPECTL_DISRXDETU3RXDET			BIT(22)
#define UDC_DWC3_GUSB3PIPECTL_P1P2P3DELAY_MASK			GENMASK(21, 19)
#define UDC_DWC3_GUSB3PIPECTL_DELAYP0TOP1P2P3			BIT(18)
#define UDC_DWC3_GUSB3PIPECTL_SUSPENDENABLE			BIT(17)
#define UDC_DWC3_GUSB3PIPECTL_DATWIDTH_MASK			GENMASK(16, 15)
#define UDC_DWC3_GUSB3PIPECTL_ABORTRXDETINU2			BIT(14)
#define UDC_DWC3_GUSB3PIPECTL_SKIPRXDET				BIT(13)
#define UDC_DWC3_GUSB3PIPECTL_LFPSP0ALGN			BIT(12)
#define UDC_DWC3_GUSB3PIPECTL_P3P2TRANOK			BIT(11)
#define UDC_DWC3_GUSB3PIPECTL_P3EXSIGP2				BIT(10)
#define UDC_DWC3_GUSB3PIPECTL_LFPSFILT				BIT(9)
#define UDC_DWC3_GUSB3PIPECTL_TXSWING				BIT(6)
#define UDC_DWC3_GUSB3PIPECTL_TXMARGIN_MASK			GENMASK(5, 3)
#define UDC_DWC3_GUSB3PIPECTL_TXDEEMPHASIS_MASK			GENMASK(2, 1)
#define UDC_DWC3_GUSB3PIPECTL_ELASTICBUFFERMODE			BIT(0)

/* USB Device Configuration Register */
#define UDC_DWC3_DCFG						0xc700
#define UDC_DWC3_DCFG_IGNORESTREAMPP				BIT(23)
#define UDC_DWC3_DCFG_LPMCAP					BIT(22)
#define UDC_DWC3_DCFG_NUMP_MASK					GENMASK(21, 17)
#define UDC_DWC3_DCFG_INTRNUM_MASK				GENMASK(16, 12)
#define UDC_DWC3_DCFG_PERFRINT_MASK				GENMASK(11, 10)
#define UDC_DWC3_DCFG_PERFRINT_80				(0x0 << 10)
#define UDC_DWC3_DCFG_PERFRINT_85				(0x1 << 10)
#define UDC_DWC3_DCFG_PERFRINT_90				(0x2 << 10)
#define UDC_DWC3_DCFG_PERFRINT_95				(0x3 << 10)
#define UDC_DWC3_DCFG_DEVADDR_MASK				GENMASK(9, 3)
#define UDC_DWC3_DCFG_DEVSPD_MASK				GENMASK(2, 0)
#define UDC_DWC3_DCFG_DEVSPD_SUPER_SPEED			(0x4 << 0)
#define UDC_DWC3_DCFG_DEVSPD_HIGH_SPEED				(0x0 << 0)
#define UDC_DWC3_DCFG_DEVSPD_FULL_SPEED				(0x1 << 0)

/* Global SoC Bus Configuration Register */
#define UDC_DWC3_GSBUSCFG0					0xc100
#define UDC_DWC3_GSBUSCFG0_DATRDREQINFO				GENMASK(31, 28)
#define UDC_DWC3_GSBUSCFG0_DESRDREQINFO				GENMASK(27, 24)
#define UDC_DWC3_GSBUSCFG0_DATWRREQINFO				GENMASK(23, 20)
#define UDC_DWC3_GSBUSCFG0_DESWRREQINFO				GENMASK(19, 16)
#define UDC_DWC3_GSBUSCFG0_DATBIGEND				BIT(11)
#define UDC_DWC3_GSBUSCFG0_DESBIGEND				BIT(10)
#define UDC_DWC3_GSBUSCFG0_INCR256BRSTENA			BIT(7)
#define UDC_DWC3_GSBUSCFG0_INCR128BRSTENA			BIT(6)
#define UDC_DWC3_GSBUSCFG0_INCR64BRSTENA			BIT(5)
#define UDC_DWC3_GSBUSCFG0_INCR32BRSTENA			BIT(4)
#define UDC_DWC3_GSBUSCFG0_INCR16BRSTENA			BIT(3)
#define UDC_DWC3_GSBUSCFG0_INCR8BRSTENA				BIT(2)
#define UDC_DWC3_GSBUSCFG0_INCR4BRSTENA				BIT(1)
#define UDC_DWC3_GSBUSCFG0_INCRBRSTENA				BIT(0)

/* Global SoC Bus Configuration Register 1. PipeTransLimit is bits 11:8. */
#define UDC_DWC3_GSBUSCFG1					0xc104
#define UDC_DWC3_GSBUSCFG1_PIPETRANSLIMIT_MASK			GENMASK(11, 8)

/* Global Tx Threshold Control Register */
#define UDC_DWC3_GTXTHRCFG					0xc108
#define UDC_DWC3_GTXTHRCFG_USBTXPKTCNTSEL			BIT(29)
#define UDC_DWC3_GTXTHRCFG_USBTXPKTCNT_MASK			GENMASK(27, 24)
#define UDC_DWC3_GTXTHRCFG_USBMAXTXBURSTSIZE_MASK		GENMASK(23, 16)

/* Global control register */
#define UDC_DWC3_GCTL						0xc110
#define UDC_DWC3_GCTL_PWRDNSCALE_MASK				GENMASK(31, 19)
#define UDC_DWC3_GCTL_MASTERFILTBYPASS				BIT(18)
#define UDC_DWC3_GCTL_BYPSSETADDR				BIT(17)
#define UDC_DWC3_GCTL_U2RSTECN					BIT(16)
#define UDC_DWC3_GCTL_FRMSCLDWN_MASK				GENMASK(15, 14)
#define UDC_DWC3_GCTL_PRTCAPDIR_MASK				GENMASK(13, 12)
#define UDC_DWC3_GCTL_CORESOFTRESET				BIT(11)
#define UDC_DWC3_GCTL_DEBUGATTACH				BIT(8)
#define UDC_DWC3_GCTL_RAMCLKSEL_MASK				GENMASK(7, 6)
#define UDC_DWC3_GCTL_SCALEDOWN_MASK				GENMASK(5, 4)
#define UDC_DWC3_GCTL_DISSCRAMBLE				BIT(3)
#define UDC_DWC3_GCTL_U2EXIT_LFPS				BIT(2)
#define UDC_DWC3_GCTL_DSBLCLKGTNG				BIT(0)

/* Global User Control Register 1 (Linux DWC3_GUCTL1) */
#define UDC_DWC3_GUCTL1						0xc11c
#define UDC_DWC3_GUCTL1_PARKMODE_DISABLE_SS			BIT(17)

/* Global User Control Register */
#define UDC_DWC3_GUCTL						0xc12c
#define UDC_DWC3_GUCTL_NOEXTRDL					BIT(21)
#define UDC_DWC3_GUCTL_PSQEXTRRESSP_MASK			GENMASK(20, 18)
#define UDC_DWC3_GUCTL_PSQEXTRRESSP_EN				BIT(18)
#define UDC_DWC3_GUCTL_SPRSCTRLTRANSEN				BIT(17)
#define UDC_DWC3_GUCTL_RESBWHSEPS				BIT(16)
#define UDC_DWC3_GUCTL_CMDEVADDR				BIT(15)
#define UDC_DWC3_GUCTL_USBHSTINAUTORETRYEN			BIT(14)
#define UDC_DWC3_GUCTL_DTCT_MASK				GENMASK(10, 9)
#define UDC_DWC3_GUCTL_DTFT_MASK				GENMASK(8, 0)

/* USB Device Control register */
#define UDC_DWC3_DCTL						0xc704
#define UDC_DWC3_DCTL_RUNSTOP					BIT(31)
#define UDC_DWC3_DCTL_CSFTRST					BIT(30)
#define UDC_DWC3_DCTL_HIRDTHRES_4				BIT(28)
#define UDC_DWC3_DCTL_HIRDTHRES_TIME_MASK			GENMASK(27, 24)
#define UDC_DWC3_DCTL_APPL1RES					BIT(23)
#define UDC_DWC3_DCTL_LPM_NYET_THRES_MASK			GENMASK(23, 20)
#define UDC_DWC3_DCTL_KEEPCONNECT				BIT(19)
#define UDC_DWC3_DCTL_L1HIBERNATIONEN				BIT(18)
#define UDC_DWC3_DCTL_CRS					BIT(17)
#define UDC_DWC3_DCTL_CSS					BIT(16)
#define UDC_DWC3_DCTL_INITU2ENA					BIT(12)
#define UDC_DWC3_DCTL_ACCEPTU2ENA				BIT(11)
#define UDC_DWC3_DCTL_INITU1ENA					BIT(10)
#define UDC_DWC3_DCTL_ACCEPTU1ENA				BIT(9)
#define UDC_DWC3_DCTL_ULSTCHNGREQ_MASK				GENMASK(8, 5)
#define UDC_DWC3_DCTL_ULSTCHNGREQ_REMOTEWAKEUP			(0x8 << 5)
#define UDC_DWC3_DCTL_TSTCTL_MASK				GENMASK(4, 1)

/* USB Device Event Enable Register */
#define UDC_DWC3_DEVTEN						0xc708
#define UDC_DWC3_DEVTEN_INACTTIMEOUTRCVEDEN			BIT(13)
#define UDC_DWC3_DEVTEN_VNDRDEVTSTRCVEDEN			BIT(12)
#define UDC_DWC3_DEVTEN_EVNTOVERFLOWEN				BIT(11)
#define UDC_DWC3_DEVTEN_CMDCMPLTEN				BIT(10)
#define UDC_DWC3_DEVTEN_ERRTICERREN				BIT(9)
#define UDC_DWC3_DEVTEN_SOFEN					BIT(7)
#define UDC_DWC3_DEVTEN_EOPFEN					BIT(6)
#define UDC_DWC3_DEVTEN_HIBERNATIONREQEVTEN			BIT(5)
#define UDC_DWC3_DEVTEN_WKUPEVTEN				BIT(4)
#define UDC_DWC3_DEVTEN_ULSTCNGEN				BIT(3)
#define UDC_DWC3_DEVTEN_CONNECTDONEEN				BIT(2)
#define UDC_DWC3_DEVTEN_USBRSTEN				BIT(1)
#define UDC_DWC3_DEVTEN_DISCONNEVTEN				BIT(0)

/* USB Device Event Register */

/* Endpoint Global Event Buffer Address (64-bit) */
#define UDC_DWC3_GEVNTADR(n)					(0xc400 + 16 * (n))
#define UDC_DWC3_GEVNTADR_LO(n)					(0xc400 + 16 * (n))
#define UDC_DWC3_GEVNTADR_HI(n)					(0xc404 + 16 * (n))

/* Endpoint Global Event Buffer Size */
#define UDC_DWC3_GEVNTSIZ(n)					(0xc408 + 16 * (n))
#define UDC_DWC3_GEVNTSIZ_EVNTINTRPTMASK			BIT(31)

/* Endpoint Global Event Buffer Count (of valid event) */
#define UDC_DWC3_GEVNTCOUNT(n)					(0xc40c + 16 * (n))

/* USB Device Active USB Endpoint Enable */
#define UDC_DWC3_DALEPENA					0xC720
#define UDC_DWC3_DALEPENA_USBACTEP(n)				(1 << (n))

/* USB Device Core Identification and Release Number Register */
#define UDC_DWC3_GCOREID					0xC120
#define UDC_DWC3_GCOREID_CORE_MASK				GENMASK(31, 16)
#define UDC_DWC3_GCOREID_REL_MASK				GENMASK(15, 0)

/* USB Globa Status register */
#define UDC_DWC3_GSTS						0xc118
#define UDC_DWC3_GSTS_CBELT_MASK				GENMASK(31, 20)
#define UDC_DWC3_GSTS_SSIC_IP					BIT(11)
#define UDC_DWC3_GSTS_OTG_IP					BIT(10)
#define UDC_DWC3_GSTS_BC_IP					BIT(9)
#define UDC_DWC3_GSTS_ADP_IP					BIT(8)
#define UDC_DWC3_GSTS_HOST_IP					BIT(7)
#define UDC_DWC3_GSTS_DEVICE_IP					BIT(6)
#define UDC_DWC3_GSTS_CSRTIMEOUT				BIT(5)
#define UDC_DWC3_GSTS_BUSERRADDRVLD				BIT(4)
#define UDC_DWC3_GSTS_CURMOD_MASK				GENMASK(1, 0)

/* USB Global TX FIFO Size register */
#define UDC_DWC3_GTXFIFOSIZ(n)					(0xc300 + 4 * (n))
#define UDC_DWC3_GTXFIFOSIZ_TXFSTADDR_MASK			GENMASK(31, 16)
#define UDC_DWC3_GTXFIFOSIZ_TXFDEP_MASK				GENMASK(15, 0)

/* USB Global RX FIFO Size register */
#define UDC_DWC3_GRXFIFOSIZ(n)					(0xc380 + 4 * (n))
#define UDC_DWC3_GRXFIFOSIZ_RXFSTADDR_MASK			GENMASK(31, 16)
#define UDC_DWC3_GRXFIFOSIZ_RXFDEP_MASK				GENMASK(15, 0)

/* USB Bus Error Address registers */
#define UDC_DWC3_GBUSERRADDR					0xc130
#define UDC_DWC3_GBUSERRADDR_LO					0xc130
#define UDC_DWC3_GBUSERRADDR_HI					0xc134

/* USB Controller Debug register */
#define UDC_DWC3_CTLDEBUG					0xe000
#define UDC_DWC3_CTLDEBUG_LO					0xe000
#define UDC_DWC3_CTLDEBUG_HI					0xe004

/* USB Analyzer Trace register */
#define UDC_DWC3_ANALYZERTRACE					0xe008

/* USB Global Debug Queue/FIFO Space Available register */
#define UDC_DWC3_GDBGFIFOSPACE					0xc160
#define UDC_DWC3_GDBGFIFOSPACE_AVAILABLE_MASK			GENMASK(31, 16)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_MASK			GENMASK(8, 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TX			(0x0 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_RX			(0x1 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TXREQ			(0x2 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_RXREQ			(0x3 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_RXINFO			(0x4 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_PROTOCOL		(0x5 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_DESCFETCH		(0x6 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_WREVENT		(0x7 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_AUXEVENT		(0x8 << 5)
#define UDC_DWC3_GDBGFIFOSPACE_QUEUENUM_MASK			GENMASK(4, 0)

/* USB Global Debug LTSSM register */
#define UDC_DWC3_GDBGLTSSM					0xc164

/* Global Debug LNMCC Register */
#define UDC_DWC3_GDBGLNMCC					0xc168

/* Global Debug BMU Register */
#define UDC_DWC3_GDBGBMU					0xc16c

/* Global Debug LSP MUX Register - Device*/
#define UDC_DWC3_GDBGLSPMUX_DEV					0xc170
#define UDC_DWC3_GDBGLSPMUX_EPSELECT(n)				(((n) & 0xfU) << 4)

/* Global Debug LSP MUX Register - Host */
#define UDC_DWC3_GDBGLSPMUX_HST					0xc170

/* Global Debug LSP Register */
#define UDC_DWC3_GDBGLSP					0xc174

/* Global Debug Endpoint Information Register 0 */
#define UDC_DWC3_GDBGEPINFO0					0xc178

/* Global Debug Endpoint Information Register 1 */
#define UDC_DWC3_GDBGEPINFO1					0xc17c

/* U3 Root Hub Debug Register */
#define UDC_DWC3_BU3RHBDBG0					0xd800

/* USB Device Status register */
#define UDC_DWC3_DSTS						0xC70C
#define UDC_DWC3_DSTS_DCNRD					BIT(29)
#define UDC_DWC3_DSTS_SRE					BIT(28)
#define UDC_DWC3_DSTS_RSS					BIT(25)
#define UDC_DWC3_DSTS_SSS					BIT(24)
#define UDC_DWC3_DSTS_COREIDLE					BIT(23)
#define UDC_DWC3_DSTS_DEVCTRLHLT				BIT(22)
#define UDC_DWC3_DSTS_USBLNKST_MASK				GENMASK(21, 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_U0				(0x0 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_U1				(0x1 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_U2				(0x2 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_U3				(0x3 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_SS_DIS			(0x4 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_RX_DET			(0x5 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_SS_INACT			(0x6 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_POLL			(0x7 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_RECOV			(0x8 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_HRESET			(0x9 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_CMPLY			(0xa << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_LPBK			(0xb << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB3_RESET_RESUME		(0xf << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB2_ON_STATE			(0x0 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB2_SLEEP_STATE			(0x2 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB2_SUSPEND_STATE		(0x3 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB2_DISCONNECTED		(0x4 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB2_EARLY_SUSPEND		(0x5 << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB2_RESET			(0xe << 18)
#define UDC_DWC3_DSTS_USBLNKST_USB2_RESUME			(0xf << 18)
#define UDC_DWC3_DSTS_RXFIFOEMPTY				BIT(17)
#define UDC_DWC3_DSTS_SOFFN_MASK				GENMASK(16, 3)
#define UDC_DWC3_DSTS_CONNECTSPD_MASK				GENMASK(2, 0)
#define UDC_DWC3_DSTS_CONNECTSPD_HS				(0x0 << 0)
#define UDC_DWC3_DSTS_CONNECTSPD_FS				(0x1 << 0)
#define UDC_DWC3_DSTS_CONNECTSPD_SS				(0x4 << 0)

/* Device Generic Command and Parameter */
#define UDC_DWC3_DGCMDPAR					0xc710
#define UDC_DWC3_DGCMD						0xc714
#define UDC_DWC3_DGCMD_STATUS_MASK				GENMASK(15, 12)
#define UDC_DWC3_DGCMD_STATUS_ERR				(1 << 12)
#define UDC_DWC3_DGCMD_STATUS_OK				(0 << 12)
#define UDC_DWC3_DGCMD_ACT					BIT(10)
#define UDC_DWC3_DGCMD_IOC					BIT(8)
#define UDC_DWC3_DGCMD_MASK					GENMASK(7, 0)
/* EXITLATENCY command and parameters */
#define UDC_DWC3_DGCMD_EXITLATENCY				(2 << 0)
/* Other Commands and Parameters */
#define UDC_DWC3_DGCMD_LINKFUNCTION				(1 << 0)
#define UDC_DWC3_DGCMD_WAKENOTIFNUM				(3 << 0)
#define UDC_DWC3_DGCMD_FIFOFLUSHONE				(9 << 0)
/*
 * DGCMDPAR for FIFOFLUSHONE: bits[4:0] FIFO number, bit5 selects TX. Linux
 * core.h DWC3_DGCMDPAR_RX_FIFO (0 << 5) / DWC3_DGCMDPAR_TX_FIFO (1 << 5).
 * Without bit 5 the command is legal and reports success - it flushes
 * RxFIFO n instead, which is why RECOVER s1 returned rc=0 and left the
 * 16 bytes sitting in TxFIFO 2 (recov3 soak, 26 Oct, three attempts).
 */
#define UDC_DWC3_DGCMDPAR_FIFO_NUM(n)				((n) << 0)
#define UDC_DWC3_DGCMDPAR_RX_FIFO				(0 << 5)
#define UDC_DWC3_DGCMDPAR_TX_FIFO				(1 << 5)
#define UDC_DWC3_DGCMD_FIFOFLUSHALL				(10 << 0)
#define UDC_DWC3_DGCMD_ENDPOINTNRDY				(12 << 0)
#define UDC_DWC3_DGCMD_LOOPBACKTEST				(16 << 0)
#define UDC_DWC3_DGCMD_ROLEREQUEST				(6 << 0)

/* Hardware parameters */
#define UDC_DWC3_GHWPARAMS0					0xc140
#define UDC_DWC3_GHWPARAMS1					0xc144
#define UDC_DWC3_GHWPARAMS2					0xc148
#define UDC_DWC3_GHWPARAMS3					0xc14c
#define UDC_DWC3_GHWPARAMS4					0xc150
#define UDC_DWC3_GHWPARAMS5					0xc154
#define UDC_DWC3_GHWPARAMS6					0xc158
#define UDC_DWC3_GHWPARAMS6_USB3_HSPHY_INTERFACE		GENMASK(5, 4)
#define UDC_DWC3_GHWPARAMS7					0xc15c
#define UDC_DWC3_GHWPARAMS8					0xc600

/* Helper macros */
#define LO32(n)			((uint32_t)((uint64_t)(n) & 0xffffffff))
#define HI32(n)			((uint32_t)((uint64_t)(n) >> 32))

/*
 * One DMA transaction request passed from the CPU to the DWC3 core.
 *
 * This structure is described by the datasheet of DWC3 and shared between the hardware and
 * software driver. If the architecture involves cache, it must be flushed before accessing
 * this memory region.
 */
struct udc_dwc3_trb {
	uint32_t addr_lo;
	uint32_t addr_hi;
	uint32_t status;
	uint32_t ctrl;
} __packed __aligned(16);

/* Owner-callback slots: one per RTL UsbMgr (bit set in HW_IN_EP_MASK) */
#define UDC_DWC3_HW_OWNER_CB_MAX 4

/*
 * Controller configuration items that can remain in non-volatile memory
 */
struct udc_dwc3_config {
	DEVICE_MMIO_NAMED_ROM(base);
	/* USB endpoints data */
	struct udc_dwc3_ep_data *ep_data_in;
	struct udc_dwc3_ep_data *ep_data_out;
	/* Pointer to the DMA-accessible buffer of TRBs and its size */
	struct udc_dwc3_trb (*trb_buf_in)[CONFIG_UDC_DWC3_TRB_NUM];
	struct udc_dwc3_trb (*trb_buf_out)[CONFIG_UDC_DWC3_TRB_NUM];
	/* USB device configuration */
	int maximum_speed_idx;
	/* Pointers to event buffer fetched by DWC3 with DMA */
	volatile uint32_t *evt_buf;
	/* Data used by vendor-specific functions ("quirks") */
	const void *quirk_config;
	void *quirk_data;
	/* IRQ management functions */
	void (*irq_enable_func)(void);
	void (*irq_disable_func)(void);
	/* Number of hardware endpoint set for input or output */
	uint8_t num_in_eps;
	uint8_t num_out_eps;
};

/*
 * All data specific to one endpoint for use by the driver.
 */
struct udc_dwc3_ep_data {
	/* Allow to cast a pointer between ep_data and ep_cfg */
	struct udc_ep_config cfg;
	/* Endpoint number (physical address): the logical address is on ep_cfg */
	int epn;
	/* A work queue entry to process the buffers to submit on that endpoint */
	struct k_work work;
	/* Point back to the device for work queues */
	const struct device *dev;
	/* Buffer of pointers to net_buf, with index matching the position in the TRB buffers */
	struct net_buf *net_buf[CONFIG_UDC_DWC3_TRB_NUM];
	/* Buffer of TRB structures, with index matching the position in the net_buf buffers */
	struct udc_dwc3_trb *trb_buf;
	/* Index of the next TRB to receive data in the TRB ring, Link TRB excluded */
	uint32_t head;
	uint32_t tail;
	/* Total size sent from the device to the host for the ongoing transfer */
	uint32_t total;
	/* A flag to tell when the ring buffer is full */
	bool full;
	/*
	 * True while a DepStartXfer resource is live. Soft-IP starts once at
	 * ep_enable; when the ring runs dry under UVC the next UpdateXfer is
	 * silently dropped (LiteX OUT-RUNDRY), so re-arm must verify.
	 */
	bool xfer_active;
	/* Given by the hardware for use in endpoint commands */
	uint32_t xferrscidx;
	/*
	 * DEPXFERCFG ran for this endpoint since the last DEPSTARTCFG(2). The
	 * pool of transfer resources is finite (it fits every non-control
	 * endpoint exactly once); re-issuing DEPXFERCFG on a re-enable without
	 * a bus reset (SET_CONFIGURATION(0) then (1), sysfs deauthorize/
	 * authorize) drains it and later DEPCMDs fail. Linux allocates once
	 * per endpoint too (DWC3_EP_RESOURCE_ALLOCATED).
	 */
	bool xfer_rsc_allocated;
	/*
	 * Runtime handoff: the RTL (uvcmanager) owns the TRB ring and the
	 * DEPCMD doorbell of this endpoint. Set by lattice_usb23_ep_give_to_rtl,
	 * cleared by take_from_rtl or a UDC-side revoke (reset, disconnect,
	 * disable, host CLEAR_FEATURE(HALT)). While set, every CPU StartXfer,
	 * UpdateXfer, EndXfer, stall and buffer queue on this EP is refused.
	 */
	bool hw_owned;
	/*
	 * CSR base of the UsbMgr instance driving this endpoint (given by the
	 * video driver at give_to_rtl). Used to stop that manager's doorbell on
	 * a forced revoke without touching the other camera's manager.
	 */
	mm_reg_t hw_mgr_base;
	/* DEPEVTs seen while RTL-owned: counted only, never acted on */
	uint32_t hw_owned_evts;
	/* Refused CPU-side operations while RTL-owned (should stay 0) */
	uint32_t hw_owned_refused;
};

/*
 * Recovery paths may only touch CPU-managed endpoints. An RTL-owned endpoint in
 * the recover/poll masks would get UpdateXfer nudges on the video ring.
 * HW_IN_EP_MASK is Kconfig-gated on RTL_DOORBELL; IEBM builds have neither.
 */
#ifndef CONFIG_UDC_DWC3_HW_IN_EP_MASK
#define CONFIG_UDC_DWC3_HW_IN_EP_MASK 0
#endif
BUILD_ASSERT((CONFIG_UDC_DWC3_IN_RECOVER_EP_MASK & CONFIG_UDC_DWC3_HW_IN_EP_MASK) == 0,
	     "UDC_DWC3_IN_RECOVER_EP_MASK must not include RTL (HW_IN) endpoints");

/* Controller-level error events: counted, never fatal (see udc_dwc3_handle_event).
 * leave: an overflow was acked. The drain must stop so this thread can run
 * the rest of its pass and block. A printk in the handler refills the ring.
 */
static struct {
	uint32_t erratic;
	uint32_t overflow;
	uint32_t unknown;
	bool leave;
} udc_dwc3_evt_errors;

/*
 * Last raw events popped from the ring (ISR fast lane tags bit 31). Dumped
 * once on the first EVNTOVERFLOW to see what was flooding the ring.
 */
#define UDC_DWC3_EVT_TRACE_N 32U
static uint32_t udc_dwc3_evt_trace[UDC_DWC3_EVT_TRACE_N];
/* Per entry: uptime ms (low 16) << 16 | arbiter CMD_COUNT (low 16). The
 * command counter is ~98 % video UpdateXfers, so the entry at which it
 * stops advancing is the one that killed the stream. Also dumped by
 * PARK0 snapshots. EP0 DepCmds are traced as 0x4E00_0000 | epn<<16 |
 * cmd[15:0] (not a DEPEVT encoding: bit0=0, epn field 7:1 = 0). */
static uint32_t udc_dwc3_evt_trace_t[UDC_DWC3_EVT_TRACE_N];
static uint32_t udc_dwc3_evt_trace_idx;
static uint32_t udc_dwc3_evt_trace_total;
#define UDC_DWC3_EVT_TRACE_CMD_TAG 0x4E000000U

/* XIP (RAM is full): ~400 calls/s from the event thread, none from the
 * ISR under CONFIG_UDC_DWC3_RTL_DOORBELL. */
__attribute__((noinline, section(".text")))
static void udc_dwc3_evt_trace_add(uint32_t evt_raw, bool isr)
{
	udc_dwc3_evt_trace[udc_dwc3_evt_trace_idx] = evt_raw | (isr ? BIT(31) : 0U);
	udc_dwc3_evt_trace_t[udc_dwc3_evt_trace_idx] =
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
		/* DepCmdArbiter CMD_COUNT (UDC_DWC3_MBX_BASE + 0x10, defined below) */
		(k_uptime_get_32() << 16) |
		(sys_read32((mm_reg_t)0xb4008010U) & 0xffffU);
#else
		k_uptime_get_32() << 16;
#endif
	udc_dwc3_evt_trace_idx = (udc_dwc3_evt_trace_idx + 1U) % UDC_DWC3_EVT_TRACE_N;
	udc_dwc3_evt_trace_total++;
}

/*
 * Linux-style isoc: Soft-IP is programmed but held disabled until the first
 * XferNotReady supplies StartMicroFramNum (see __dwc3_gadget_start_isoc).
 */
static struct {
	bool pending;
	/* Set while a short 0x82 post owns the video restart. */
	uint8_t yield;
	uintptr_t softip_base;
	uint32_t trb_addr;
	uint32_t depcmd_addr;
	uint8_t ep_addr;
} udc_dwc3_isoc_arm;

/*
 * Data of each instance of the driver, that can be read and written to.
 *
 * Accessed via "udc_get_private(dev)".
 */
struct udc_dwc3_data {
	DEVICE_MMIO_NAMED_RAM(base);
	/* Index within trb where to queue new TRBs */
	uint32_t evt_next;
	/* Back-reference to parent */
	const struct device *dev;
	/* Bottom-half: drain event ring in thread context (UDC mutex) */
	struct k_sem evt_sem;
	struct k_thread evt_thread;
	k_thread_stack_t *evt_stack;
	/*
	 * Non-control transfer resources allocated for the current config.
	 * DEPSTARTCFG(rsc_idx=2) must run once when the first bulk/interrupt
	 * endpoint is enabled; without it StartXfer fails with no resource
	 * and the RTL UVC manager never gets a usable doorbell index.
	 */
	bool startcfg_nonctrl_done;
	/*
	 * Notified after the UDC revokes RTL ownership of an endpoint. One
	 * slot per UsbMgr instance (dual UVC = two video drivers); every
	 * registered callback is called and filters on the endpoint address.
	 */
	struct {
		void (*cb)(const struct device *dev, uint8_t ep_addr, const char *reason,
			   void *user);
		void *user;
	} hw_owner[UDC_DWC3_HW_OWNER_CB_MAX];
	/* Lattice-ref EP0: SETUP landed while DATA/STATUS was armed. */
	bool ep0_setup_pending;
	/* STATUS TRB is held until XferNotReady(STATUS). */
	bool ep0_status_nrd;
	bool ep0_data_inflight;
	uint8_t ep0_data_dir; /* 0 = EP0 OUT, 1 = EP0 IN */
	void (*iebm_complete_cb)(const struct device *dev, uint8_t ep_addr, void *user);
	void *iebm_complete_user;
	uint8_t iebm_complete_ep;
	/* Set by udc_dwc3_disable(): the next enable goes through
	 * DCTL.CSFTRST and the boot-time init again (bulk IN wedge). */
	bool core_reinit;
};

/*
 * True when EventDrain consumed this event in the fabric and already acked
 * its GEVNTCOUNT word, so the CPU must step its ring pointer over the slot
 * without dispatching it and without acking it a second time.
 *
 * Mirrors EventDrain.ackedHere() exactly: a DEPEVT (bit 0 clear) on the one
 * physical endpoint named in ACK_PHYS, excluding EP0, which EventDrain
 * forwards rather than consumes. ACK_PHYS is video only - the BulkRing
 * endpoints stay on the CPU's path, which is what the gadget layer needs.
 */
/*
 * A DEPEVT on the video endpoint, which this driver retires without
 * dispatching.
 *
 * Every handler reached from udc_dwc3_handle_event() for this endpoint
 * returns early anyway - udc_dwc3_on_bulk_in_not_ready() bails on
 * udc_dwc3_ep_is_hw_in(), udc_dwc3_on_isoc_xfer_not_ready() bails on
 * non-isoc - so skipping the call is semantically identical and costs one
 * GEVNTCOUNT write instead of a full dispatch.
 *
 * That difference is the whole problem. Measured 27 Oct 2026: with the video
 * endpoint's XferNotReady enabled and the CPU dispatching all ~2598 events/s,
 * the SRP loop dies on iteration 1 with "timeout reading 9 bytes" and
 * recover=0 - five times out of five, and not the 0x82 transmit wedge. The
 * dispatch is what the CPU cannot afford, not the retire.
 *
 * Unlike ACK_OWNED this keeps ONE writer on GEVNTCOUNT. Splitting the ack
 * between the fabric and the CPU is what broke EP0 ("missing buffer for SETUP
 * packet", "CTRL IN completion with no buffer"), and it needs no ring
 * sentinel and no pointer skew.
 */
static ALWAYS_INLINE bool udc_dwc3_evt_is_video(uint32_t evt)
{
	return (evt & 1U) == 0U &&
	       ((evt >> 1) & 0x1fU) == USB_ENGINE_ACK_PHYS_VIDEO;
}

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
/*
 * IEBM fast lane.
 *
 * Lattice-ref lsc_iebm_buf_int_handler() arms one IOC TRB per 16 KiB page
 * and hands the page back from the USB ISR. The Zephyr path was
 * udc_ep_enqueue -> sysworkq -> trb_bulk, then a 1 ms HWO poll to retire:
 * ~700 pages/s, 4 fps Y16. This lane keeps the TRB ring and the net_buf
 * bookkeeping but runs retire / push / UpdateXfer with interrupts locked,
 * straight from the DWC3 ISR when the head of the event ring is a video
 * DEPEVT. Non-video events still go to the event thread.
 *
 * DEPCMD is one shared engine. A CmdAct=1 command from thread context
 * (depcmd_ex / depcmd_reg) marks depcmd_active; the lane then defers its
 * UpdateXfer and the thread issues it when its own command completes.
 */
static struct {
	struct udc_dwc3_ep_data *ep;
	int (*refill)(const struct device *dev, void *user);
	void *user;
	volatile bool depcmd_active;
	volatile bool kick_pending;
	uint32_t isr_evts;
	uint32_t isr_calls;
	uint32_t retired;
	uint32_t pushed;
	uint32_t kicks;
	uint32_t kicks_deferred;
	uint32_t kick_spin_max;
	uint32_t kick_err;
	uint32_t starts;
	uint32_t last_start_slot;
	uint32_t last_start_idx;
	bool started;
	volatile bool work_pending;
	/* Cycle accounting (k_cycle_get_32, 75 MHz): where the per-page budget goes. */
	uint32_t n_service;
	uint32_t cyc_retire;
	uint32_t cyc_refill;
	uint32_t cyc_kick;
	uint32_t n_evt_thread;
	uint32_t cyc_evt_thread;
	/* Non-video DEPEVTs stolen off the HW ring in the ISR so a 256-slot
	 * video flood cannot overwrite ACM/EP0 completes.
	 */
	uint32_t swq[32];
	uint8_t swq_w;
	uint8_t swq_r;
	uint32_t swq_push;
	uint32_t swq_full;
} iebm_fast;

static int udc_dwc3_iebm_fast_service(const struct device *dev);

static ALWAYS_INLINE bool udc_dwc3_iebm_is_video_evt(uint32_t evt)
{
	const uint32_t epn = (uint32_t)iebm_fast.ep->epn;

	evt &= UDC_DWC3_EVT_MASK;
	return evt == UDC_DWC3_DEPEVT_XFERINPROGRESS(epn) ||
	       evt == UDC_DWC3_DEPEVT_XFERCOMPLETE(epn) ||
	       evt == UDC_DWC3_DEPEVT_XFERNOTREADY(epn);
}

static ALWAYS_INLINE bool iebm_swq_put(uint32_t evt)
{
	const uint8_t n = (uint8_t)((iebm_fast.swq_w + 1U) % 32U);

	if (n == iebm_fast.swq_r) {
		iebm_fast.swq_full++;
		return false;
	}
	iebm_fast.swq[iebm_fast.swq_w] = evt;
	iebm_fast.swq_w = n;
	iebm_fast.swq_push++;
	return true;
}

static ALWAYS_INLINE bool iebm_swq_get(uint32_t *evt)
{
	if (iebm_fast.swq_r == iebm_fast.swq_w) {
		return false;
	}
	*evt = iebm_fast.swq[iebm_fast.swq_r];
	iebm_fast.swq_r = (uint8_t)((iebm_fast.swq_r + 1U) % 32U);
	return true;
}
static uint32_t udc_dwc3_ring_data_hwo_mask(const struct udc_dwc3_ep_data *ep_data);
static void udc_dwc3_iebm_depcmd_enter(void);
static void udc_dwc3_iebm_depcmd_done(const struct device *dev);
#else
static inline void udc_dwc3_iebm_depcmd_enter(void)
{
}
static inline void udc_dwc3_iebm_depcmd_done(const struct device *dev)
{
	ARG_UNUSED(dev);
}
#endif

/*
 * Phase 0 / A2.6 health counters. Printed on a 5 s tick from the event thread.
 * Live soak of Spinex is not required to confirm page size: generated RTL
 * already uses 16 KiB pages (usbPageSize = 0x4000).
 */
static uint32_t udc_dwc3_health_cmd_n;
static uint32_t udc_dwc3_health_spin_sum;
static uint32_t udc_dwc3_health_spin_max;
static uint32_t udc_dwc3_health_halt_to;
static uint32_t udc_dwc3_health_setup_pending;
static uint8_t udc_dwc3_last_setup[8];
static uint32_t udc_dwc3_health_ep0_rst;
/*
 * GDBGFIFOSPACE is a select-then-read register and the Soft-IP DepCmdArbiter
 * probes it too (DepCmdArbiter.scala FIFO_SEL/FIFO_RD, present in chn82arm).
 * Nothing arbitrates between the two masters: a CPU select landing between
 * the arbiter's two accesses makes the arbiter read some other FIFO and then
 * decide the video doorbell hold - and the bulkMiss EndXfer recovery - from
 * that value. This counts the races the CPU side can detect and is the proxy
 * for how often the arbiter's own probe was corrupted.
 */
static uint32_t udc_dwc3_health_fifo_sel_race;
/*
 * Why a short 0x82 post did not arm the video yield, and why a restart found
 * no HWO slot. Without these, a soak with zero "dwc3: isoc restart" lines
 * says nothing about which gate rejected the post.
 */
static uint16_t udc_dwc3_yield_rej_gate;
static uint16_t udc_dwc3_yield_rej_hwo;
static uint16_t udc_dwc3_yield_rej_rsc;
static uint16_t udc_dwc3_yield_armed;
static uint16_t udc_dwc3_isoc_noslot;
/* DEPXFERCFG re-allocations allowed across this connection (s5). The resource
 * pool does not refill without a bus reset, so the ladder stops asking for one
 * after this many recoveries and s5 degrades to DEPCFG(INIT) alone. */
#define UDC_DWC3_WEDGE_RSC_MAX 4U
static uint16_t udc_dwc3_wedge_recover_n;
static int64_t udc_dwc3_health_last_ms;
static const struct device *udc_dwc3_health_dev;


/* 2 ms backstop after connect only. 2 ms from thread start collides with
 * EP0 DEPCMD and the host sees SETUP-address -71.
 */
static bool udc_dwc3_evt_fast;

/*
 * Diagnosis for the mask-set "lost wakeup": 159 in one 3.5 h run, every one
 * with EVNTINTRPTMASK still set. With CONFIG_UDC_DWC3_RTL_DOORBELL=y the ISR
 * fast lane is compiled out and the unmask at the foot of the drain loop runs
 * on every reachable exit, so no path here can leave the mask set. Count ISR
 * entries so the warning can say whether the ISR fired at all between the
 * unmask and the backstop timeout; if it did not, the mask was set by
 * something other than this driver.
 */
static uint32_t udc_dwc3_evt_isr_n;

/* One DEPEVT to ignore: the XferComplete that EndXfer posts for a restart.
 * The buffer stays on the ring so the following StartXfer can resend it. */
static uint8_t udc_dwc3_restart_skip_ep;
static uint32_t udc_dwc3_ulst_n;

/* ACM 0x01 / 0x82: last retired DEPCMD words + event vs retire counts. */
#define UDC_DWC3_ACM_TRACE_N 2U /* rs17e: 4 -> 2 for RAM */
static struct {
	uint8_t ep;
	uint8_t kind;
	uint8_t sts;
	uint32_t result;
} udc_dwc3_acm_cmd[UDC_DWC3_ACM_TRACE_N];
static uint8_t udc_dwc3_acm_cmd_w;
static uint32_t udc_dwc3_acm_cmd_n;
static uint32_t udc_dwc3_acm_cmd_err;
static uint32_t udc_dwc3_acm_xfer_evt[2];
static uint32_t udc_dwc3_acm_xfer_ret[2];

static uint32_t udc_dwc3_ring_data_hwo_mask(const struct udc_dwc3_ep_data *ep_data);

static int udc_dwc3_acm_slot(uint8_t addr)
{
	if (addr == 0x01U) {
		return 0;
	}
	if (addr == 0x82U) {
		return 1;
	}
	return -1;
}

static void udc_dwc3_acm_note_cmd(uint8_t addr, uint32_t cmd, uint32_t result)
{
	const int slot = udc_dwc3_acm_slot(addr);
	const uint8_t kind = (uint8_t)(cmd & 0xfU);
	const uint8_t sts =
		(uint8_t)((result & UDC_DWC3_DEPCMD_STATUS_MASK) >> 12);
	uint8_t i;

	if (slot < 0) {
		return;
	}
	i = udc_dwc3_acm_cmd_w;
	udc_dwc3_acm_cmd[i].ep = addr;
	udc_dwc3_acm_cmd[i].kind = kind;
	udc_dwc3_acm_cmd[i].sts = sts;
	udc_dwc3_acm_cmd[i].result = result;
	udc_dwc3_acm_cmd_w = (uint8_t)((i + 1U) % UDC_DWC3_ACM_TRACE_N);
	udc_dwc3_acm_cmd_n++;
	if (sts != 0U) {
		udc_dwc3_acm_cmd_err++;
		DWC3_TRACE("dwc3: ACM CMDSTATUS ep=0x%02x kind=%u sts=%u result=0x%08x\n",
		       addr, kind, sts, result);
	}
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
/* rs16c: HALT park accounting (see udc_dwc3_in_vid_park_n). */
__attribute__((noinline, section(".text")))
static void udc_dwc3_park_stats_print(void)
{
	extern uint32_t udc_dwc3_in_vid_park_n;
	extern uint32_t udc_dwc3_in_vid_park_sum_us;
	extern uint32_t udc_dwc3_in_vid_park_max_us;
	extern uint32_t udc_dwc3_in_vid_acq_n[3];

	extern uint32_t udc_dwc3_ring_park_mode;
	extern uint32_t udc_dwc3_ring_rel_isr;
	extern uint32_t udc_dwc3_ring_rel_isr_n;
	extern uint32_t udc_dwc3_in_vid_rpark_sum_us;
	extern uint32_t udc_dwc3_in_vid_rpark_max_us;
	extern uint32_t udc_dwc3_ring_sync_us;
	extern uint32_t udc_dwc3_ring_sync_ok;
	extern uint32_t udc_dwc3_ring_sync_to;
	extern uint16_t udc_dwc3_in_vid_rpark_h[6];

	/* rph bins (ring parks, from HALT_ACK to release): <300 <500 <700
	 * <1000 <2000 >=2000 us. The eng03 ring holds ~700 us of video. */
	DWC3_STATS(" park=%u/%uus/%uus acq84=%u acq82=%u acqcpu=%u rpm=%u relisr=%u/%u rpark=%uus/%uus sync=%u/%u/%u rph=%u/%u/%u/%u/%u/%u",
	       udc_dwc3_in_vid_park_n, udc_dwc3_in_vid_park_sum_us,
	       udc_dwc3_in_vid_park_max_us, udc_dwc3_in_vid_acq_n[0],
	       udc_dwc3_in_vid_acq_n[1], udc_dwc3_in_vid_acq_n[2],
	       udc_dwc3_ring_park_mode, udc_dwc3_ring_rel_isr,
	       udc_dwc3_ring_rel_isr_n, udc_dwc3_in_vid_rpark_sum_us,
	       udc_dwc3_in_vid_rpark_max_us, udc_dwc3_ring_sync_us,
	       udc_dwc3_ring_sync_ok, udc_dwc3_ring_sync_to,
	       udc_dwc3_in_vid_rpark_h[0], udc_dwc3_in_vid_rpark_h[1],
	       udc_dwc3_in_vid_rpark_h[2], udc_dwc3_in_vid_rpark_h[3],
	       udc_dwc3_in_vid_rpark_h[4], udc_dwc3_in_vid_rpark_h[5]);
}
#endif

static void udc_dwc3_acm_health_dump(void)
{
	const struct device *dev = udc_dwc3_health_dev;
	static const uint8_t eps[] = { 0x01U, 0x82U };
	int i;

	DWC3_STATS("ACM cmd_n=%u cmd_err=%u last:",
	       udc_dwc3_acm_cmd_n, udc_dwc3_acm_cmd_err);
	for (i = 0; i < (int)UDC_DWC3_ACM_TRACE_N; i++) {
		const uint8_t idx =
			(uint8_t)((udc_dwc3_acm_cmd_w + (uint8_t)i) % UDC_DWC3_ACM_TRACE_N);
		const uint8_t ep = udc_dwc3_acm_cmd[idx].ep;

		if (ep != 0U) {
			DWC3_STATS(" 0x%02x/%u/%u/0x%08x", ep,
			       udc_dwc3_acm_cmd[idx].kind,
			       udc_dwc3_acm_cmd[idx].sts,
			       udc_dwc3_acm_cmd[idx].result);
		}
	}
	DWC3_STATS(" evt01=%u ret01=%u evt82=%u ret82=%u\n",
	       udc_dwc3_acm_xfer_evt[0], udc_dwc3_acm_xfer_ret[0],
	       udc_dwc3_acm_xfer_evt[1], udc_dwc3_acm_xfer_ret[1]);
	if (dev == NULL) {
		return;
	}
	DWC3_STATS("ACM ring:");
	for (i = 0; i < 2; i++) {
		struct udc_dwc3_ep_data *const ep =
			(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, eps[i]);
		uint32_t nb = 0U;
		uint32_t t;

		if (ep == NULL) {
			continue;
		}
		for (t = 0U; t < CONFIG_UDC_DWC3_TRB_NUM - 1U; t++) {
			if (ep->net_buf[t] != NULL) {
				nb++;
			}
		}
		DWC3_STATS(" 0x%02x:xa=%u idx=%u hd=%u tl=%u f=%u hwo=0x%x nb=%u",
		       ep->cfg.addr, ep->xfer_active, ep->xferrscidx,
		       ep->head, ep->tail, ep->full,
		       udc_dwc3_ring_data_hwo_mask(ep), nb);
	}
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
	{
		extern uint32_t udc_dwc3_in_vid_settle_to;
		extern uint32_t udc_dwc3_in_vid_settle_max;
		extern uint32_t udc_dwc3_in_vid_settle_sts;
		extern uint32_t udc_dwc3_cpu_hold_us;
		extern uint32_t udc_dwc3_cpu_hold_n;
		extern uint32_t udc_dwc3_cpu_hold_max;
		extern uint32_t udc_dwc3_cpu_hold_to;
		extern uint32_t udc_dwc3_cpu_hold_en;
		extern uint32_t udc_dwc3_in_hold_cap_us;
		extern uint32_t udc_dwc3_open_hold_n;
		extern uint32_t udc_dwc3_open_hold_max_ms;
		extern uint32_t udc_dwc3_open_hold_sum_ms;

		DWC3_STATS(" settle_to=%u settle_max=%uus settle_sts=0x%x cpuhold=%u/%uus/%uus to=%u en=%u cap=%u open=%u/%ums/%ums",
		       udc_dwc3_in_vid_settle_to,
		       (uint32_t)((uint64_t)udc_dwc3_in_vid_settle_max * 1000000U /
				  sys_clock_hw_cycles_per_sec()),
		       udc_dwc3_in_vid_settle_sts,
		       udc_dwc3_cpu_hold_n,
		       (uint32_t)((uint64_t)udc_dwc3_cpu_hold_max * 1000000U /
				  sys_clock_hw_cycles_per_sec()),
		       udc_dwc3_cpu_hold_us, udc_dwc3_cpu_hold_to,
		       udc_dwc3_cpu_hold_en, udc_dwc3_in_hold_cap_us,
		       udc_dwc3_open_hold_n, udc_dwc3_open_hold_max_ms,
		       udc_dwc3_open_hold_sum_ms);
		udc_dwc3_park_stats_print();
	}
#endif
	DWC3_STATS("\n");
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
static void udc_dwc3_vid_gap_probe(void);
static void udc_dwc3_open_hold_dtr(uint8_t dtr);
#endif

void udc_dwc3_health_print(void)
{
	const uint32_t n = udc_dwc3_health_cmd_n;
	const uint32_t mean = n ? (udc_dwc3_health_spin_sum / n) : 0U;

	DWC3_STATS("DWC3HEALTH cmd=%u spin_mean=%u spin_max=%u halt_to=%u "
	       "setup_pend=%u ep0_rst=%u ovf=%u unk=%u ulst=%u lnk=%u\n",
	       n, mean, udc_dwc3_health_spin_max, udc_dwc3_health_halt_to,
	       udc_dwc3_health_setup_pending, udc_dwc3_health_ep0_rst,
	       udc_dwc3_evt_errors.overflow, udc_dwc3_evt_errors.unknown,
	       udc_dwc3_ulst_n,
	       (uint32_t)((sys_read32(0xb0000000u + UDC_DWC3_DSTS) &
			   UDC_DWC3_DSTS_USBLNKST_MASK) >> 18));
	udc_dwc3_acm_health_dump();
	udc_dwc3_engine_dump();
	DWC3_STATS("ep0: last SETUP %02x %02x %02x %02x %02x %02x %02x %02x\n",
	       udc_dwc3_last_setup[0], udc_dwc3_last_setup[1],
	       udc_dwc3_last_setup[2], udc_dwc3_last_setup[3],
	       udc_dwc3_last_setup[4], udc_dwc3_last_setup[5],
	       udc_dwc3_last_setup[6], udc_dwc3_last_setup[7]);
	DWC3_STATS("uvcmgr: sts=0x%x bytes=%u\n",
	       sys_read32(0xb4000000u + 0x10u), sys_read32(0xb4000000u + 0x18u));
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
	udc_dwc3_vid_gap_probe();
#endif
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
void udc_dwc3_engine_reprime_acm(const struct device *dev)
{
	/*
	 * Do not rewrite in-flight CPU TRBs. BulkRing LST=1 + UpdateXfer on
	 * an already-armed 0x01 slot races the core and never completes.
	 * Existing ACM TRBs stay CPU-owned; new enqueues kick via RTL.
	 */
	ARG_UNUSED(dev);
	DWC3_TRACE("engine: reprime skip (keep armed ACM TRBs)\n");
}
#endif

/*
 * Phase 0 park dump: two snapshots 100 ms apart decide whether TX DMA
 * (AR) stopped, AXI reads stalled, or the TRB ring is inconsistent.
 * usbPiped_* counters live only when Soft-IP debug_regs is wired; CMD_COUNT
 * and GDBG* are always on the hard IP / mailbox.
 */
#define UDC_DWC3_GDBGLSPMUX_EPSELECT_PHYS(epn)	UDC_DWC3_GDBGLSPMUX_EPSELECT(epn)

/* Keep diagnostics in XIP: udc_dwc3.c text is relocated into the 64 KiB
 * SRAM and that region is nearly full. */
#define UDC_DWC3_XIP __attribute__((noinline, section(".text")))

/*
 * GDBGFIFOSPACE space-available is in MDWIDTH words, not bytes. MDWIDTH is 64
 * on this core - GTXFIFOSIZ POR 0x42 = 66 words for a 512-byte EP0, and the
 * rebalance table below calls 384 words 3 KiB - so one word is 8 bytes. Linux
 * converts the same field with "val * mdwidth >> 3" in dwc3 debugfs.
 *
 * tx2 = 515 against a 517-word FIFO is therefore 2 words = 16 bytes of FIFO
 * in use, which holds a whole 12-byte status. It is not a missing tail. The
 * 16-byte pad (2 words) and 8-byte slice (1 word) runs delivered their full
 * payload into the FIFO as well.
 */
#define UDC_DWC3_FIFO_WORD_BYTES 8U
#define UDC_DWC3_FIFO_AVAIL_UNKNOWN UINT32_MAX
/* POR GTXFIFOSIZ depth for FIFO1..5. DepCmdArbiter.scala hardcodes the same
 * 517 as its fifoEmptyLevel, so udc_dwc3_txfifo_por has to stay 1 for its
 * probe to mean anything. Core init warns if GTXFIFOSIZ disagrees. */
#define UDC_DWC3_TXFIFO_EMPTY_WORDS 517U

/*
 * The select field reads back, so a clobbered probe is detectable. Retry
 * until the read-back matches and tell the caller when it never did: a
 * caller that reads UDC_DWC3_FIFO_AVAIL_UNKNOWN as "empty" repeats the
 * arbiter's own mistake. This does not protect the arbiter's probe - only
 * keeping the CPU off this register does that.
 */
UDC_DWC3_XIP static uint32_t udc_dwc3_dbg_fifo_avail(const mm_reg_t base, uint32_t fifo_num,
					uint32_t qtype)
{
	const uint32_t sel = (fifo_num & 0x1fU) | qtype;

	for (uint32_t i = 0U; i < 4U; i++) {
		uint32_t reg;

		sys_write32(sel, base + UDC_DWC3_GDBGFIFOSPACE);
		reg = sys_read32(base + UDC_DWC3_GDBGFIFOSPACE);
		if ((reg & (UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_MASK |
			    UDC_DWC3_GDBGFIFOSPACE_QUEUENUM_MASK)) == sel) {
			return FIELD_GET(UDC_DWC3_GDBGFIFOSPACE_AVAILABLE_MASK, reg);
		}
		udc_dwc3_health_fifo_sel_race++;
	}
	return UDC_DWC3_FIFO_AVAIL_UNKNOWN;
}

/* TX FIFO behind an IN endpoint; the endpoint number unless remapped. */
UDC_DWC3_XIP static uint32_t udc_dwc3_tx_fifo_num(uint8_t ep_addr)
{
	const uint32_t n = ep_addr & 0x7fU;

	if (IS_ENABLED(CONFIG_UDC_DWC3_SIX_IN_EP_FIFO_MAP)) {
		if (n == 6U) {
			return 1U;
		}
		if (n == 1U) {
			return 2U;
		}
	}
	return n;
}

/* TxFIFO depth in MDWIDTH words, straight from GTXFIFOSIZ. The empty level is
 * this value; do not hardcode it. */
UDC_DWC3_XIP static uint32_t udc_dwc3_txfifo_dep(const mm_reg_t base, uint32_t n)
{
	return FIELD_GET(UDC_DWC3_GTXFIFOSIZ_TXFDEP_MASK,
			 sys_read32(base + UDC_DWC3_GTXFIFOSIZ(n)));
}

/*
 * Device generic command: DGCMDPAR, then DGCMD with CMDACT, poll until it
 * clears. Same shape as Linux dwc3_send_gadget_generic_command(), including
 * the 500-iteration bound. Nothing in this driver issued a DGCMD before.
 */
UDC_DWC3_XIP static int udc_dwc3_dgcmd(const mm_reg_t base, uint32_t cmd, uint32_t param)
{
	sys_write32(param, base + UDC_DWC3_DGCMDPAR);
	sys_write32(cmd | UDC_DWC3_DGCMD_ACT, base + UDC_DWC3_DGCMD);

	for (uint32_t i = 0U; i < 500U; i++) {
		const uint32_t reg = sys_read32(base + UDC_DWC3_DGCMD);

		if ((reg & UDC_DWC3_DGCMD_ACT) == 0U) {
			return ((reg & UDC_DWC3_DGCMD_STATUS_MASK) ==
				UDC_DWC3_DGCMD_STATUS_OK) ? 0 : -EIO;
		}
	}
	return -ETIMEDOUT;
}

UDC_DWC3_XIP static void udc_dwc3_dbg_epinfo(const mm_reg_t base, uint32_t epn,
				uint32_t *info0, uint32_t *info1)
{
	sys_write32(UDC_DWC3_GDBGLSPMUX_EPSELECT_PHYS(epn),
		    base + UDC_DWC3_GDBGLSPMUX_DEV);
	*info0 = sys_read32(base + UDC_DWC3_GDBGEPINFO0);
	*info1 = sys_read32(base + UDC_DWC3_GDBGEPINFO1);
}

static void udc_dwc3_park_snapshot(const struct device *const dev, const char *tag);
static void udc_dwc3_wedge_pump(const struct device *const dev);
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
static void udc_dwc3_gap_put(const struct device *const dev, uint8_t tag, uint8_t mark);
static void udc_dwc3_gap_dump(void);
#endif
static void udc_dwc3_rateprobe_print(void);

/* Force the TRB write onto the CPU→SRAM path before a mailbox DEPCMD. */
static void udc_dwc3_trb_fence(volatile struct udc_dwc3_trb *const trb)
{
	volatile uint32_t sink;

	if (trb == NULL) {
		return;
	}
	sink = trb->addr_lo;
	sink += trb->status;
	sink += trb->ctrl;
	ARG_UNUSED(sink);
}

/*
 * After hard-IP DMA into an OUT net_buf, pull the payload onto the CPU
 * path before the class stack (ACM / srp_push_byte) reads it. Same class
 * of same-master race as trb_fence, but on the data buffer.
 */
static void udc_dwc3_out_data_fence(const struct net_buf *const buf)
{
	volatile uint32_t sink = 0;
	const volatile uint8_t *p;
	size_t n;
	size_t i;

	if (buf == NULL || buf->data == NULL || buf->len == 0U) {
		return;
	}
	p = buf->data;
	n = buf->len;
	if (n <= 256U) {
		for (i = 0; i < n; i++) {
			sink += p[i];
		}
	} else {
		sink += p[0];
		sink += p[n / 2U];
		sink += p[n - 1U];
		for (i = 0; i < n; i += 16U) {
			sink += p[i];
		}
	}
	ARG_UNUSED(sink);
}

/*
 * Indexes matching the "device-speed" devicetree property values.
 */
enum {
	UDC_DWC3_SPEED_IDX_FULL_SPEED = 1,
	UDC_DWC3_SPEED_IDX_HIGH_SPEED = 2,
	UDC_DWC3_SPEED_IDX_SUPER_SPEED = 3,
};

/*
 * Vendor quirks
 *
 * Definition of vendor-specific functions that can be overwritten on a per-SoC basis.
 */

struct udc_dwc3_vendor_quirks {
	int (*preinit)(const struct device *const dev);
	int (*init)(const struct device *const dev);
	int (*enable)(const struct device *const dev);
	int (*disable)(const struct device *const dev);
	int (*shutdown)(const struct device *const dev);
};

/* Helper for accessing vendor quirks */
#define UDC_DWC3_QUIRK_CFG(dev)  (((const struct udc_dwc3_config *)(dev->config))->quirk_config)
#define UDC_DWC3_QUIRK_DATA(dev) (((const struct udc_dwc3_config *)(dev->config))->quirk_data)

#if DT_HAS_COMPAT_STATUS_OKAY(lattice_usb23)
#include "udc_dwc3_lattice_usb23.h"
#endif

/* Wrapper functions that fallback to returning 0 if no quirk is needed */
#define UDC_DWC3_QUIRK_FUNC_DEFINE(fn)						\
	static inline int udc_dwc3_quirk_##fn(const struct device *const dev)	\
	{									\
		if (udc_dwc3_vendor_quirks.fn != NULL) {			\
			return udc_dwc3_vendor_quirks.fn(dev);			\
		}								\
										\
		return 0;							\
	}

UDC_DWC3_QUIRK_FUNC_DEFINE(preinit);
UDC_DWC3_QUIRK_FUNC_DEFINE(init);
UDC_DWC3_QUIRK_FUNC_DEFINE(enable);
UDC_DWC3_QUIRK_FUNC_DEFINE(disable);
UDC_DWC3_QUIRK_FUNC_DEFINE(shutdown);

#define DEV_CFG(dev) ((const struct udc_dwc3_config *)(dev->config))
#define DEV_DATA(dev) ((struct udc_dwc3_data *)udc_get_private(dev))

/*
 * Re-synchronise the DWC3 event ring after the fabric hands it back.
 *
 * This is the fix for the EVT_OWN handoff. While EVT_OWN=1, EventDrain acks
 * GEVNTCOUNT for *every* event it snoops, including the DEVT/EP0 events it
 * forwards to the CPU through the FWD FIFO. The CPU receives those by
 * FWD_POP, not by reading the ring, so it never advances priv->evt_next for
 * them - while the controller's internal write pointer keeps moving. The two
 * indices drift apart for as long as the fabric owns the ring.
 *
 * Nothing notices until EVT_OWN drops to 0. The CPU then resumes reading
 * evt_buf[evt_next], which now points at a slot written long ago and already
 * handled, and keeps consuming GEVNTCOUNT with stale data. That is the
 * permanent EP0 stall measured on zephyr_closed1 (uvcvideo "Failed to set UVC
 * probe control" -71 then -110 every 5.12 s, firmware console silent, no
 * EVT_OVF - a silent stall, not an overflow).
 *
 * Re-writing GEVNTADR resets the controller's internal write pointer to the
 * base of the buffer, which is the only documented way to get the two indices
 * back into agreement; there is no register that exposes the write pointer,
 * and EventDrain's evtCount/ownedCount outputs are tied to 0 in the RTL. The
 * interrupt is masked across the reprogram via GEVNTSIZ bit 31, the same way
 * the event thread already masks it.
 *
 * Events in flight at the handoff are discarded deliberately: they cannot be
 * attributed to either owner. That is safe on this edge and only on this
 * edge - see the call site for why 0->1 needs nothing.
 */
UDC_DWC3_XIP void udc_dwc3_evt_ring_resync(const char *why)
{
	const struct device *const dev = udc_dwc3_health_dev;
	const struct udc_dwc3_config *cfg;
	struct udc_dwc3_data *priv;
	mm_reg_t base;
	uint32_t siz;

	if (dev == NULL) {
		return;
	}
	cfg = dev->config;
	priv = udc_get_private(dev);
	base = DEVICE_MMIO_NAMED_GET(dev, base);
	siz = CONFIG_UDC_DWC3_EVENTS_NUM * sizeof(uint32_t);

	printk("dwc3: evt resync (%s) evc=%u next=%u\n", why,
	       sys_read32(base + UDC_DWC3_GEVNTCOUNT(0)), priv->evt_next);

	sys_write32(siz | UDC_DWC3_GEVNTSIZ_EVNTINTRPTMASK,
		    base + UDC_DWC3_GEVNTSIZ(0));
	memset((void *)cfg->evt_buf, 0, siz);
	sys_write32(HI32((uintptr_t)cfg->evt_buf), base + UDC_DWC3_GEVNTADR_HI(0));
	sys_write32(LO32((uintptr_t)cfg->evt_buf), base + UDC_DWC3_GEVNTADR_LO(0));
	sys_write32(siz, base + UDC_DWC3_GEVNTSIZ(0));
	sys_write32(0, base + UDC_DWC3_GEVNTCOUNT(0));
	priv->evt_next = 0U;
}

static int udc_dwc3_set_address(const struct device *const dev, const uint8_t addr);

/* Shut down the controller completely  */
static int udc_dwc3_shutdown(const struct device *const dev)
{
	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_OUT)) {
		LOG_ERR("Failed to disable control endpoint");
		return -EIO;
	}

	if (udc_ep_disable_internal(dev, USB_CONTROL_EP_IN)) {
		LOG_ERR("Failed to disable control endpoint");
		return -EIO;
	}

	return 0;
}

static void udc_dwc3_lock(const struct device *const dev)
{
	udc_lock_internal(dev, K_FOREVER);
}

static void udc_dwc3_unlock(const struct device *const dev)
{
	udc_unlock_internal(dev);
}

/*
 * Ring buffer
 *
 * Helpers to operate the TRB and event ring buffers, shared with the hardware.
 */

/* Increment the counter position "nump" of the TRBs/event ring buffer) */
void udc_dwc3_ring_inc(uint32_t *const nump, const uint32_t size)
{
	uint32_t num = *nump + 1;

	*nump = (num >= size) ? 0 : num;
}

__ramfunc static void udc_dwc3_push_trb(const struct device *const dev,
			      struct udc_dwc3_ep_data *const ep_data,
			      struct net_buf *const buf, const uint32_t ctrl)
{
	volatile struct udc_dwc3_trb *const trb = &ep_data->trb_buf[ep_data->head];

	/* If the next TRB in the chain is still owned by the hardware, need
	 * to retry later when more resources become available.
	 */
	__ASSERT_NO_MSG(!ep_data->full);

	/* Associate an active buffer and a TRB together */
	ep_data->net_buf[ep_data->head] = buf;

	/* TRB# with one more chunk of data */
	trb->addr_lo = LO32((uintptr_t)buf->data);
	trb->addr_hi = HI32((uintptr_t)buf->data);
	trb->status = USB_EP_DIR_IS_IN(ep_data->cfg.addr) ? buf->len : buf->size;
	trb->ctrl = ctrl;
	udc_dwc3_trb_fence(trb);

	LOG_DBG("PUSH %u buf %p, data %p, size %u",
		ep_data->head, (void *)buf, (void *)buf->data, buf->size);

	/* Shift the head */
	udc_dwc3_ring_inc(&ep_data->head, CONFIG_UDC_DWC3_TRB_NUM - 1);

	/* If the head touches the tail after we add something, we are full */
	ep_data->full = (ep_data->head == ep_data->tail);
}

__ramfunc static struct net_buf *udc_dwc3_pop_trb(const struct device *const dev,
					struct udc_dwc3_ep_data *const ep_data)
{
	struct net_buf *const buf = ep_data->net_buf[ep_data->tail];

	/*
	 * Spurious DEPEVTs under Soft-IP UVC must not advance the ring.
	 * Advancing on an empty slot permanently desyncs ACM IN (host sees
	 * prompt timeout → Write timeout → xHCI death).
	 */
	if (buf == NULL) {
		LOG_WRN("pop: empty TRB ep=0x%02x tail=%u (ignored)",
			ep_data->cfg.addr, ep_data->tail);
		return NULL;
	}

	/* Clear the last TRB */
	ep_data->net_buf[ep_data->tail] = NULL;

	/* Move to the next position in the ring buffer */
	udc_dwc3_ring_inc(&ep_data->tail, CONFIG_UDC_DWC3_TRB_NUM - 1);

	LOG_DBG("POP %u EP 0x%02x, buf %p, data %p",
		ep_data->tail, ep_data->cfg.addr, (void *)buf, (void *)buf->data);

	/* If we just pulled a TRB, we know we made one hole and we are not full anymore */
	ep_data->full = false;

	return buf;
}

/*
 * Commands
 *
 * The DEPCMD register acts as a command interface, where a command number
 * is written along with parameters, an action is performed and a CMDACT bit
 * is reset whenever the command completes.
 */

#if CONFIG_UDC_DWC3_HW_IN_EP_MASK != 0
#define UDC_DWC3_UVCMGR_CONTROL_STATUS			0x0010U
#endif

#if CONFIG_UDC_DWC3_HW_IN_EP_MASK != 0 && !defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
/*
 * The DEPCMD engine is shared across all endpoints, and on Soft-IP it has two
 * masters: this driver, and the uvcmanager RTL which rings DepUpdateXfer
 * directly into DEPCMD(hw_ep) for every video TRB (~40k/s at 60 fps). There
 * is no arbiter; overlapping commands are dropped or jam CMDACT (observed:
 * CDC-RAW IN park + frozen video + "DEPCMD never completed" storms).
 *
 * Waiting for CMDACT idle alone is not enough — the RTL can still ring while
 * our command is executing (soak: 3/10 pass then bulk+video die together).
 * Gating CONTINUE only shrank the window (7/10) since it races the FSM.
 *
 * The RTL now provides a real arbitration handshake: setting HALT_DOORBELL
 * makes the TRB FSM finish any in-flight doorbell, then park; it asserts
 * HALT_ACK, which hardware-guarantees no DEPCMD writes from the uvcmanager
 * until HALT_DOORBELL is cleared. Video data keeps flowing into the FIFO;
 * only the doorbell is deferred, so this is not a stream stop / UVC quiet.
 */
/*
 * Every UsbMgr instance in the Soft-IP (one per camera / video IN endpoint).
 * They all ring the same DEPCMD engine, so the halt handshake must park every
 * manager that is currently enabled, not only the first one.
 */
#define UDC_DWC3_UVCMGR_BASE_ENTRY(node) ((mm_reg_t)DT_REG_ADDR_BY_NAME(node, base)),
static const mm_reg_t udc_dwc3_uvcmgr_bases[] = {
#if DT_HAS_COMPAT_STATUS_OKAY(tinyvision_uvcmanager)
	DT_FOREACH_STATUS_OKAY(tinyvision_uvcmanager, UDC_DWC3_UVCMGR_BASE_ENTRY)
#else
	(mm_reg_t)0xb4000000U,
#endif
};
#define UDC_DWC3_UVCMGR_NUM ARRAY_SIZE(udc_dwc3_uvcmgr_bases)
BUILD_ASSERT(ARRAY_SIZE(udc_dwc3_uvcmgr_bases) <= 32, "uvcmanager pause mask is 32 bits");
#define UDC_DWC3_UVCMGR_CONTROL_ENABLE			BIT(0)
#define UDC_DWC3_UVCMGR_CONTROL_HALT_DOORBELL		BIT(15)
#define UDC_DWC3_UVCMGR_CONTROL_HALT_ACK		BIT(16)

/* Nesting depth of the halt request. Tracked CPU-side (not via the register
 * bit): CONTROL_STATUS is RMW'd by other code without our lock, so a stale
 * write-back could re-assert bit 15; if we treated a set bit as "outer
 * holder", one stale write would make every later pause a no-op and park the
 * uvcmanager doorbell forever (observed: sts=0x1c005, video dead at start).
 * Only touched with interrupts locked.
 */
static uint32_t udc_dwc3_uvcmgr_halt_depth;
/* Bit i set: udc_dwc3_uvcmgr_bases[i] was halted by the outermost pause. */
static uint32_t udc_dwc3_uvcmgr_paused_mask;

/*
 * Halt-ack wait under irq_lock. With narrow Soft-IP ack (IDLE/WAIT_US only),
 * 50 µs almost never saw HALT_ACK at 1080p60. Widened Soft-IP ack (ack except
 * active DEPCMD) should succeed quickly; keep 200 µs as a bound while TRB
 * RAM states finish before DEPCMD.
 */
#define UDC_DWC3_UVCMGR_HALT_TIMEOUT_US 500U

/*
 * Pause Soft-IP DEPCMD doorbell. Return codes (irq locked):
 *  1 — haltAck observed (Soft-IP DEPCMD silent; safe to issue CPU DepCmd)
 *  0 — nested pause or UsbMgr disabled (safe to issue; outer hold / idle)
 * -1 — haltAck timeout (do NOT issue UpdateXfer; Soft-IP may own DEPCMD)
 */
static void udc_dwc3_uvcmgr_clear_halt(const uint32_t mask)
{
	for (uint32_t i = 0; i < UDC_DWC3_UVCMGR_NUM; i++) {
		if ((mask & BIT(i)) != 0U) {
			const mm_reg_t ubase = udc_dwc3_uvcmgr_bases[i];
			const uint32_t sts = sys_read32(ubase + UDC_DWC3_UVCMGR_CONTROL_STATUS);

			sys_write32(sts & ~UDC_DWC3_UVCMGR_CONTROL_HALT_DOORBELL,
				    ubase + UDC_DWC3_UVCMGR_CONTROL_STATUS);
		}
	}
}

static int udc_dwc3_uvcmgr_pause_doorbell(void)
{
#if !defined(CONFIG_UDC_DWC3_UVCMGR_HALT)
	/* This manager has no HALT_ACK. A CMDACT glance still runs below. */
	return 0;
#else
	static uint32_t timeouts;
	uint32_t mask = 0U;
	uint32_t acked = 0U;

	if (udc_dwc3_uvcmgr_halt_depth++ != 0U) {
		return 0;
	}

	/* Halt every enabled manager; a disabled one never rings DEPCMD. */
	for (uint32_t i = 0; i < UDC_DWC3_UVCMGR_NUM; i++) {
		const mm_reg_t ubase = udc_dwc3_uvcmgr_bases[i];
		const uint32_t sts = sys_read32(ubase + UDC_DWC3_UVCMGR_CONTROL_STATUS);

		if ((sts & UDC_DWC3_UVCMGR_CONTROL_ENABLE) != 0U) {
			sys_write32(sts | UDC_DWC3_UVCMGR_CONTROL_HALT_DOORBELL,
				    ubase + UDC_DWC3_UVCMGR_CONTROL_STATUS);
			mask |= BIT(i);
		}
	}
	if (mask == 0U) {
		return 0;
	}

	const uint32_t deadline = k_cycle_get_32() +
		(uint32_t)((uint64_t)sys_clock_hw_cycles_per_sec() *
			   UDC_DWC3_UVCMGR_HALT_TIMEOUT_US / 1000000U);

	do {
		for (uint32_t i = 0; i < UDC_DWC3_UVCMGR_NUM; i++) {
			if ((mask & ~acked & BIT(i)) != 0U &&
			    (sys_read32(udc_dwc3_uvcmgr_bases[i] +
					UDC_DWC3_UVCMGR_CONTROL_STATUS) &
			     UDC_DWC3_UVCMGR_CONTROL_HALT_ACK) != 0U) {
				acked |= BIT(i);
			}
		}
		if (acked == mask) {
			udc_dwc3_uvcmgr_paused_mask = mask;
			return 1;
		}
	} while ((int32_t)(k_cycle_get_32() - deadline) < 0);

	udc_dwc3_uvcmgr_clear_halt(mask);
	udc_dwc3_health_halt_to++;
	if ((++timeouts % 64U) == 1U) {
		printk("DEPCMD guard: halt ack timeout (n=%u, acked=0x%x of 0x%x)\n",
		       timeouts, acked, mask);
	}
	return -1;
#endif
}

/* Must be called with interrupts locked. */
static void udc_dwc3_uvcmgr_resume_doorbell(const bool paused)
{
#if !defined(CONFIG_UDC_DWC3_UVCMGR_HALT)
	ARG_UNUSED(paused);
	return;
#else
	__ASSERT_NO_MSG(udc_dwc3_uvcmgr_halt_depth > 0U);
	udc_dwc3_uvcmgr_halt_depth--;

	if (!paused) {
		return;
	}

	udc_dwc3_uvcmgr_clear_halt(udc_dwc3_uvcmgr_paused_mask);
	udc_dwc3_uvcmgr_paused_mask = 0U;
#endif
}

static bool udc_dwc3_uvcmgr_any_enabled(void)
{
	for (uint32_t i = 0; i < UDC_DWC3_UVCMGR_NUM; i++) {
		if ((sys_read32(udc_dwc3_uvcmgr_bases[i] + UDC_DWC3_UVCMGR_CONTROL_STATUS) &
		     UDC_DWC3_UVCMGR_CONTROL_ENABLE) != 0U) {
			return true;
		}
	}
	return false;
}

static void udc_dwc3_depcmd_hw_doorbell_sync(const mm_reg_t base)
{
	static uint32_t caught;
	uint32_t hw_mask = CONFIG_UDC_DWC3_HW_IN_EP_MASK;

	/*
	 * Only glance at Soft-IP doorbells while a UsbMgr is enabled.  At boot /
	 * after a wedged stream, DEPCMD(hw) can sit CMDACT=1 forever.
	 *
	 * CRITICAL: this runs under irq_lock().  Under Soft-IP 1080p60 the
	 * HW_IN DEPCMD is busy nearly continuously — a long spin here starves
	 * the DWC3 event thread and kills ACM in ~20–40s.  Bound to a few
	 * polls; prefer a rare collision over IRQ lockup.
	 */
	if (!udc_dwc3_uvcmgr_any_enabled()) {
		return;
	}

	while (hw_mask != 0U) {
		const uint8_t idx = (uint8_t)__builtin_ctz(hw_mask);
		const uint32_t hw_addr = UDC_DWC3_DEPCMD(idx * 2U + 1U);
		uint32_t spins = 0U;
		bool was_busy = false;

		hw_mask &= ~BIT(idx);

		while ((sys_read32(base + hw_addr) & UDC_DWC3_DEPCMD_CMDACT) != 0U) {
			was_busy = true;
			if (++spins > 64U) {
				break;
			}
		}

		if (was_busy && (++caught % 256U) == 1U) {
			printk("DEPCMD guard: short-wait HW_IN busy (n=%u)\n", caught);
		}
	}
}
#else
static inline int udc_dwc3_uvcmgr_pause_doorbell(void)
{
	return 0;
}

static inline void udc_dwc3_uvcmgr_resume_doorbell(const bool paused)
{
	ARG_UNUSED(paused);
}

static inline void udc_dwc3_depcmd_hw_doorbell_sync(const mm_reg_t base)
{
	ARG_UNUSED(base);
}
#endif

#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
#if DT_HAS_COMPAT_STATUS_OKAY(tinyvision_depcmd_mailbox)
#define UDC_DWC3_MBX_BASE \
	((mm_reg_t)DT_REG_ADDR(DT_COMPAT_GET_ANY_STATUS_OKAY(tinyvision_depcmd_mailbox)))
#else
#define UDC_DWC3_MBX_BASE ((mm_reg_t)0xb4008000U)
#endif
#define UDC_DWC3_MBX_ADDR	0x00U
#define UDC_DWC3_MBX_DATA	0x04U
#define UDC_DWC3_MBX_STATUS	0x08U
#define UDC_DWC3_MBX_RESULT	0x0cU
#define UDC_DWC3_MBX_CMD_COUNT	0x10U
#define UDC_DWC3_MBX_TRB	0x14U
#define UDC_DWC3_MBX_QUIET_ARM	0x18U
#define UDC_DWC3_MBX_QUIET_HIT	0x1cU
#define UDC_DWC3_MBX_QUIET_TO	0x20U
#define UDC_DWC3_MBX_QUIET_LAST	0x28U
#define UDC_DWC3_MBX_TO_CMD	0x2cU
#define UDC_DWC3_MBX_TO_EXPECT	0x34U
#define UDC_DWC3_MBX_RD_ADDR	0x40U
#define UDC_DWC3_MBX_RD_ID	0x4cU
/* Rest of the DepCmdArbiter register block. Order matches the busif in
 * DepCmdArbiter.scala; the offsets above were already correct, which
 * cross-checks the derivation. */
#define UDC_DWC3_MBX_QUIET_OTHER	0x38U
#define UDC_DWC3_MBX_FR_CMD		0x50U
#define UDC_DWC3_MBX_HOLD_SEL		0x54U
#define UDC_DWC3_MBX_VID_CMD		0x58U
#define UDC_DWC3_MBX_HOLD_REASON	0x60U
#define UDC_DWC3_MBX_HOLD_MAX_US	0x68U
#define UDC_DWC3_MBX_UVC_NR_SUP		0x70U
/* 0x74: DEPCMDs written, by source. [15:0] video, [31:16] CPU mailbox.
 * Free-running 16-bit wrapping counters - sample faster than they wrap.
 * At the Y16 video rate (~9600/s) that means at most ~6 s between reads. */
#define UDC_DWC3_MBX_CMD_SPLIT		0x74U
/* VID_CMD bit0: video UpdateXfer written with CMDACT clear and not polled. */
#define UDC_DWC3_MBX_VID_CMD_NORSP	BIT(0)
#define UDC_DWC3_MBX_STATUS_BUSY	BIT(0)
#define UDC_DWC3_MBX_STATUS_DONE	BIT(1)
#define UDC_DWC3_MBX_STATUS_ERR		BIT(2)

static struct k_spinlock udc_dwc3_mbx_lock;
static uint32_t udc_dwc3_mbx_trb;
static bool udc_dwc3_vid_polled;

/* VID_CMD bit0 resets to 1: a video UpdateXfer is posted with CMDACT clear
 * and the next command can be granted immediately. 0 makes the arbiter poll
 * that command before the next grant. Quiet and HOLD_SEL stay at reset. */
static void udc_dwc3_vid_cmd_poll(const mm_reg_t mbx)
{
	if (udc_dwc3_vid_polled) {
		return;
	}
	sys_write32(0U, mbx + 0x58U);
	udc_dwc3_vid_polled = true;
	DWC3_TRACE("vidcmd: poll bit0=%u quiet=%u hold=%u\n",
	       sys_read32(mbx + 0x58U) & 1U,
	       sys_read32(mbx + 0x38U),
	       sys_read32(mbx + 0x54U));
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
static void udc_dwc3_cpu_vid_acq(void);
static void udc_dwc3_cpu_vid_rel(void);
#endif

/* Post {addr, cmd} to the RTL mailbox; return the retired DEPCMD word. */
static uint32_t udc_dwc3_depcmd_mailbox_raw(const struct device *const dev,
					    const uint32_t addr, const uint32_t cmd)
{
	const mm_reg_t dwc = DEVICE_MMIO_NAMED_GET(dev, base);
	const mm_reg_t mbx = UDC_DWC3_MBX_BASE;
	k_spinlock_key_t key;
	uint32_t spins = 0U;
	uint32_t sts;
	uint32_t reg;

	udc_dwc3_vid_cmd_poll(mbx);
	/* One poster. A DATA write while BUSY is dropped by RTL. */
	key = k_spin_lock(&udc_dwc3_mbx_lock);
	while ((sys_read32(mbx + UDC_DWC3_MBX_STATUS) & UDC_DWC3_MBX_STATUS_BUSY) != 0U) {
		k_spin_unlock(&udc_dwc3_mbx_lock, key);
		if (++spins > 1000000U) {
			printk("DEPCMD mailbox busy: cmd 0x%08x\n", cmd);
			return 0U;
		}
		key = k_spin_lock(&udc_dwc3_mbx_lock);
	}
	sys_write32((uint32_t)(dwc + addr), mbx + UDC_DWC3_MBX_ADDR);
	/* Latch expected TRB only for ACM/bulk fetch. A 0 write on every
	 * EP0 post was extra LMMI traffic; skip when unused. */
	if (udc_dwc3_mbx_trb != 0U) {
		sys_write32(udc_dwc3_mbx_trb, mbx + UDC_DWC3_MBX_TRB);
		udc_dwc3_mbx_trb = 0U;
	}
	sys_write32(cmd, mbx + UDC_DWC3_MBX_DATA);
	k_spin_unlock(&udc_dwc3_mbx_lock, key);

	/* BUSY is registered on the DATA write. Do not treat an immediate
	 * !BUSY as completion (that was RESULT=0 / silent EP0 death). */
	do {
		sts = sys_read32(mbx + UDC_DWC3_MBX_STATUS);
		if (++spins > 10000U) {
			printk("DEPCMD mailbox post not accepted: cmd 0x%08x sts 0x%08x\n",
			       cmd, sts);
			return 0U;
		}
	} while ((sts & (UDC_DWC3_MBX_STATUS_BUSY | UDC_DWC3_MBX_STATUS_DONE)) == 0U);

	while ((sts & UDC_DWC3_MBX_STATUS_BUSY) != 0U) {
		sts = sys_read32(mbx + UDC_DWC3_MBX_STATUS);
		if (++spins > 1000000U) {
			printk("DEPCMD mailbox never completed: cmd 0x%08x sts 0x%08x\n",
			       cmd, sts);
			break;
		}
	}

	reg = sys_read32(mbx + UDC_DWC3_MBX_RESULT);
	if ((sts & UDC_DWC3_MBX_STATUS_ERR) != 0U) {
		printk("DEPCMD mailbox ERR: cmd 0x%08x result 0x%08x\n", cmd, reg);
	}
	/* Trace EP0 (phys 0/1) commands next to the DEPEVTs they answer. */
	if (addr < UDC_DWC3_DEPCMD(2)) {
		udc_dwc3_evt_trace_add(UDC_DWC3_EVT_TRACE_CMD_TAG |
				       (((addr - UDC_DWC3_DEPCMD(0)) >> 4) << 16) |
				       (cmd & 0xffffU), false);
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
		udc_dwc3_gap_put(dev, (uint8_t)'E', (uint8_t)cmd);
#endif
	}

	udc_dwc3_health_cmd_n++;
	udc_dwc3_health_spin_sum += spins;
	if (spins > udc_dwc3_health_spin_max) {
		udc_dwc3_health_spin_max = spins;
	}

	return reg;
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
/*
 * The non-mailbox path kept HALT_DOORBELL asserted for the life of every
 * CPU DepCmd (see udc_dwc3_depcmd_ex). The mailbox path dropped that, so
 * EP0 status stages and the 0x01 OUT re-arm ran next to live video
 * UpdateXfers. rs7/rs8: video mbx froze ~1 s before the dead 0x82 reply,
 * at the DTR open (21 22 03 / 21 22 01) of the next srp_cli session.
 * Park the manager around every mailbox command.
 */
/* devmem knob: 0 = CPU DepCmds run without the video park (rs8 behaviour).
 * rs12b: the first SRP open wedged TX with this at 0 as well, so the park
 * is not the trigger; default off while the EP0/DEPEVT trace locates it. */
uint32_t udc_dwc3_cpu_hold_en = 0U;

/* Console print gate, see DWC3_TRACE / DWC3_STATS in udc_dwc3_usb_engine.h. */
uint32_t udc_dwc3_dbg = CONFIG_UDC_DWC3_CONSOLE_DEBUG;

UDC_DWC3_XIP void udc_dwc3_trace(const char *fmt, ...)
{
	va_list ap;

	if ((udc_dwc3_dbg & UDC_DWC3_DBG_TRACE) == 0U) {
		return;
	}
	va_start(ap, fmt);
	vprintk(fmt, ap);
	va_end(ap);
}

UDC_DWC3_XIP void udc_dwc3_stats(const char *fmt, ...)
{
	va_list ap;

	if ((udc_dwc3_dbg & UDC_DWC3_DBG_STATS) == 0U) {
		return;
	}
	va_start(ap, fmt);
	vprintk(fmt, ap);
	va_end(ap);
}

UDC_DWC3_XIP static uint32_t udc_dwc3_depcmd_mailbox(const struct device *const dev,
						     const uint32_t addr,
						     const uint32_t cmd)
{
	uint32_t reg;

	if (udc_dwc3_cpu_hold_en == 0U) {
		return udc_dwc3_depcmd_mailbox_raw(dev, addr, cmd);
	}
	udc_dwc3_cpu_vid_acq();
	reg = udc_dwc3_depcmd_mailbox_raw(dev, addr, cmd);
	udc_dwc3_cpu_vid_rel();
	return reg;
}
#else
#define udc_dwc3_depcmd_mailbox udc_dwc3_depcmd_mailbox_raw
#endif
#endif

/* rtl/gen/flir_uab_engine_xm0w/debug_regs_def.h */
#define UDC_DWC3_DBGPORT_USBPIPED_R		0xb4010210U
#define UDC_DWC3_DBGPORT_USBPIPED_R_LAST	0xb4010214U
#define UDC_DWC3_DBGPORT_USBPIPED_AR		0xb4010218U
#define UDC_DWC3_DBGPORT_USBPIPED_W		0xb401021cU
#define UDC_DWC3_DBGPORT_USBPIPED_W_LAST	0xb4010220U
#define UDC_DWC3_DBGPORT_USBPIPED_AW		0xb4010224U
#define UDC_DWC3_DBGPORT_USBPIPED_R_ERROR	0xb4010228U
/* Appended after the AXI logger block. meta[7:0]=ARLEN [10:8]=ARSIZE [18:11]=ARID.
 * usbInWatch is the 0x82 bounce. Hit is the last read in that 512-byte window;
 * prev is the one before it. Last is the newest read of any length. */
#define UDC_DWC3_DBGPORT_USBIN_WATCH		0xb4010294U
#define UDC_DWC3_DBGPORT_USBIN_LAST_ADDR	0xb4010298U
#define UDC_DWC3_DBGPORT_USBIN_LAST_META	0xb401029cU
#define UDC_DWC3_DBGPORT_USBIN_HIT_ADDR		0xb40102a0U
#define UDC_DWC3_DBGPORT_USBIN_HIT_META		0xb40102a4U
#define UDC_DWC3_DBGPORT_USBIN_PREV_ADDR	0xb40102a8U
#define UDC_DWC3_DBGPORT_USBIN_PREV_META	0xb40102acU
#define UDC_DWC3_DBGPORT_USBIN_HIT_N		0xb40102b0U
/* [3:0] beats the core accepted on the latest bounce read. [4] XMRLAST. */
#define UDC_DWC3_DBGPORT_USBIN_XMR		0xb40102b4U

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
/* Lead-up to a video stall. Freeze once the video doorbell count has stayed
 * put for 200 ms after it had been moving, so the dump is the transition into
 * idle rather than the state 2.5 s later. Each sample keeps the BMU debug word
 * and LTSSM. usbPiped_b is the next debug counter (0xb401022c) and is not
 * read: this bitstream does not have it.
 *
 * This used to sample TX FIFO 5 through GDBGFIFOSPACE on every 2 ms tick. See
 * udc_dwc3_dbg_fifo_avail: that select-then-read is shared with the Soft-IP
 * arbiter, so the sample corrupted the arbiter's video-hold decision for any
 * bulk IN post in flight - and was itself unreliable. VID_DB_COUNT is a
 * Soft-IP register on a different bus and says the same thing. */
#define UDC_DWC3_GAP_N 16U
#define UDC_DWC3_GAP_EMPTY_MS 200U
struct udc_dwc3_gap_ent {
	uint16_t ms;
	uint16_t vdb;
	uint8_t tag;
	uint8_t mark;
	uint32_t ar;
	uint32_t rlast;
	uint32_t bmu;
	uint32_t ltssm;
} __packed;
static struct udc_dwc3_gap_ent udc_dwc3_gap[UDC_DWC3_GAP_N];
static uint8_t udc_dwc3_gap_i;
static uint8_t udc_dwc3_gap_n;
static bool udc_dwc3_gap_freeze;
static bool udc_dwc3_gap_seen;
static bool udc_dwc3_gap_empty;
static uint32_t udc_dwc3_gap_empty_ms;

UDC_DWC3_XIP static void udc_dwc3_gap_put(const struct device *const dev, uint8_t tag,
					  uint8_t mark)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	struct udc_dwc3_gap_ent *ent;
	uint32_t now;
	uint32_t vdb;
	uint32_t prev;
	uint32_t ar;
	uint32_t rlast;

	if (dev == NULL || udc_dwc3_gap_freeze || !udc_dwc3_engine_enabled()) {
		return;
	}
	now = k_uptime_get_32();
	vdb = sys_read32(USB_ENGINE_BASE + USB_ENGINE_VID_DB_COUNT) & 0xffffU;
	prev = (udc_dwc3_gap_n != 0U) ?
		udc_dwc3_gap[(udc_dwc3_gap_i + UDC_DWC3_GAP_N - 1U) %
			     UDC_DWC3_GAP_N].vdb : vdb;
#if defined(CONFIG_UDC_DWC3_SOFTIP_DEBUG_PORT)
	ar = sys_read32(UDC_DWC3_DBGPORT_USBPIPED_AR);
	rlast = sys_read32(UDC_DWC3_DBGPORT_USBPIPED_R_LAST);
#else
	ar = 0U;
	rlast = 0U;
#endif
	ent = &udc_dwc3_gap[udc_dwc3_gap_i];
	ent->ms = (uint16_t)now;
	ent->vdb = (uint16_t)vdb;
	ent->tag = tag;
	ent->mark = mark;
	ent->ar = ar;
	ent->rlast = rlast;
	ent->bmu = sys_read32(base + UDC_DWC3_GDBGBMU);
	ent->ltssm = sys_read32(base + UDC_DWC3_GDBGLTSSM);
	udc_dwc3_gap_i = (udc_dwc3_gap_i + 1U) % UDC_DWC3_GAP_N;
	if (udc_dwc3_gap_n < UDC_DWC3_GAP_N) {
		udc_dwc3_gap_n++;
	}
	if (vdb != prev) {
		udc_dwc3_gap_seen = true;
		udc_dwc3_gap_empty = false;
	} else if (udc_dwc3_gap_seen) {
		if (!udc_dwc3_gap_empty) {
			udc_dwc3_gap_empty = true;
			udc_dwc3_gap_empty_ms = now;
		} else if ((now - udc_dwc3_gap_empty_ms) >= UDC_DWC3_GAP_EMPTY_MS) {
			udc_dwc3_gap_freeze = true;
		}
	}
}

UDC_DWC3_XIP static void udc_dwc3_gap_dump(void)
{
	uint8_t start;
	uint8_t n;

	printk("PARK0 gap freeze=%u n=%u\n", udc_dwc3_gap_freeze ? 1U : 0U,
	       udc_dwc3_gap_n);
	if (udc_dwc3_gap_n == 0U) {
		return;
	}
	start = (udc_dwc3_gap_i + UDC_DWC3_GAP_N - udc_dwc3_gap_n) % UDC_DWC3_GAP_N;
	for (n = 0U; n < udc_dwc3_gap_n; n++) {
		const struct udc_dwc3_gap_ent *ent =
			&udc_dwc3_gap[(start + n) % UDC_DWC3_GAP_N];

		printk("PARK0 gap %c %04x vdb=%u ar=%u rl=%u bmu=%08x lt=%08x m=%02x\n",
		       ent->tag, ent->ms, ent->vdb, ent->ar, ent->rlast,
		       ent->bmu, ent->ltssm, ent->mark);
	}
	/* The latch kept reprinting the idle transition. Recording starts
	 * again after this dump; the next empty stretch can latch once more. */
	udc_dwc3_gap_freeze = false;
	udc_dwc3_gap_empty = false;
}
#endif

/*
 * One line that splits a dead IN data stage in two.
 * tx0 is words free in TxFIFO0 (EP0 IN; POR depth 0x42, so 66 means empty).
 * lsp0 is GDBGLSP with GDBGLSPMUX cleared; lsp1 is GDBGLSP with
 * EPSELECT = physical EP 1 (EP0 IN). The later "lsp=" field stays the
 * sample taken after EPSELECT(11), so older logs still compare.
 */
UDC_DWC3_XIP static void udc_dwc3_wedge_pump(const struct device *const dev)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t ep0_0, ep0_1, lsp0, lsp1;
	uint32_t tx0, tx2, tx5, rxreq, rxinfo, psq;

	if (dev == NULL) {
		return;
	}

	tx0 = udc_dwc3_dbg_fifo_avail(base, 0U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TX);
	tx2 = udc_dwc3_dbg_fifo_avail(base, 2U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TX);
	tx5 = udc_dwc3_dbg_fifo_avail(base, 5U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TX);
	rxreq = udc_dwc3_dbg_fifo_avail(base, 0U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_RXREQ);
	rxinfo = udc_dwc3_dbg_fifo_avail(base, 0U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_RXINFO);
	psq = udc_dwc3_dbg_fifo_avail(base, 0U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_PROTOCOL);
	sys_write32(0U, base + UDC_DWC3_GDBGLSPMUX_DEV);
	lsp0 = sys_read32(base + UDC_DWC3_GDBGLSP);
	udc_dwc3_dbg_epinfo(base, 1U, &ep0_0, &ep0_1);
	lsp1 = sys_read32(base + UDC_DWC3_GDBGLSP);
	printk("PARK0 pump bmu=0x%08x tx0=%u tx2=%u tx5=%u rxreq=%u rxinfo=%u "
	       "psq=%u ep0=0x%08x/0x%08x lsp0=0x%08x lsp1=0x%08x\n",
	       sys_read32(base + UDC_DWC3_GDBGBMU),
	       tx0, tx2, tx5, rxreq, rxinfo, psq, ep0_0, ep0_1, lsp0, lsp1);
#if defined(CONFIG_UDC_DWC3_SOFTIP_DEBUG_PORT)
	/* Soft-IP debug port (TinyvisionTopLevel DebugPort, 0xb4010000, on
	 * when withDebugRegisters is left at its default): usbPiped AXI
	 * counters on the USB23 master. ar > r_last with both frozen means a
	 * read burst left USB23 and never got its last beat back. */
	printk("PARK0 axi ar=%u r_last=%u r=%u r_err=%u aw=%u w_last=%u w=%u\n",
	       sys_read32(UDC_DWC3_DBGPORT_USBPIPED_AR),
	       sys_read32(UDC_DWC3_DBGPORT_USBPIPED_R_LAST),
	       sys_read32(UDC_DWC3_DBGPORT_USBPIPED_R),
	       sys_read32(UDC_DWC3_DBGPORT_USBPIPED_R_ERROR),
	       sys_read32(UDC_DWC3_DBGPORT_USBPIPED_AW),
	       sys_read32(UDC_DWC3_DBGPORT_USBPIPED_W_LAST),
	       sys_read32(UDC_DWC3_DBGPORT_USBPIPED_W));
	{
		const uint32_t last_m = sys_read32(UDC_DWC3_DBGPORT_USBIN_LAST_META);
		const uint32_t hit_m = sys_read32(UDC_DWC3_DBGPORT_USBIN_HIT_META);
		const uint32_t prev_m = sys_read32(UDC_DWC3_DBGPORT_USBIN_PREV_META);
		const uint32_t xmr = sys_read32(UDC_DWC3_DBGPORT_USBIN_XMR);
		const unsigned last_len = last_m & 0xffU;
		const unsigned hit_len = hit_m & 0xffU;
		const unsigned prev_len = prev_m & 0xffU;
		const unsigned last_sz = (last_m >> 8) & 7U;
		const unsigned hit_sz = (hit_m >> 8) & 7U;
		const unsigned prev_sz = (prev_m >> 8) & 7U;

		printk("PARK0 in last=0x%08x len=%u sz=%u bytes=%u id=%u "
		       "hit=0x%08x len=%u sz=%u bytes=%u id=%u "
		       "prev=0x%08x len=%u sz=%u bytes=%u id=%u n=%u watch=0x%08x "
		       "xmr=%u xl=%u\n",
		       sys_read32(UDC_DWC3_DBGPORT_USBIN_LAST_ADDR),
		       last_len, last_sz, (last_len + 1U) << last_sz,
		       (last_m >> 11) & 0xffU,
		       sys_read32(UDC_DWC3_DBGPORT_USBIN_HIT_ADDR),
		       hit_len, hit_sz, (hit_len + 1U) << hit_sz,
		       (hit_m >> 11) & 0xffU,
		       sys_read32(UDC_DWC3_DBGPORT_USBIN_PREV_ADDR),
		       prev_len, prev_sz, (prev_len + 1U) << prev_sz,
		       (prev_m >> 11) & 0xffU,
		       sys_read32(UDC_DWC3_DBGPORT_USBIN_HIT_N),
		       sys_read32(UDC_DWC3_DBGPORT_USBIN_WATCH),
		       xmr & 0xfU, (xmr >> 4) & 1U);
	}
#endif
}

UDC_DWC3_XIP UDC_DWC3_XIP static void udc_dwc3_park_snapshot(const struct device *const dev, const char *tag)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t i0_82, i1_82, i0_85, i1_85;
	uint32_t tx2, tx5, txreq, evc, dsts, buserr, gsts;
	uint32_t cmd5, cmd11, mbx_n = 0U, rd_addr = 0U, rd_id = 0U;
	uint32_t vid_db = 0U;
	struct udc_dwc3_ep_data *ep82;
	struct udc_dwc3_ep_data *ep85;

	if (dev == NULL) {
		return;
	}

	udc_dwc3_wedge_pump(dev);
	udc_dwc3_dbg_epinfo(base, 5U, &i0_82, &i1_82);
	udc_dwc3_dbg_epinfo(base, 11U, &i0_85, &i1_85);
	tx2 = udc_dwc3_dbg_fifo_avail(base, 2U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TX);
	tx5 = udc_dwc3_dbg_fifo_avail(base, 5U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TX);
	txreq = udc_dwc3_dbg_fifo_avail(base, 0U, UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TXREQ);
	evc = sys_read32(base + UDC_DWC3_GEVNTCOUNT(0));
	dsts = sys_read32(base + UDC_DWC3_DSTS);
	gsts = sys_read32(base + UDC_DWC3_GSTS);
	buserr = sys_read32(base + UDC_DWC3_GBUSERRADDR_LO);
	cmd5 = sys_read32(base + UDC_DWC3_DEPCMD(5));
	cmd11 = sys_read32(base + UDC_DWC3_DEPCMD(11));
	/* LTSSM substate and PIPE status: is the link really in U0 and
	 * is the PHY TX side idle while the TxFIFOs hold data. */
	printk("PARK0 %s ltssm=0x%08x lsp=0x%08x pipectl=0x%08x\n", tag,
	       sys_read32(base + UDC_DWC3_GDBGLTSSM),
	       sys_read32(base + UDC_DWC3_GDBGLSP),
	       sys_read32(base + UDC_DWC3_GUSB3PIPECTL));
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	mbx_n = sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_CMD_COUNT);
	rd_addr = sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_RD_ADDR);
	rd_id = sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_RD_ID);
	/*
	 * The arbiter's own view of this wedge, never read before now.
	 * to= counts hold retires by timeout and tocmd= names the command that
	 * timed out: nonzero means the video doorbell stalled, the frame-drop
	 * failure mode of polling VID_CMD. fr= counts CPU DEPCMDs issued while
	 * an IN quiet was held. reason= is the last hold's phys EP and CmdTyp.
	 * maxus= is live quiet cycles. nrsup= is video doorbells that waited.
	 */
	printk("PARK0 %s arb vid=0x%08x arm=%u hit=%u to=%u tocmd=0x%08x "
	       "fr=0x%08x reason=0x%08x maxus=%u nrsup=%u split=0x%08x\n", tag,
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_VID_CMD),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_QUIET_ARM),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_QUIET_HIT),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_QUIET_TO),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_TO_CMD),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_FR_CMD),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_HOLD_REASON),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_HOLD_MAX_US),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_UVC_NR_SUP),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_CMD_SPLIT));
#endif
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
	vid_db = sys_read32(USB_ENGINE_BASE + USB_ENGINE_VID_DB_COUNT);
#endif
	printk("PARK0 %s t=%u cmd5=0x%08x cmd11=0x%08x mbx=%u evc=0x%08x "
	       "dsts=0x%08x gsts=0x%08x buserr=0x%08x tx2=%u tx5=%u "
	       "txreq=%u rd=0x%08x id=0x%08x db=%u "
	       "ep82=0x%08x/0x%08x ep85=0x%08x/0x%08x\n",
	       tag, (uint32_t)k_uptime_get(), cmd5, cmd11, mbx_n, evc, dsts,
	       gsts, buserr, tx2, tx5, txreq, rd_addr, rd_id, vid_db,
	       i0_82, i1_82, i0_85, i1_85);
	/*
	 * tx2/tx5 above are MDWIDTH words. f2/f5 are bytes-held/depth-words,
	 * so a complete short packet is not read as a stuck tail. race= says
	 * whether those samples (and the arbiter's own probe) can be trusted.
	 * y= is yield arm/rej_gate/rej_hwo/rej_rsc, ns= is restart-no-slot.
	 */
	printk("PARK0 %s f2=%u/%u f5=%u/%u race=%u y=%u/%u/%u/%u ns=%u\n",
	       tag,
	       (tx2 == UDC_DWC3_FIFO_AVAIL_UNKNOWN) ? 0U :
		       (udc_dwc3_txfifo_dep(base, 2U) - tx2) * UDC_DWC3_FIFO_WORD_BYTES,
	       udc_dwc3_txfifo_dep(base, 2U),
	       (tx5 == UDC_DWC3_FIFO_AVAIL_UNKNOWN) ? 0U :
		       (udc_dwc3_txfifo_dep(base, 5U) - tx5) * UDC_DWC3_FIFO_WORD_BYTES,
	       udc_dwc3_txfifo_dep(base, 5U),
	       udc_dwc3_health_fifo_sel_race, udc_dwc3_yield_armed,
	       udc_dwc3_yield_rej_gate, udc_dwc3_yield_rej_hwo,
	       udc_dwc3_yield_rej_rsc, udc_dwc3_isoc_noslot);

	ep82 = (struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, 0x82);
	ep85 = (struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, 0x85);
	if (ep82 != NULL && ep82->trb_buf != NULL) {
		volatile struct udc_dwc3_trb *trb = &ep82->trb_buf[ep82->tail];

		printk("PARK0 %s 82 xa=%u idx=%u hd=%u tl=%u hwo=0x%x "
		       "trb ctrl=0x%08x st=0x%08x lo=0x%08x\n",
		       tag, ep82->xfer_active, ep82->xferrscidx,
		       ep82->head, ep82->tail, udc_dwc3_ring_data_hwo_mask(ep82),
		       trb->ctrl, trb->status, trb->addr_lo);
	}
	if (ep85 != NULL && ep85->trb_buf != NULL) {
		printk("PARK0 %s 85 xa=%u idx=%u hd=%u tl=%u hwo=0x%x\n",
		       tag, ep85->xfer_active, ep85->xferrscidx,
		       ep85->head, ep85->tail, udc_dwc3_ring_data_hwo_mask(ep85));
	}
	/* Oldest first: evt/ms<<16|cmdcount. See udc_dwc3_evt_trace_t. */
	printk("PARK0 %s trace total=%u now=%u mbx=%u:", tag, udc_dwc3_evt_trace_total,
	       k_uptime_get_32(), mbx_n);
	for (uint32_t i = 0; i < UDC_DWC3_EVT_TRACE_N; i++) {
		const uint32_t j = (udc_dwc3_evt_trace_idx + i) % UDC_DWC3_EVT_TRACE_N;

		printk(" %08x/%08x", udc_dwc3_evt_trace[j], udc_dwc3_evt_trace_t[j]);
	}
	printk("\n");
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
	/* TRACE_D is tied to 0 in this fabric. One read records that,
	 * rather than a 16-slot walk of the same constant. */
	printk("PARK0 %s engtr w=%u d=0x%08x\n", tag,
	       sys_read32(USB_ENGINE_BASE + USB_ENGINE_TRACE_W),
	       sys_read32(USB_ENGINE_BASE + USB_ENGINE_TRACE_D));
	udc_dwc3_gap_dump();
#endif
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	if (tag[0] == 'w') {
		uint32_t par0 = sys_read32(base + UDC_DWC3_DEPCMDPAR0(5));
		uint32_t par1 = sys_read32(base + UDC_DWC3_DEPCMDPAR1(5));
		uint32_t par2 = sys_read32(base + UDC_DWC3_DEPCMDPAR2(5));
		uint32_t lsp82;
		uint32_t gst;

		sys_write32(UDC_DWC3_GDBGLSPMUX_EPSELECT_PHYS(5U),
			    base + UDC_DWC3_GDBGLSPMUX_DEV);
		lsp82 = sys_read32(base + UDC_DWC3_GDBGLSP);
		printk("PARK0 %s 82 pre cmd=0x%08x par0=0x%08x par1=0x%08x "
		       "par2=0x%08x lsp=0x%08x\n",
		       tag, sys_read32(base + UDC_DWC3_DEPCMD(5)),
		       par0, par1, par2, lsp82);
		gst = udc_dwc3_depcmd_mailbox(dev, UDC_DWC3_DEPCMD(5),
					      UDC_DWC3_DEPCMD_DEPGETSTATE);
		par2 = sys_read32(base + UDC_DWC3_DEPCMDPAR2(5));
		lsp82 = sys_read32(base + UDC_DWC3_GDBGLSP);
		printk("PARK0 %s 82 getst cmd=0x%08x par2=0x%08x lsp=0x%08x\n",
		       tag, gst, par2, lsp82);
	}
#endif
}

/*
 * Phase 2 rate probe: print the RTL-side DepCmdArbiter CMD_COUNT (CPU +
 * video DEPCMDs completed by the shared engine) alongside the existing
 * 5 s DWC3HEALTH line. Two consecutive RATEPROBE lines give a live,
 * measured DEPCMD/s under whatever traffic is running (Y16 only, or
 * Y16 + CDC-RAW/ACM), instead of the theoretical/never-measured
 * estimates in docs/usb_ep_ownership.md and docs/IEBM_PORT_FINDINGS.md.
 */
/* CameraStats is not in this fabric. csi_fc stays 0; do not read 0xb4030014. */
UDC_DWC3_XIP static void udc_dwc3_rateprobe_print(void)
{
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	const mm_reg_t mbx = UDC_DWC3_MBX_BASE;
	uint32_t mbx_n = sys_read32(mbx + UDC_DWC3_MBX_CMD_COUNT);
	uint32_t cmd01 = 0U;
	uint32_t cmd82 = 0U;
	uint32_t cmd85 = 0U;

	/* phys 2 = ACM OUT 0x01, phys 5 = ACM IN 0x82, phys 11 = video 0x85.
	 * Bit 10 set across two prints means that DEPCMD never left CMDACT. */
	if (udc_dwc3_health_dev != NULL) {
		const mm_reg_t base = DEVICE_MMIO_NAMED_GET(udc_dwc3_health_dev, base);

		cmd01 = sys_read32(base + UDC_DWC3_DEPCMD(2));
		cmd82 = sys_read32(base + UDC_DWC3_DEPCMD(5));
		cmd85 = sys_read32(base + UDC_DWC3_DEPCMD(11));
	}

	/* CameraStats is not in the fabric. Do not read 0xb4030014. */
	DWC3_STATS("RATEPROBE t=%u mbx=%u qarm=%u qhit=%u qto=%u csi_fc=%u\n",
	       (uint32_t)k_uptime_get(), mbx_n,
	       sys_read32(mbx + UDC_DWC3_MBX_QUIET_ARM),
	       sys_read32(mbx + UDC_DWC3_MBX_QUIET_HIT),
	       sys_read32(mbx + UDC_DWC3_MBX_QUIET_TO),
	       0U);
	DWC3_STATS("STALL sts=0x%x qlast=%u tocmd=0x%08x toexp=0x%08x "
	       "cmd01=0x%08x cmd82=0x%08x cmd85=0x%08x\n",
	       sys_read32(mbx + UDC_DWC3_MBX_STATUS),
	       sys_read32(mbx + UDC_DWC3_MBX_QUIET_LAST),
	       sys_read32(mbx + UDC_DWC3_MBX_TO_CMD),
	       sys_read32(mbx + UDC_DWC3_MBX_TO_EXPECT),
	       cmd01, cmd82, cmd85);
#endif
}

/*
 * Issue a DepCmd. irq_lock covers halt + doorbell glance + CMDACT write.
 * Waiting for CMDACT clear runs with IRQs enabled, but HALT_DOORBELL stays
 * asserted until this command finishes so the UsbMgr cannot ring a
 * No-Response UpdateXfer into a live CPU command (shared DEPCMD engine).
 */
static uint32_t udc_dwc3_depcmd_ex(const struct device *const dev,
				   const uint32_t addr, const uint32_t cmd,
				   const bool halt)
{
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	uint32_t reg = udc_dwc3_depcmd_mailbox(dev, addr, cmd);

	ARG_UNUSED(halt);
	switch (reg & UDC_DWC3_DEPCMD_STATUS_MASK) {
	case UDC_DWC3_DEPCMD_STATUS_OK:
		break;
	case UDC_DWC3_DEPCMD_STATUS_CMDERR:
		LOG_ERR("endpoint command failed");
		break;
	default:
		LOG_ERR("command failed with unknown status: 0x%08x", reg);
	}
	return FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, reg);
#else
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t reg;
	uint32_t spins = 0U;
	unsigned int key = irq_lock();
	const int pause_rc = halt ? udc_dwc3_uvcmgr_pause_doorbell() : 0;

	udc_dwc3_iebm_depcmd_enter();
	udc_dwc3_depcmd_hw_doorbell_sync(base);
	sys_write32(cmd | UDC_DWC3_DEPCMD_CMDACT, base + addr);
	irq_unlock(key);

	do {
		reg = sys_read32(base + addr);
		if (++spins > 1000000U) {
#if CONFIG_UDC_DWC3_HW_IN_EP_MASK != 0
			const uint8_t hw_idx =
				(uint8_t)__builtin_ctz(CONFIG_UDC_DWC3_HW_IN_EP_MASK);
			const uint32_t hw_addr = UDC_DWC3_DEPCMD(hw_idx * 2U + 1U);

			printk("DEPCMD 0x%03x never completed: cmd 0x%08x reg 0x%08x "
			       "doorbell[0x%03x]=0x%08x\n",
			       addr, cmd, reg, hw_addr, sys_read32(base + hw_addr));
#else
			printk("DEPCMD 0x%03x never completed: cmd 0x%08x reg 0x%08x\n",
			       addr, cmd, reg);
#endif
			break;
		}
	} while ((reg & UDC_DWC3_DEPCMD_CMDACT) != 0);

	if (halt) {
		key = irq_lock();
		udc_dwc3_uvcmgr_resume_doorbell(pause_rc == 1);
		irq_unlock(key);
	}

	udc_dwc3_iebm_depcmd_done(dev);
	udc_dwc3_health_cmd_n++;
	udc_dwc3_health_spin_sum += spins;
	if (spins > udc_dwc3_health_spin_max) {
		udc_dwc3_health_spin_max = spins;
	}

	switch (reg & UDC_DWC3_DEPCMD_STATUS_MASK) {
	case UDC_DWC3_DEPCMD_STATUS_OK:
		break;
	case UDC_DWC3_DEPCMD_STATUS_CMDERR:
		LOG_ERR("endpoint command failed");
		break;
	default:
		LOG_ERR("command failed with unknown status: 0x%08x", reg);
	}

	return FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, reg);
#endif
}

static uint32_t udc_dwc3_depcmd(const struct device *const dev,
				const uint32_t addr, const uint32_t cmd)
{
	return udc_dwc3_depcmd_ex(dev, addr, cmd, true);
}

/*
 * Hardware-owned endpoint guard.
 *
 * Returns true (and refuses the operation) when the RTL currently owns the
 * endpoint. Every CPU-side DEPCMD / queue path on a non-control endpoint goes
 * through this so a stray Zephyr doorbell on the video ring is impossible
 * rather than merely unlikely. Refusals are counted and asserted in debug.
 */
static bool udc_dwc3_ep_refuse_if_hw_owned(struct udc_dwc3_ep_data *const ep_data,
					   const char *const what)
{
#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	ARG_UNUSED(ep_data);
	ARG_UNUSED(what);
	return false;
#else
	if (!ep_data->hw_owned) {
		return false;
	}

	ep_data->hw_owned_refused++;
	DWC3_TRACE("dwc3: ep 0x%02x RTL-owned: refusing %s (n=%u)\n", ep_data->cfg.addr, what,
	       ep_data->hw_owned_refused);
	__ASSERT(false, "Zephyr %s on RTL-owned endpoint 0x%02x", what, ep_data->cfg.addr);

	return true;
#endif
}

static bool udc_dwc3_ep_is_hw_in(const struct udc_dwc3_ep_data *ep_data);

/* Defined next to the TxFIFO depth table. */
static uint8_t udc_dwc3_bulk_brstsiz(uint8_t addr);
/* 1: keep the core reset GTXFIFOSIZ layout like the Lattice firmware
 * (flat 0x205 words per FIFO). 0: write the dep[] rebalance below. */
uint32_t udc_dwc3_txfifo_por = 1U;

/* Defined in udc_dwc3_usb_engine.c. See its comment for the risk. */
extern uint32_t udc_dwc3_vid_evt_own;
/*
 * XferInProgress on the HW_IN video endpoint, split out from
 * udc_dwc3_vid_evt_own so the EVT_OWN handoff can be tested on its own.
 * Turning both on at once adds ~9850 events/s in the same build that first
 * exercises the handoff, and a failure would not be attributable. 0 keeps
 * EVT_OWN=1 with no extra video events; the fabric then owns the ring for the
 * events that already exist.
 */
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
extern uint32_t udc_dwc3_vid_inprog_en;
#else
/* Engine object file is not linked. Keep the flag clear and drop traces. */
uint32_t udc_dwc3_vid_inprog_en;

void udc_dwc3_trace(const char *fmt, ...)
{
	ARG_UNUSED(fmt);
}

void udc_dwc3_stats(const char *fmt, ...)
{
	ARG_UNUSED(fmt);
}
#endif

/*
 * Video XferNotReady (step 1 of the event-driven doorbell plan).
 *
 * DEPCFG has three independent event-enable bits. XferComplete (BIT 8) and
 * XferInProgress (BIT 9) fire once per descriptor - ~9850/s at Y16
 * 1280x1024@60 with 16 KiB pages, which is the "event-ring flood" the HW_IN
 * branch below was written to avoid, and which is why the closed-loop attempt
 * needed EVT_OWN (and EVT_OWN stalls EP0).
 *
 * XferNotReady (BIT 10) is different in kind: the core posts it only when it
 * wants data and the ring has none. The ring holds 7 pages = 729 us of video,
 * so the ceiling is ~1372/s and in steady state it should be far below that.
 * Same causal property as the per-descriptor events - the core asking for work
 * - at a fraction of the rate, and with no need to hand the event ring to the
 * fabric.
 *
 * Safe on the CPU side: udc_dwc3_on_bulk_in_not_ready() returns early on
 * udc_dwc3_ep_is_hw_in(), and udc_dwc3_on_isoc_xfer_not_ready() returns early
 * on a non-isoc endpoint, so neither handler acts on 0x85. The CPU only
 * retires the event and counts it. Acting on it belongs in the fabric
 * (TRBRamSink), which is the RTL step this measurement is meant to justify.
 */
/*
 * 26 Oct 2026: measured, then turned back off. The rate came out at
 * 2598/s (vs 9842/s of doorbells, so 3.79x and 74% unsolicited - see the
 * cmdrate samples). But with the CPU still owning the event ring, enabling it
 * broke the bulk/ACM paths: the SRP loop failed on iteration 1 four times out
 * of four, in three different ways (reply timeout, CDC-RAW bulk read with no
 * forward progress, an I2C speed readback), every time with recover=0 - i.e.
 * NOT the 0x82 transmit wedge. The same configuration with this bit off ran
 * 132 iterations and 3h53m clean.
 *
 * So 2598/s is still a flood for this CPU, and the conclusion is the one this
 * bit was meant to avoid: the event has to be consumed in the fabric
 * (EVT_OWN), not by the CPU. That makes fixing the EVT_OWN handoff a
 * prerequisite for the event-driven doorbell, not an alternative to it.
 *
 * Keep the switch and the counter: re-enabling it is how the rate gets
 * re-measured once EVT_OWN is safe.
 */
uint32_t udc_dwc3_vid_nrdy_en;
/* Video DEPEVTs retired without dispatch; see udc_dwc3_evt_is_video(). */
static uint32_t udc_dwc3_vid_nrdy_n;

/*
 * Stamp written over every event-ring slot the CPU has consumed.
 *
 * A device event of type 7 (SOF), which is never enabled in DEVTEN, so it
 * cannot be a real event. EventDrain and the arbiter's ring snoop see CPU
 * writes into the ring too, and both ignore this word; a zero stamp decodes
 * as an EP0 endpoint event and is forwarded into the FWD FIFO.
 */
#define UDC_DWC3_EVT_SLOT_STAMP 0x00000701U
#define UDC_DWC3_EVT_SLOT_FILLED(e) ((e) != 0U && (e) != UDC_DWC3_EVT_SLOT_STAMP)
/* GEVNTCOUNT reported an event the controller had not written. */
static uint32_t udc_dwc3_evt_phantom_n;

/*
 * The video yield. Proven not to be the fix: at the iteration-45 wedge the
 * reply's whole packet was in TX FIFO 2 (f2=16 bytes for a 13-byte status)
 * and stayed there with the TRB HWO through a sample where FIFO 5 was empty
 * (f5=0) and the video ring idle (hwo=0x0). Video is not what holds the
 * status. Off, so publishing udc_dwc3_isoc_arm below does not bring it to
 * life as a side effect.
 */
uint32_t udc_dwc3_isoc_yield_en;

/*
 * Wedge recovery with DGCMD SET_ENDPOINT_NRDY. Fires only from the 2.5 s
 * wedge detector, on an endpoint that has already stopped, so it cannot
 * disturb healthy traffic. On by default: this is the experiment.
 */
uint32_t udc_dwc3_wedge_recover_en = IS_ENABLED(CONFIG_UDC_DWC3_WEDGE_RECOVER) ? 1U : 0U;

static void udc_dwc3_depcmd_ep_config(const struct device *const dev,
				      struct udc_dwc3_ep_data *const ep_data)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t param0 = 0;
	uint32_t param1 = 0;

	LOG_INF("configuring endpoint 0x%02x with wMaxPacketSize=%u",
		ep_data->cfg.addr, ep_data->cfg.mps);

	if (ep_data->cfg.stat.enabled) {
		param0 |= UDC_DWC3_DEPCMDPAR0_DEPCFG_ACTION_MODIFY;
	} else {
		param0 |= UDC_DWC3_DEPCMDPAR0_DEPCFG_ACTION_INIT;
	}

	switch (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) {
	case USB_EP_TYPE_CONTROL:
		param0 |= UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_CTRL;
		break;
	case USB_EP_TYPE_BULK:
		param0 |= UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_BULK;
		break;
	case USB_EP_TYPE_INTERRUPT:
		param0 |= UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_INT;
		break;
	case USB_EP_TYPE_ISO:
		param0 |= UDC_DWC3_DEPCMDPAR0_DEPCFG_EPTYPE_ISOC;
		break;
	default:
		CODE_UNREACHABLE;
	}

	/* Max Packet Size according to the USB descriptor configuration */
	param0 |= FIELD_PREP(UDC_DWC3_DEPCMDPAR0_DEPCFG_MPS_MASK, ep_data->cfg.mps);

	/*
	 * Burst: bulk BrstSiz equals the SS companion bMaxBurst
	 * (udc_dwc3_bulk_burst, sized to the TxFIFO). Interrupt stays 0.
	 * SuperSpeed isoc keeps 7: a BrstSiz of 15 stalled TX because one
	 * burst did not fit the FIFO.
	 */
	if ((ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) == USB_EP_TYPE_ISO) {
		/*
		 * Linux dwc3_gadget_set_ep_config: DEPCFG.bInterval_m1 =
		 * min(bInterval - 1, 13). Programming raw bInterval (1) makes
		 * the core expect every 2^(1) UF while the host schedules
		 * every UF → MissedIsoc / ZLPs.
		 */
		const uint8_t binterval = ep_data->cfg.interval ? ep_data->cfg.interval : 1U;
		const uint8_t binterval_m1 = (uint8_t)MIN(binterval - 1U, 13U);

		/* Match FIFO (~16KiB) / companion burst without oversizing. */
		param0 |= FIELD_PREP(UDC_DWC3_DEPCMDPAR0_DEPCFG_BRSTSIZ_MASK, 7);
		param1 |= FIELD_PREP(UDC_DWC3_DEPCMDPAR1_DEPCFG_BINTERVAL_MASK,
				     binterval_m1);
	} else if ((ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) ==
		   USB_EP_TYPE_BULK) {
		param0 |= FIELD_PREP(UDC_DWC3_DEPCMDPAR0_DEPCFG_BRSTSIZ_MASK,
				     udc_dwc3_bulk_brstsiz(ep_data->cfg.addr));
	} else {
		param0 |= FIELD_PREP(UDC_DWC3_DEPCMDPAR0_DEPCFG_BRSTSIZ_MASK, 0);
	}

	/* Set the FIFO number, must be 0 for all OUT EPs */
	if (USB_EP_DIR_IS_IN(ep_data->cfg.addr)) {
		param0 |= FIELD_PREP(UDC_DWC3_DEPCMDPAR0_DEPCFG_FIFONUM_MASK,
				     udc_dwc3_tx_fifo_num(ep_data->cfg.addr));
	}

	/*
	 * Soft-IP UVC (HW_IN): skip XferComplete/InProgress (event-ring flood).
	 * Isochronous HW_IN must enable XferNotReady — Linux never prestarts
	 * isoc; StartXfer uses the UF from that event (gadget.c).
	 */
	const bool hw_in =
		USB_EP_DIR_IS_IN(ep_data->cfg.addr) &&
		(CONFIG_UDC_DWC3_HW_IN_EP_MASK &
		 BIT(USB_EP_GET_IDX(ep_data->cfg.addr))) != 0U;
	const bool hw_in_isoc =
		hw_in &&
		(ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) ==
			USB_EP_TYPE_ISO;

	if (hw_in_isoc) {
		param1 |= UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERNRDYEN;
		DWC3_TRACE("dwc3: HW_IN isoc ep=0x%02x: XferNotReady enabled (Linux isoc)\n",
		       ep_data->cfg.addr);
	} else if (!hw_in) {
		param1 |= UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERINPROGEN;
		param1 |= UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERCMPLEN;
		/* Linux/lattice-ref: EP0 STATUS is armed only on XferNotReady.
		 * next_ctrl gates bi->status on ep0_status_nrd; without this
		 * bit the core never emits that event and SET_ADDRESS hangs.
		 */
		if ((ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) ==
		    USB_EP_TYPE_CONTROL) {
			param1 |= UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERNRDYEN;
		}
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
		/*
		 * XferNotReady on a CPU-owned bulk IN (0x82/0x84). The
		 * handler arms the queued TRB: UpdateXfer when the core
		 * says the transfer is active, StartXfer when it does not.
		 */
		if (USB_EP_DIR_IS_IN(ep_data->cfg.addr) &&
		    (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) !=
			    USB_EP_TYPE_CONTROL) {
			param1 |= UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERNRDYEN;
		}
#endif
#if defined(CONFIG_UDC_DWC3_OUT_NOTREADY_RETAKE)
		if (!USB_EP_DIR_IS_IN(ep_data->cfg.addr) &&
		    (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) ==
			    USB_EP_TYPE_BULK) {
			param1 |= UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERNRDYEN;
		}
#endif
	} else if (udc_dwc3_vid_inprog_en != 0U) {
		/*
		 * Closed loop. The "event-ring guard" that disabled DEPEVTs
		 * here was correct only while EVT_OWN was 0: ~9600 events/s
		 * (16 KiB TRBs at 157 MB/s) would hit the CPU. With EVT_OWN=1
		 * and EP_OWN bit 5 set, EventDrain consumes them in the fabric
		 * and the CPU never takes the IRQ.
		 *
		 * This is the signal both reference stacks pace their next
		 * command from, and the only data path here that lacked it.
		 * TRBRamSink still has no ownedEvt port, so the sink itself
		 * cannot pace on it yet - but the arbiter can, via
		 * io.xferIp/xferIpEp, so evtRelease starts working for video.
		 */
		param1 |= UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERINPROGEN;
		printk("dwc3: HW_IN ep=0x%02x XferInProgress ON (closed loop)\n",
		       ep_data->cfg.addr);
	} else if (udc_dwc3_vid_nrdy_en != 0U) {
		/* Rate-safe event: see udc_dwc3_vid_nrdy_en. */
		param1 |= UDC_DWC3_DEPCMDPAR1_DEPCFG_XFERNRDYEN;
		printk("dwc3: HW_IN ep=0x%02x XferNotReady ON (rate probe)\n",
		       ep_data->cfg.addr);
	} else {
		DWC3_TRACE("dwc3: HW_IN ep=0x%02x: DEPEVT disabled (event-ring guard)\n",
		       ep_data->cfg.addr);
	}

	/* This is the usb protocol endpoint number, but the data encoding
	 * we chose for physical endpoint number is the same as this
	 * register
	 */
	param1 |= FIELD_PREP(UDC_DWC3_DEPCMDPAR1_DEPCFG_EPNUMBER_MASK, ep_data->epn);

	sys_write32(param0, base + UDC_DWC3_DEPCMDPAR0(ep_data->epn));
	sys_write32(param1, base + UDC_DWC3_DEPCMDPAR1(ep_data->epn));

	udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn), UDC_DWC3_DEPCMD_DEPCFG);
}

static void udc_dwc3_depcmd_ep_xfer_config(const struct device *const dev,
					   struct udc_dwc3_ep_data *const ep_data)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t reg;

	LOG_DBG("DepXferConfig: ep=0x%02x", ep_data->cfg.addr);

	reg = FIELD_PREP(UDC_DWC3_DEPCMDPAR0_DEPXFERCFG_NUMXFERRES_MASK, 1);
	sys_write32(reg, base + UDC_DWC3_DEPCMDPAR0(ep_data->epn));
	udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn), UDC_DWC3_DEPCMD_DEPXFERCFG);
}

static void udc_dwc3_depcmd_set_stall(const struct device *const dev,
				      struct udc_dwc3_ep_data *const ep_data)
{
	if (udc_dwc3_engine_owns(ep_data->cfg.addr)) {
		(void)udc_dwc3_engine_cmd(ep_data->cfg.addr, USB_ENGINE_DESC_CTRL_STALL);
		return;
	}
	if (udc_dwc3_ep_refuse_if_hw_owned(ep_data, "SetStall")) {
		return;
	}

	LOG_WRN("DepSetStall: ep=0x%02x", ep_data->cfg.addr);

	udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn), UDC_DWC3_DEPCMD_DEPSETSTALL);
}

static void udc_dwc3_depcmd_clear_stall(const struct device *const dev,
					struct udc_dwc3_ep_data *const ep_data)
{
	if (udc_dwc3_engine_owns(ep_data->cfg.addr)) {
		(void)udc_dwc3_engine_cmd(ep_data->cfg.addr, USB_ENGINE_DESC_CTRL_CLEAR);
		return;
	}
	if (udc_dwc3_ep_refuse_if_hw_owned(ep_data, "ClearStall")) {
		return;
	}

	LOG_INF("DepClearStall ep=0x%02x", ep_data->cfg.addr);

	udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn), UDC_DWC3_DEPCMD_DEPCSTALL);
}

static uint32_t udc_dwc3_depcmd_reg(const struct device *const dev,
				    const uint32_t addr, const uint32_t cmd,
				    const bool halt)
{
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	ARG_UNUSED(halt);
	return udc_dwc3_depcmd_mailbox(dev, addr, cmd);
#else
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t reg;
	uint32_t spins = 0U;
	unsigned int key = irq_lock();
	const int pause_rc = halt ? udc_dwc3_uvcmgr_pause_doorbell() : 0;

	udc_dwc3_iebm_depcmd_enter();
	udc_dwc3_depcmd_hw_doorbell_sync(base);
	sys_write32(cmd | UDC_DWC3_DEPCMD_CMDACT, base + addr);
	irq_unlock(key);

	do {
		reg = sys_read32(base + addr);
		if (++spins > 1000000U) {
			printk("DEPCMD 0x%03x never completed: cmd 0x%08x reg 0x%08x\n",
			       addr, cmd, reg);
			break;
		}
	} while ((reg & UDC_DWC3_DEPCMD_CMDACT) != 0);

	if (halt) {
		key = irq_lock();
		udc_dwc3_uvcmgr_resume_doorbell(pause_rc == 1);
		irq_unlock(key);
	}

	udc_dwc3_iebm_depcmd_done(dev);

	return reg;
#endif
}

static void udc_dwc3_depcmd_start_xfer_trb(const struct device *const dev,
					   struct udc_dwc3_ep_data *const ep_data,
					   volatile struct udc_dwc3_trb *const start)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uint32_t addr = UDC_DWC3_DEPCMD(ep_data->epn);
	const bool isoc = (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) ==
			  USB_EP_TYPE_ISO;
	uint32_t reg;

	if (udc_dwc3_ep_refuse_if_hw_owned(ep_data, "StartXfer")) {
		return;
	}
	if (!isoc && USB_EP_GET_IDX(ep_data->cfg.addr) != 0U &&
	    ep_data->xfer_active && ep_data->xferrscidx != 0U) {
		/* Already started on a non-control EP. A second StartXfer
		 * re-arms cpuQuiet and does not make Soft-IP re-fetch a
		 * parked HWO TRB. EP0 must still re-StartXfer for setup
		 * (81414ea6 skipped that → setup_pend=0 / GET_DESCRIPTOR
		 * -110 on an otherwise good snoop bit). */
		return;
	}

	/*
	 * REMOTEWAKEUP from U0 is illegal and can drop SS to Inactive.  Only
	 * request it when the link is already in a low-power state.
	 */
	reg = sys_read32(base + UDC_DWC3_DSTS);
	if ((reg & UDC_DWC3_DSTS_CONNECTSPD_MASK) == UDC_DWC3_DSTS_CONNECTSPD_SS) {
		const uint32_t lnkst = reg & UDC_DWC3_DSTS_USBLNKST_MASK;

		if (lnkst == UDC_DWC3_DSTS_USBLNKST_USB3_U1 ||
		    lnkst == UDC_DWC3_DSTS_USBLNKST_USB3_U2 ||
		    lnkst == UDC_DWC3_DSTS_USBLNKST_USB3_U3) {
			reg = sys_read32(base + UDC_DWC3_DCTL);
			reg &= ~UDC_DWC3_DCTL_ULSTCHNGREQ_MASK;
			reg |= UDC_DWC3_DCTL_ULSTCHNGREQ_REMOTEWAKEUP;
			sys_write32(reg, base + UDC_DWC3_DCTL);
		}
	}

	sys_write32(HI32((uintptr_t)start), base + UDC_DWC3_DEPCMDPAR0(ep_data->epn));
	sys_write32(LO32((uintptr_t)start), base + UDC_DWC3_DEPCMDPAR1(ep_data->epn));
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	if (USB_EP_GET_IDX(ep_data->cfg.addr) != 0U) {
		udc_dwc3_mbx_trb = LO32((uintptr_t)start);
	}
#endif
	/* Same-master fence: TRB + PAR must land before mailbox CMDACT. */
	udc_dwc3_trb_fence(start);
	{
		const uint32_t par0 = sys_read32(base + UDC_DWC3_DEPCMDPAR0(ep_data->epn));
		const uint32_t par1 = sys_read32(base + UDC_DWC3_DEPCMDPAR1(ep_data->epn));

		if (par1 != LO32((uintptr_t)start) || par0 != HI32((uintptr_t)start)) {
			printk("dwc3: PAR fence mismatch ep=0x%02x par=0x%08x/0x%08x trb=%p\n",
			       ep_data->cfg.addr, par0, par1, (void *)start);
		}
	}

	if (!isoc) {
		/*
		 * Check the command status: a StartXfer that fails (no
		 * transfer resource, CMDERR) must not leave xfer_active set,
		 * otherwise the RTL would be handed a dead xferrscidx.
		 */
		reg = udc_dwc3_depcmd_reg(dev, addr, UDC_DWC3_DEPCMD_DEPSTRTXFER, true);
		udc_dwc3_acm_note_cmd(ep_data->cfg.addr, UDC_DWC3_DEPCMD_DEPSTRTXFER, reg);
		if ((reg & UDC_DWC3_DEPCMD_STATUS_MASK) != UDC_DWC3_DEPCMD_STATUS_OK) {
			printk("dwc3: StartXfer FAILED ep=0x%02x reg=0x%08x (no resource?)\n",
			       ep_data->cfg.addr, reg);
			ep_data->xferrscidx = 0;
			ep_data->xfer_active = false;
			return;
		}
		ep_data->xferrscidx = FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, reg);
		ep_data->xfer_active = true;
		LOG_DBG("DepStartXfer done ep=0x%02x xferrscidx=0x%x",
			ep_data->cfg.addr, ep_data->xferrscidx);
		if (usb_engine_bulk_idx(ep_data->cfg.addr) >= 0) {
			const struct udc_dwc3_config *const cfg = dev->config;

			udc_dwc3_engine_program_ep(dev, ep_data->cfg.addr,
				(uint32_t)(DEVICE_MMIO_NAMED_GET(dev, base) +
					   UDC_DWC3_DEPCMD(ep_data->epn)),
				ep_data->xferrscidx,
				(uint32_t)(uintptr_t)cfg->evt_buf,
				CONFIG_UDC_DWC3_EVENTS_NUM * sizeof(uint32_t));
		}
		return;
	}

	/*
	 * Isochronous: do not StartXfer from ep_enable. Linux gadget.c:
	 * "Isochronous endpoints should NEVER be prestarted. We must wait
	 * for a XferNotReady event". lattice_usb23_isoc_arm() + NRDY handler
	 * perform StartXfer with EventParam UF.
	 */
	ep_data->xfer_active = false;
	ep_data->xferrscidx = 0;
	ARG_UNUSED(reg);
}

static void udc_dwc3_depcmd_start_xfer(const struct device *const dev,
				       struct udc_dwc3_ep_data *const ep_data)
{
	udc_dwc3_depcmd_start_xfer_trb(dev, ep_data, ep_data->trb_buf);
}

/*
 * Linux __dwc3_gadget_start_isoc: EventParam UF can be stale by the time we
 * run; refresh low 14 bits from DSTS.SOFFN and keep EventParam[15:14].
 */
static uint32_t udc_dwc3_isoc_refresh_uf(const struct device *const dev,
					 const uint32_t event_uf)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uint32_t soffn =
		FIELD_GET(UDC_DWC3_DSTS_SOFFN_MASK, sys_read32(base + UDC_DWC3_DSTS));
	const bool rollover = soffn < (event_uf & 0x3fffU);
	uint32_t uf = (event_uf & ~0x3fffU) | soffn;

	if (rollover) {
		uf = (uf + BIT(14)) & 0xffffU;
	}
	return uf;
}

static int udc_dwc3_isoc_start_with_uf(const struct device *const dev,
				       struct udc_dwc3_ep_data *const ep_data,
				       const uint32_t event_uf,
				       volatile struct udc_dwc3_trb *start)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uint32_t addr = UDC_DWC3_DEPCMD(ep_data->epn);
	/* Linux dep->interval = 1 << (bInterval - 1) — period in microframes. */
	const uint8_t binterval = ep_data->cfg.interval ? ep_data->cfg.interval : 1U;
	const uint32_t interval = 1U << (MIN(binterval, 14U) - 1U);
	const uint32_t cur_uf = udc_dwc3_isoc_refresh_uf(dev, event_uf);
	uint32_t reg = 0;

	if (start == NULL) {
		start = ep_data->trb_buf;
	}
	sys_write32(HI32((uintptr_t)start),
		    base + UDC_DWC3_DEPCMDPAR0(ep_data->epn));
	sys_write32(LO32((uintptr_t)start),
		    base + UDC_DWC3_DEPCMDPAR1(ep_data->epn));
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	udc_dwc3_mbx_trb = LO32((uintptr_t)start);
#endif

	/*
	 * Linux: uf = ALIGN(cur + interval*(i+1)). Soft-IP needs lead after
	 * NRDY enables it — keep UF_AHEAD ≥ a few SI.
	 */
	for (uint32_t i = 0U; i < UDC_DWC3_ISOC_START_RETRIES; i++) {
		const uint32_t uf =
			(cur_uf + interval * (UDC_DWC3_ISOC_START_UF_AHEAD + i * 8U)) &
			0xffffU;
		const uint32_t cmd = UDC_DWC3_DEPCMD_DEPSTRTXFER |
				     FIELD_PREP(UDC_DWC3_DEPCMD_CMDPARAM_MASK, uf);

		reg = udc_dwc3_depcmd_reg(dev, addr, cmd, true);
		if ((reg & UDC_DWC3_DEPCMD_STATUS_MASK) == UDC_DWC3_DEPCMD_STATUS_OK) {
			ep_data->xferrscidx =
				FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, reg);
			ep_data->xfer_active = true;
			DWC3_TRACE("dwc3: isoc StartXfer (NRDY) ep=0x%02x evt=%u cur=%u uf=%u idx=0x%x\n",
			       ep_data->cfg.addr, event_uf, cur_uf, uf,
			       ep_data->xferrscidx);
			return 0;
		}
		if ((reg & UDC_DWC3_DEPCMD_STATUS_MASK) !=
		    UDC_DWC3_DEPCMD_STATUS_BUSEXPIRY) {
			printk("dwc3: isoc StartXfer hard-fail ep=0x%02x uf=%u reg=0x%08x\n",
			       ep_data->cfg.addr, uf, reg);
			break;
		}
	}

	printk("dwc3: isoc StartXfer FAILED ep=0x%02x evt=%u cur=%u last=0x%08x\n",
	       ep_data->cfg.addr, event_uf, cur_uf, reg);
	ep_data->xferrscidx = 0;
	ep_data->xfer_active = false;
	return -EIO;
}

/*
 * Wipe Soft-IP data TRBs but keep the Link TRB that closes the ring. Used on
 * STREAMON/OFF so a restarted host session never consumes stale HWO pages.
 */
static void udc_dwc3_isoc_scrub_ring(struct udc_dwc3_ep_data *const ep_data)
{
	volatile struct udc_dwc3_trb *const trb = ep_data->trb_buf;
	const uint32_t link = CONFIG_UDC_DWC3_TRB_NUM - 1U;

	if (trb == NULL) {
		return;
	}

	for (uint32_t i = 0U; i < link; i++) {
		trb[i].ctrl = 0;
		trb[i].status = 0;
		trb[i].addr_lo = 0;
		trb[i].addr_hi = 0;
	}

	trb[link].ctrl = UDC_DWC3_TRB_CTRL_TRBCTL_LINK_TRB | UDC_DWC3_TRB_CTRL_HWO;
	trb[link].status = 0;
	trb[link].addr_lo = LO32((uintptr_t)ep_data->trb_buf);
	trb[link].addr_hi = HI32((uintptr_t)ep_data->trb_buf);

	ep_data->head = 0;
	ep_data->tail = 0;
	ep_data->full = false;
}

int lattice_usb23_isoc_arm(const struct device *dev, uint8_t ep_addr,
			   uintptr_t softip_base, uint32_t trb_addr,
			   uint32_t depcmd_addr)
{
	struct udc_dwc3_ep_data *const ep_data =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, ep_addr);

	if (ep_data == NULL || softip_base == 0U) {
		return -EINVAL;
	}
	if ((ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) != USB_EP_TYPE_ISO) {
		return -EINVAL;
	}

	/*
	 * Do NOT scrub the ring here (leaks Soft-IP pages). Enable Soft-IP now
	 * so frame-sync + HWO fill finish before the host's first XferNotReady.
	 * StartXfer stays deferred (Linux isoc model); only Soft-IP runs early.
	 * First-ffplay used to race sync (~33–50 ms) against the StartXfer UF
	 * window and show vq=0 until the second open.
	 */
	sys_write32(0U, softip_base + UDC_DWC3_SOFTIP_CTRL_OFF);

	udc_dwc3_isoc_arm.pending = true;
	udc_dwc3_isoc_arm.softip_base = softip_base;
	udc_dwc3_isoc_arm.trb_addr = trb_addr;
	udc_dwc3_isoc_arm.depcmd_addr = depcmd_addr;
	udc_dwc3_isoc_arm.ep_addr = ep_addr;
	ep_data->xfer_active = false;
	ep_data->xferrscidx = 0;

	sys_write32(UDC_DWC3_DEPCMD_DEPUPDXFER,
		    softip_base + UDC_DWC3_SOFTIP_DOORBELL_DATA_OFF);
	sys_write32(UDC_DWC3_SOFTIP_CTRL_ENABLE | UDC_DWC3_SOFTIP_CTRL_SHOULD_CONT,
		    softip_base + UDC_DWC3_SOFTIP_CTRL_OFF);

	/* Frame sync ≤50 ms + first SI fill. */
	for (uint32_t ms = 0U; ms < 80U; ms++) {
		if ((ep_data->trb_buf[0].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			break;
		}
		k_msleep(1);
	}
	/* Prefer a second HWO so StartXfer is not one-TRB-starved. */
	for (uint32_t ms = 0U; ms < 30U; ms++) {
		if ((ep_data->trb_buf[0].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U &&
		    (ep_data->trb_buf[1].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			break;
		}
		k_msleep(1);
	}

	DWC3_TRACE("dwc3: isoc armed+primed ep=0x%02x hwo0=%u hwo1=%u — wait NRDY\n",
	       ep_addr,
	       (ep_data->trb_buf[0].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U,
	       (ep_data->trb_buf[1].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U);
	return 0;
}

void lattice_usb23_isoc_disarm(const struct device *dev, uint8_t ep_addr)
{
	struct udc_dwc3_ep_data *const ep_data =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, ep_addr);
	const uintptr_t softip = udc_dwc3_isoc_arm.softip_base;
	const uint32_t xferrscidx = (ep_data != NULL) ? ep_data->xferrscidx : 0U;
	const bool xfer_active = (ep_data != NULL) && ep_data->xfer_active;

	udc_dwc3_isoc_arm.pending = false;

	/*
	 * Halt Soft-IP before EndXfer so it cannot race DEPCMD. Soft-IP
	 * enable-fall resets FID/EOF and walks the TRB ring to free pages
	 * still referenced by uncleared HWO slots (see TRBRamSink flush).
	 */
	if (softip != 0U) {
		sys_write32(0U, softip + UDC_DWC3_SOFTIP_CTRL_OFF);
		/* ~100 µs @ 75 MHz Soft-IP clock is plenty for ring reclaim. */
		k_busy_wait(100);
	}

	if (ep_data != NULL && xfer_active && xferrscidx != 0U) {
		(void)udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn),
				      UDC_DWC3_DEPCMD_DEPENDXFER |
					      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK,
							 xferrscidx));
		k_busy_wait(1000);
		DWC3_TRACE("dwc3: isoc EndXfer ep=0x%02x idx=0x%x\n",
		       ep_addr, xferrscidx);
	}

	if (ep_data != NULL) {
		/* Soft-IP flush already cleared slots; keep Link TRB healthy. */
		udc_dwc3_isoc_scrub_ring(ep_data);
		ep_data->xfer_active = false;
		ep_data->xferrscidx = 0;
	}

	if (ep_addr == udc_dwc3_isoc_arm.ep_addr) {
		udc_dwc3_isoc_arm.ep_addr = 0;
	}
}

/* Oldest armed data slot, starting at the sink's next-write index. */
UDC_DWC3_XIP static int udc_dwc3_isoc_hwo_slot(struct udc_dwc3_ep_data *const ep,
				  uint32_t start)
{
	const uint32_t n = CONFIG_UDC_DWC3_TRB_NUM - 1U;
	uint32_t i;

	if (ep->trb_buf == NULL || n == 0U) {
		return -1;
	}
	start %= n;
	for (i = 0U; i < n; i++) {
		const uint32_t slot = (start + i) % n;

		if ((ep->trb_buf[slot].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			return (int)slot;
		}
	}
	return -1;
}

UDC_DWC3_XIP static void udc_dwc3_isoc_arm_hold(bool on)
{
	const uintptr_t base = udc_dwc3_isoc_arm.softip_base;
	uint32_t sts;

	if (base == 0U) {
		return;
	}
	sts = sys_read32(base + UDC_DWC3_SOFTIP_CTRL_OFF);
	if (on) {
		sts |= UDC_DWC3_SOFTIP_CTRL_ARM_HOLD;
	} else {
		sts &= ~UDC_DWC3_SOFTIP_CTRL_ARM_HOLD;
	}
	sys_write32(sts, base + UDC_DWC3_SOFTIP_CTRL_OFF);
}

/*
 * The core ends an isoc transfer when the ring misses a service interval.
 * UpdateXfer does not revive it. Linux starts a new resource from
 * XferNotReady's microframe. Keep the sink's TRBs; do not drop ENABLE
 * (that flushes the ring).
 */
UDC_DWC3_XIP static void udc_dwc3_isoc_restart(const struct device *const dev,
				  struct udc_dwc3_ep_data *const ep_data,
				  uint32_t event_uf, bool already_ended)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uintptr_t softip = udc_dwc3_isoc_arm.softip_base;
	uint32_t rsc;
	uint32_t sts;
	uint32_t depupdxfer;
	int slot;
	static uint32_t n;
	static uint32_t last_print;

	if (ep_data == NULL || softip == 0U ||
	    udc_dwc3_isoc_arm.ep_addr != ep_data->cfg.addr ||
	    udc_dwc3_isoc_arm.pending) {
		return;
	}
	/* A short 0x82 post already ended this transfer and will StartXfer
	 * after its packet leaves. Do not start a second resource here. */
	if (!already_ended && udc_dwc3_isoc_arm.yield) {
		return;
	}

	udc_dwc3_isoc_arm_hold(true);
	if (already_ended) {
		goto start_at_hwo;
	}
	rsc = ep_data->xferrscidx;
	if (rsc == 0U) {
		rsc = FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK,
				sys_read32(base + UDC_DWC3_DEPCMD(ep_data->epn)));
	}
	if (rsc != 0U) {
		(void)udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn),
				      UDC_DWC3_DEPCMD_DEPENDXFER |
				      UDC_DWC3_DEPCMD_HIPRI_FORCERM |
				      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, rsc));
		k_busy_wait(200);
		ep_data->xfer_active = false;
		ep_data->xferrscidx = 0U;
	}
	if (udc_dwc3_isoc_arm.yield) {
		return;
	}

start_at_hwo:
	sts = sys_read32(softip + UDC_DWC3_SOFTIP_CTRL_OFF);
	slot = udc_dwc3_isoc_hwo_slot(ep_data, (sts >> 6) & 0xffU);
	if (slot < 0) {
		/* The only silent exit on this path: StartXfer failures print.
		 * armHold is on, so the sink commits no new HWO while a yield
		 * holds the transfer ended, and the core can have drained every
		 * slot by the time the post completes. */
		udc_dwc3_isoc_noslot++;
		udc_dwc3_isoc_arm_hold(false);
		return;
	}
	if (udc_dwc3_isoc_start_with_uf(dev, ep_data, event_uf,
					&ep_data->trb_buf[slot]) != 0) {
		udc_dwc3_isoc_arm_hold(false);
		return;
	}

	depupdxfer = UDC_DWC3_DEPCMD_DEPUPDXFER |
		     FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, ep_data->xferrscidx);
	sys_write32(depupdxfer, softip + UDC_DWC3_SOFTIP_DOORBELL_DATA_OFF);
	sys_write32(UDC_DWC3_SOFTIP_CTRL_ENABLE | UDC_DWC3_SOFTIP_CTRL_SHOULD_CONT,
		    softip + UDC_DWC3_SOFTIP_CTRL_OFF);
	n++;
	if ((k_uptime_get_32() - last_print) >= 1000U) {
		last_print = k_uptime_get_32();
		printk("dwc3: isoc restart ep=0x%02x slot=%d uf=%u idx=0x%x n=%u\n",
		       ep_data->cfg.addr, slot, event_uf, ep_data->xferrscidx, n);
	}
}

static void udc_dwc3_on_isoc_xfer_not_ready(const struct device *const dev,
					      const uint32_t evt_raw)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	const int epn = FIELD_GET(UDC_DWC3_DEPEVT_EPN_MASK, evt_raw);
	struct udc_dwc3_ep_data *const ep_data =
		(epn & 1) ? &cfg->ep_data_in[epn >> 1] : &cfg->ep_data_out[epn >> 1];
	const uint32_t cur_uf = FIELD_GET(UDC_DWC3_DEPEVT_PARAM_MASK, evt_raw);
	uint32_t depupdxfer;

	if (ep_data == NULL ||
	    (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) != USB_EP_TYPE_ISO) {
		return;
	}
	if (!USB_EP_DIR_IS_IN(ep_data->cfg.addr) ||
	    (CONFIG_UDC_DWC3_HW_IN_EP_MASK &
	     BIT(USB_EP_GET_IDX(ep_data->cfg.addr))) == 0U) {
		return;
	}
	if (udc_dwc3_isoc_arm.ep_addr != ep_data->cfg.addr) {
		return;
	}
	if (!udc_dwc3_isoc_arm.pending) {
		/* Transfer already ran. A later XferNotReady with the
		 * resource inactive is the core asking for a new StartXfer. */
		if ((evt_raw & UDC_DWC3_DEPEVT_STATUS_TRANSFER_ACTIVE) == 0U) {
			udc_dwc3_isoc_restart(dev, ep_data, cur_uf, false);
		}
		return;
	}
	if (ep_data->xfer_active) {
		return;
	}

	/*
	 * Soft-IP was already enabled and primed in isoc_arm (frame sync + HWO).
	 * Re-assert ENABLE without a disable pulse (that would re-enter sync and
	 * race the StartXfer UF again). Wait briefly if prime was slow.
	 */
	sys_write32(UDC_DWC3_SOFTIP_CTRL_ENABLE | UDC_DWC3_SOFTIP_CTRL_SHOULD_CONT,
		    udc_dwc3_isoc_arm.softip_base + UDC_DWC3_SOFTIP_CTRL_OFF);
	for (uint32_t i = 0U; i < UDC_DWC3_ISOC_PRIME_SPINS; i++) {
		if ((ep_data->trb_buf[0].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			break;
		}
	}

	if (udc_dwc3_isoc_start_with_uf(dev, ep_data, cur_uf, NULL) != 0) {
		sys_write32(0U, udc_dwc3_isoc_arm.softip_base + UDC_DWC3_SOFTIP_CTRL_OFF);
		return;
	}

	depupdxfer = UDC_DWC3_DEPCMD_DEPUPDXFER |
		     FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, ep_data->xferrscidx);
	sys_write32(depupdxfer,
		    udc_dwc3_isoc_arm.softip_base + UDC_DWC3_SOFTIP_DOORBELL_DATA_OFF);
	sys_write32(UDC_DWC3_SOFTIP_CTRL_ENABLE | UDC_DWC3_SOFTIP_CTRL_SHOULD_CONT,
		    udc_dwc3_isoc_arm.softip_base + UDC_DWC3_SOFTIP_CTRL_OFF);
	udc_dwc3_isoc_arm.pending = false;

	DWC3_TRACE("dwc3: isoc Soft-IP primed+StartXfer ep=0x%02x depupdxfer=0x%08x hwo0=%u\n",
	       ep_data->cfg.addr, depupdxfer,
	       (ep_data->trb_buf[0].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U);
}

static void udc_dwc3_depcmd_update_xfer(const struct device *const dev,
					struct udc_dwc3_ep_data *const ep_data)
{
	const uint32_t addr = UDC_DWC3_DEPCMD(ep_data->epn);
	uint32_t flags = 0;

	if (udc_dwc3_ep_refuse_if_hw_owned(ep_data, "UpdateXfer")) {
		return;
	}

	flags |= UDC_DWC3_DEPCMD_DEPUPDXFER;
	flags |= FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, ep_data->xferrscidx);

	if (ep_data->trb_buf != NULL) {
		udc_dwc3_trb_fence(&ep_data->trb_buf[ep_data->tail]);
#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
		if (USB_EP_GET_IDX(ep_data->cfg.addr) != 0U) {
			udc_dwc3_mbx_trb = LO32((uintptr_t)&ep_data->trb_buf[ep_data->tail]);
		}
#endif
	}

	/*
	 * Waited UpdateXfer (CMDACT=1) so the CPU has a completion the UsbMgr
	 * is excluded across. A No-Response write (CMDACT=0) left the shared
	 * command engine's busy window unobservable, and resume-before-wait
	 * let the RTL ring into that window. Use depcmd_reg so ACM CMDSTATUS
	 * is visible (depcmd_ex only returns XFERRSCIDX).
	 */
	{
		const uint32_t reg = udc_dwc3_depcmd_reg(dev, addr, flags, true);

		udc_dwc3_acm_note_cmd(ep_data->cfg.addr, flags, reg);
	}

	LOG_DBG("DepUpdateXfer done ep=0x%02x addr=0x%08x data=0x%08x",
		ep_data->cfg.addr, addr, flags);
}

UDC_DWC3_XIP static void udc_dwc3_depcmd_end_xfer(const struct device *const dev,
						  struct udc_dwc3_ep_data *const ep_data,
						  uint32_t flags)
{
	if (udc_dwc3_ep_refuse_if_hw_owned(ep_data, "EndXfer")) {
		return;
	}

	/*
	 * ForceRM=0. With ForceRM=1 the transfer was observed to stay active
	 * after EndTransfer, and the next StartTransfer acted on that stale
	 * state. CMDACT can clear before the teardown finishes, so wait 1 ms
	 * before the caller touches TRBs. Lattice lsc_usb_stop_xfer.
	 */
	flags &= ~UDC_DWC3_DEPCMD_HIPRI_FORCERM;
	flags |= FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, ep_data->xferrscidx);
	flags |= UDC_DWC3_DEPCMD_DEPENDXFER;

	udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn), flags);
	k_busy_wait(1000);

	LOG_DBG("DepEndXfer done ep=0x%02x", ep_data->cfg.addr);

	ep_data->head = ep_data->tail = 0;
	ep_data->xfer_active = false;
}

/*
 * DEPSTARTCFG allocates the pool of transfer resources the endpoints draw on.
 * Issue rsc_idx=0 after reset (control), and rsc_idx=2 once when the first
 * non-control endpoint is enabled for the selected configuration.
 */
static void udc_dwc3_depcmd_start_config(const struct device *const dev,
					 struct udc_dwc3_ep_data *const ep_data,
					 const uint32_t rsc_idx)
{
	uint32_t flags = 0;

	flags |= FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, rsc_idx);
	flags |= UDC_DWC3_DEPCMD_DEPSTARTCFG;

	udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn), flags);

	LOG_INF("DepStartConfig done ep=0x%02x rsc_idx=%u", ep_data->cfg.addr, rsc_idx);
}

/*
 * Return every buffer still on a CPU-managed ring to its class and reset the
 * ring bookkeeping. Runs after EndXfer on dequeue / disable.
 *
 * Before this, EndXfer zeroed head/tail but left net_buf[] slots, `full` and
 * `total` behind. After a bus reset the class re-armed on a ring that still
 * held its pre-reset buffers: the OUT completion poll "retired" a stale slot,
 * tail ran ahead of the real TRBs, and ACM came back with one byte per
 * transfer and a parked IN (0x82 nudge/backoff) while video was fine because
 * the handoff path scrubs its own ring. The class-side accounting (ACM
 * rx_outstanding, TX busy) is corrected by the -ECONNABORTED completions,
 * same as udc_ep_cancel_queued() does for buffers that never reached the ring.
 */
static void udc_dwc3_ring_flush(const struct device *const dev,
				struct udc_dwc3_ep_data *const ep_data)
{
	if (USB_EP_GET_IDX(ep_data->cfg.addr) == 0U || ep_data->trb_buf == NULL) {
		return;
	}

	for (uint32_t i = 0; i < CONFIG_UDC_DWC3_TRB_NUM; i++) {
		struct net_buf *const buf = ep_data->net_buf[i];

		if (buf == NULL) {
			continue;
		}
		ep_data->net_buf[i] = NULL;
#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
		if (ep_data->cfg.addr == 0x85) {
			struct udc_dwc3_data *const priv = udc_get_private(dev);

			/*
			 * Fast-lane pages are static (pool_id=0xff). unref
			 * walks net_buf_pool_get(0xff) and CPU-exceptions
			 * right after leftover EndXfer.
			 */
			if (priv->iebm_complete_cb != NULL &&
			    priv->iebm_complete_ep == ep_data->cfg.addr) {
				priv->iebm_complete_cb(dev, ep_data->cfg.addr,
						       priv->iebm_complete_user);
			}
			continue;
		}
#endif
		udc_submit_ep_event(dev, buf, -ECONNABORTED);
	}

	udc_dwc3_isoc_scrub_ring(ep_data);
	ep_data->total = 0;
}

/*
 * Hardware-owned endpoint handoff
 *
 * The UsbMgr RTL is the TRB engine for video: it fills the ring and rings
 * DEPCMD(UpdateXfer) itself. Zephyr configures the endpoint, starts one
 * transfer resource, and then hands the endpoint over. From that point until
 * STREAMOFF the UDC must not touch the ring or the doorbell of that endpoint
 * (see udc_dwc3_ep_refuse_if_hw_owned). Ownership comes back either through
 * lattice_usb23_ep_take_from_rtl() (orderly STREAMOFF) or a UDC-side revoke
 * (USB reset, disconnect, ep_disable, host CLEAR_FEATURE(HALT) on the bulk
 * video endpoint, which is how Linux/Windows uvcvideo signal STREAMOFF).
 */

static void udc_dwc3_hw_owned_notify(const struct device *const dev,
				     const uint8_t ep_addr, const char *const reason)
{
	struct udc_dwc3_data *const priv = udc_get_private(dev);

	for (size_t i = 0; i < ARRAY_SIZE(priv->hw_owner); i++) {
		if (priv->hw_owner[i].cb != NULL) {
			priv->hw_owner[i].cb(dev, ep_addr, reason, priv->hw_owner[i].user);
		}
	}
}

/*
 * Leave the ring empty and (for bulk) with a live transfer resource, so the
 * next give_to_rtl() hands the RTL a usable xferrscidx. Isochronous stays
 * deferred to XferNotReady (lattice_usb23_isoc_arm path).
 */
static void udc_dwc3_hw_owned_rearm(const struct device *const dev,
				    struct udc_dwc3_ep_data *const ep_data)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const bool isoc = (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) ==
			  USB_EP_TYPE_ISO;

	udc_dwc3_isoc_scrub_ring(ep_data);

	if (isoc || !ep_data->cfg.stat.enabled ||
	    (sys_read32(base + UDC_DWC3_DCTL) & UDC_DWC3_DCTL_RUNSTOP) == 0U) {
		return;
	}

	udc_dwc3_depcmd_start_xfer(dev, ep_data);
}

/* Clear ownership, end the RTL's transfer and leave the ring clean. */
static void udc_dwc3_hw_owned_release(const struct device *const dev,
				      struct udc_dwc3_ep_data *const ep_data,
				      const bool end_xfer)
{
	unsigned int key = irq_lock();

	ep_data->hw_owned = false;
	irq_unlock(key);

	if (end_xfer && ep_data->xfer_active && ep_data->xferrscidx != 0U) {
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
	}

	ep_data->xfer_active = false;
	ep_data->xferrscidx = 0;
	udc_dwc3_isoc_scrub_ring(ep_data);
}

/*
 * UDC-initiated revoke. The RTL may still be ringing the doorbell, so stop
 * UsbMgr first (same register isoc_disarm uses), then release. The owner is
 * told afterwards so it can stop the sensor pipeline from its own context.
 */
static void udc_dwc3_hw_owned_revoke(const struct device *const dev,
				     struct udc_dwc3_ep_data *const ep_data,
				     const char *const reason, const bool end_xfer)
{
	if (!ep_data->hw_owned) {
		return;
	}

	DWC3_TRACE("dwc3: ep 0x%02x <- RTL forced revoke (%s) evts=%u refused=%u\n",
	       ep_data->cfg.addr, reason, ep_data->hw_owned_evts, ep_data->hw_owned_refused);

#if CONFIG_UDC_DWC3_HW_IN_EP_MASK != 0
	/* Stop only the UsbMgr that drives this endpoint; the other camera keeps streaming */
	if (ep_data->hw_mgr_base != 0U) {
		sys_write32(0U, ep_data->hw_mgr_base + UDC_DWC3_UVCMGR_CONTROL_STATUS);
		/* ~100 us at the Soft-IP clock is enough for an in-flight doorbell */
		k_busy_wait(100);
	}
#endif

	udc_dwc3_hw_owned_release(dev, ep_data, end_xfer);
	udc_dwc3_hw_owned_notify(dev, ep_data->cfg.addr, reason);
}

static void udc_dwc3_hw_owned_revoke_all(const struct device *const dev,
					 const char *const reason)
{
	const struct udc_dwc3_config *const cfg = dev->config;

	for (int i = 1; i < cfg->num_in_eps; i++) {
		/* Reset/disconnect kill the resource pool: no EndXfer needed */
		udc_dwc3_hw_owned_revoke(dev, &cfg->ep_data_in[i], reason, false);
	}
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
/*
 * Deferred UsbEngine enable for RTL-owned video.
 *
 * The engine must come on once video doorbells are really flowing, so that its
 * BulkRing rather than the CPU posts the ACM IN (0x82) doorbells next to them.
 * It must NOT come on in the first moments after enumeration: a host that
 * probes the camera as soon as it appears (PipeWire does) reaches
 * lattice_usb23_ep_give_to_rtl() while EP0 is still busy, and enabling the
 * engine there left the device unable to take an address on every boot
 * (0 of 11 on tinyCLUNX33). The FLIR tree avoids this by enabling from its
 * video driver at a real STREAMON.
 *
 * So the handoff only schedules this, and the engine is enabled if, after the
 * delay, an RTL-owned video endpoint still has its stream manager running. A
 * short probe that has already stopped by then enables nothing. The engine
 * then stays on until USB reset/disconnect, as in the reference.
 */
#define UDC_DWC3_ENGINE_AUTO_DELAY_MS CONFIG_UDC_DWC3_ENGINE_AUTO_DELAY_MS

static const struct device *udc_dwc3_engine_auto_dev;

static void udc_dwc3_engine_auto_fn(struct k_work *work)
{
	const struct device *const dev = udc_dwc3_engine_auto_dev;
	const struct udc_dwc3_config *cfg;
	uint32_t mask = CONFIG_UDC_DWC3_HW_IN_EP_MASK;

	ARG_UNUSED(work);
	if (dev == NULL || udc_dwc3_engine_enabled()) {
		return;
	}
	cfg = dev->config;
	while (mask != 0U) {
		const uint8_t idx = (uint8_t)__builtin_ctz(mask);
		const struct udc_dwc3_ep_data *ep;

		mask &= ~BIT(idx);
		if (idx >= cfg->num_in_eps) {
			continue;
		}
		ep = &cfg->ep_data_in[idx];
		if (ep->hw_owned && ep->hw_mgr_base != 0U &&
		    (sys_read32(ep->hw_mgr_base + UDC_DWC3_UVCMGR_CONTROL_STATUS) &
		     BIT(0)) != 0U) {
			udc_dwc3_engine_go();
			return;
		}
	}
}

static K_WORK_DELAYABLE_DEFINE(udc_dwc3_engine_auto_work, udc_dwc3_engine_auto_fn);
#endif

int lattice_usb23_ep_give_to_rtl(const struct device *dev, uint8_t ep_addr,
				 uintptr_t mgr_base, uint32_t *depupdxfer)
{
	struct udc_dwc3_ep_data *const ep_data =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, ep_addr);
	const bool isoc = ep_data != NULL &&
			  (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) ==
				  USB_EP_TYPE_ISO;
	unsigned int key;

	if (ep_data == NULL || !USB_EP_DIR_IS_IN(ep_addr) || USB_EP_GET_IDX(ep_addr) == 0U) {
		return -EINVAL;
	}

	/*
	 * Only endpoints whose DEPEVTs were masked at DEPCFG time may be
	 * handed off: on any other endpoint the CPU would pop the RTL's TRBs.
	 */
	if (!udc_dwc3_ep_is_hw_in(ep_data)) {
		DWC3_TRACE("dwc3: ep 0x%02x not in UDC_DWC3_HW_IN_EP_MASK, cannot give to RTL\n",
		       ep_addr);
		return -EACCES;
	}

	if (!ep_data->cfg.stat.enabled) {
		return -ENODEV;
	}

	if (ep_data->hw_owned) {
		return -EALREADY;
	}

	for (uint32_t i = 0; i < CONFIG_UDC_DWC3_TRB_NUM; i++) {
		if (ep_data->net_buf[i] != NULL) {
			DWC3_TRACE("dwc3: ep 0x%02x has CPU buffers queued, cannot give to RTL\n",
			       ep_addr);
			return -EBUSY;
		}
	}

	if (!isoc && !ep_data->xfer_active) {
		udc_dwc3_hw_owned_rearm(dev, ep_data);
		if (!ep_data->xfer_active) {
			DWC3_TRACE("dwc3: ep 0x%02x has no live transfer resource\n", ep_addr);
			return -EIO;
		}
	}

	key = irq_lock();
	ep_data->hw_owned = true;
	ep_data->hw_mgr_base = (mm_reg_t)mgr_base;
	ep_data->hw_owned_evts = 0;
	irq_unlock(key);

	if (depupdxfer != NULL) {
		*depupdxfer = UDC_DWC3_DEPCMD_DEPUPDXFER |
			      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, ep_data->xferrscidx);
	}

	DWC3_TRACE("dwc3: ep 0x%02x -> RTL (xferrscidx=0x%x)\n", ep_addr, ep_data->xferrscidx);

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
	/*
	 * A video endpoint has just been handed to the RTL, so video doorbells
	 * are about to start: switch the UsbEngine on so its BulkRing, not the
	 * CPU, posts the ACM IN (0x82) doorbells through the arbiter alongside
	 * them. The FLIR tree makes this call from its video driver right after
	 * starting the stream manager; here it is deferred and re-checked, see
	 * udc_dwc3_engine_auto_fn().
	 */
	udc_dwc3_engine_auto_dev = dev;
	if (UDC_DWC3_ENGINE_AUTO_DELAY_MS != 0) {
		(void)k_work_reschedule(&udc_dwc3_engine_auto_work,
					K_MSEC(UDC_DWC3_ENGINE_AUTO_DELAY_MS));
	}
#endif

	return 0;
}

int lattice_usb23_ep_take_from_rtl(const struct device *dev, uint8_t ep_addr)
{
	struct udc_dwc3_ep_data *const ep_data =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, ep_addr);

	if (ep_data == NULL) {
		return -EINVAL;
	}

	if (!ep_data->hw_owned) {
		return -EALREADY;
	}

	DWC3_TRACE("dwc3: ep 0x%02x <- RTL (stream off) evts=%u refused=%u\n", ep_addr,
	       ep_data->hw_owned_evts, ep_data->hw_owned_refused);

	udc_dwc3_hw_owned_release(dev, ep_data, true);
	udc_dwc3_hw_owned_rearm(dev, ep_data);

	return 0;
}

bool lattice_usb23_ep_is_rtl_owned(const struct device *dev, uint8_t ep_addr)
{
	const struct udc_dwc3_ep_data *const ep_data =
		(const struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, ep_addr);

	return ep_data != NULL && ep_data->hw_owned;
}

int lattice_usb23_set_hw_owner_cb(const struct device *dev,
				  void (*cb)(const struct device *dev, uint8_t ep_addr,
					     const char *reason, void *user),
				  void *user)
{
	struct udc_dwc3_data *const priv = udc_get_private(dev);

	for (size_t i = 0; i < ARRAY_SIZE(priv->hw_owner); i++) {
		if (priv->hw_owner[i].cb == NULL || priv->hw_owner[i].user == user) {
			priv->hw_owner[i].cb = cb;
			priv->hw_owner[i].user = user;
			return 0;
		}
	}

	return -ENOMEM;
}

/* One EndXfer to free the enable-time empty StartXfer. Later 0x85
 * pages keep the transfer resource and use UpdateXfer.
 */
static bool iebm_uvc_unparked;

int lattice_usb23_set_iebm_complete_cb(const struct device *dev, uint8_t ep_addr,
				       void (*cb)(const struct device *dev, uint8_t ep_addr,
						  void *user),
				       void *user)
{
	struct udc_dwc3_data *const priv = udc_get_private(dev);

	priv->iebm_complete_cb = cb;
	priv->iebm_complete_user = user;
	priv->iebm_complete_ep = ep_addr;
	if (cb == NULL) {
		iebm_uvc_unparked = false;
#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
		{
			unsigned int key = irq_lock();

			iebm_fast.ep = NULL;
			iebm_fast.refill = NULL;
			iebm_fast.user = NULL;
			iebm_fast.kick_pending = false;
			iebm_fast.swq_w = 0;
			iebm_fast.swq_r = 0;
			irq_unlock(key);
		}
#endif
	} else {
#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
		unsigned int key = irq_lock();

		iebm_fast.ep = (struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, ep_addr);
		iebm_fast.kick_pending = false;
		iebm_fast.swq_w = 0;
		iebm_fast.swq_r = 0;
		irq_unlock(key);
#endif
	}
	return 0;
}

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
int lattice_usb23_set_iebm_refill_cb(const struct device *dev,
				     int (*refill)(const struct device *dev, void *user),
				     void *user)
{
	unsigned int key = irq_lock();

	ARG_UNUSED(dev);
	iebm_fast.refill = refill;
	iebm_fast.user = user;
	irq_unlock(key);
	return 0;
}

static void udc_dwc3_iebm_depcmd_enter(void)
{
	iebm_fast.depcmd_active = true;
}

/* Interrupts locked by the caller. */
static ALWAYS_INLINE bool udc_dwc3_iebm_fast_ready_locked(void)
{
	struct udc_dwc3_ep_data *const ep_data = iebm_fast.ep;

	if (ep_data == NULL || iebm_fast.refill == NULL || ep_data->trb_buf == NULL) {
		return false;
	}
	if (ep_data->cfg.stat.halted || !ep_data->cfg.stat.enabled || ep_data->hw_owned) {
		return false;
	}
	/* Never interleave with a sysworkq buffer: keep page order. Inline
	 * list peek: caller holds irq_lock, k_fifo_peek_head is cold XIP code.
	 */
	return sys_sflist_peek_head(&ep_data->cfg.fifo._queue.data_q) == NULL;
}

bool lattice_usb23_iebm_fast_ready(const struct device *dev)
{
	unsigned int key = irq_lock();
	bool ready;

	ARG_UNUSED(dev);
	ready = udc_dwc3_iebm_fast_ready_locked();
	irq_unlock(key);
	return ready;
}

/* Interrupts locked by the caller. One CmdAct=1 UpdateXfer on the video EP. */
__ramfunc static void udc_dwc3_iebm_fast_kick_locked(const struct device *const dev)
{
	struct udc_dwc3_ep_data *const ep_data = iebm_fast.ep;
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t addr;
	uint32_t cmd;
	uint32_t reg;
	uint32_t spins = 0U;

	if (ep_data == NULL || !ep_data->xfer_active) {
		return;
	}
	if (iebm_fast.depcmd_active) {
		iebm_fast.kick_pending = true;
		iebm_fast.kicks_deferred++;
		return;
	}

	addr = UDC_DWC3_DEPCMD(ep_data->epn);
	cmd = UDC_DWC3_DEPCMD_DEPUPDXFER |
	      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, ep_data->xferrscidx) |
	      UDC_DWC3_DEPCMD_CMDACT;

	iebm_fast.depcmd_active = true;
	sys_write32(cmd, base + addr);
	do {
		reg = sys_read32(base + addr);
		if (++spins > 200000U) {
			iebm_fast.kick_err++;
			break;
		}
	} while ((reg & UDC_DWC3_DEPCMD_CMDACT) != 0U);
	iebm_fast.depcmd_active = false;
	iebm_fast.kicks++;
	if (spins > iebm_fast.kick_spin_max) {
		iebm_fast.kick_spin_max = spins;
	}
	if ((reg & UDC_DWC3_DEPCMD_STATUS_MASK) != UDC_DWC3_DEPCMD_STATUS_OK) {
		iebm_fast.kick_err++;
	}
}

static void udc_dwc3_iebm_depcmd_done(const struct device *dev)
{
	unsigned int key = irq_lock();

	iebm_fast.depcmd_active = false;
	if (iebm_fast.kick_pending) {
		iebm_fast.kick_pending = false;
		udc_dwc3_iebm_fast_kick_locked(dev);
	}
	irq_unlock(key);
}

void lattice_usb23_iebm_kick(const struct device *dev)
{
	unsigned int key = irq_lock();

	udc_dwc3_iebm_fast_kick_locked(dev);
	irq_unlock(key);
}

/*
 * Push one IEBM page TRB. Interrupts locked by the caller (refill hook).
 * IOC on every page and CHN clear: each page is a finished packet, the
 * Lattice bulk IN template.
 */
__ramfunc int lattice_usb23_iebm_fast_push(const struct device *dev, struct net_buf *buf,
					   bool eof)
{
	struct udc_dwc3_ep_data *const ep_data = iebm_fast.ep;
	uint32_t ctrl = UDC_DWC3_TRB_CTRL_HWO |
			UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL | UDC_DWC3_TRB_CTRL_IOC;
	uint32_t slot;

	if (ep_data == NULL || ep_data->full || buf == NULL || buf->len == 0U) {
		return -EBUSY;
	}

	/*
	 * Enable-time StartXfer parks an empty video ring. One EndXfer frees
	 * that stale resource, then the first page gets its own StartXfer.
	 * Same sequence as trb_bulk(); here it runs with interrupts locked.
	 */
	if (ep_data->xfer_active && !iebm_uvc_unparked &&
	    udc_dwc3_ring_data_hwo_mask(ep_data) == 0U) {
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
		iebm_uvc_unparked = true;
	}

	ep_data->total += buf->len;
	if (eof) {
		ep_data->total = 0;
	}

	slot = ep_data->head;
	udc_dwc3_push_trb(dev, ep_data, buf, ctrl);
	iebm_fast.pushed++;

	if (!ep_data->xfer_active) {
		/* After EndXfer the resource is gone: StartXfer at this page. */
		udc_dwc3_depcmd_start_xfer_trb(dev, ep_data, &ep_data->trb_buf[slot]);
		iebm_fast.started = true;
		iebm_fast.starts++;
		/* Interrupts locked: no printk (see fast_health). */
		iebm_fast.last_start_slot = slot;
		iebm_fast.last_start_idx = ep_data->xferrscidx;
	}
	return 0;
}

/*
 * Retire every HWO=0 page at the tail (HAND_OVER via the complete cb), then
 * let the video driver push whatever IEBM has ready and ring UpdateXfer once.
 * Interrupts locked by the caller. Returns the number of pages retired.
 */
__ramfunc static int udc_dwc3_iebm_fast_service(const struct device *dev)
{
	struct udc_dwc3_ep_data *const ep_data = iebm_fast.ep;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	int retired = 0;
	uint32_t t0;
	uint32_t t1;

	if (ep_data == NULL || ep_data->trb_buf == NULL) {
		return 0;
	}

	iebm_fast.n_service++;
	t0 = k_cycle_get_32();
	while (ep_data->net_buf[ep_data->tail] != NULL) {
		volatile struct udc_dwc3_trb *const trb = &ep_data->trb_buf[ep_data->tail];
		struct net_buf *buf;

		if ((trb->ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			break;
		}
		buf = udc_dwc3_pop_trb(dev, ep_data);
		if (buf == NULL) {
			break;
		}
		if (priv->iebm_complete_cb != NULL &&
		    priv->iebm_complete_ep == ep_data->cfg.addr) {
			priv->iebm_complete_cb(dev, ep_data->cfg.addr, priv->iebm_complete_user);
		}
		/*
		 * Fast-lane net_bufs are static, owned by the video driver
		 * (tvai_uvcmgr_iebm.c) and recycled after this pop: no unref.
		 */
		retired++;
	}
	iebm_fast.retired += retired;
	t1 = k_cycle_get_32();
	iebm_fast.cyc_retire += t1 - t0;

	if (udc_dwc3_iebm_fast_ready_locked()) {
		int pushed;

		iebm_fast.started = false;
		pushed = iebm_fast.refill(dev, iebm_fast.user);
		t0 = k_cycle_get_32();
		iebm_fast.cyc_refill += t0 - t1;
		/*
		 * UpdateXfer after every batch, also right after a StartXfer:
		 * pages pushed behind the start slot may have been fetched as
		 * HWO=0 already and parked the endpoint.
		 */
		if (pushed > 0) {
			udc_dwc3_iebm_fast_kick_locked(dev);
			iebm_fast.cyc_kick += k_cycle_get_32() - t0;
		}
	}

	return retired;
}

/* Non-video ring diagnostics: why an ACM completion did not retire. */
static uint32_t udc_dwc3_nv_drop_nb_null;
static uint32_t udc_dwc3_nv_drop_hwo;
static uint32_t udc_dwc3_nv_full;
static uint32_t udc_dwc3_nv_retake;
static uint16_t udc_dwc3_nv_evt[8]; /* rs17e: 16 -> 8; rs18: u16 for RAM */

static void udc_dwc3_nv_ep_dump(const struct udc_dwc3_ep_data *ep_data)
{
	uint32_t nb = 0U;

	if (ep_data->trb_buf == NULL || !ep_data->cfg.stat.enabled) {
		return;
	}
	for (uint32_t i = 0U; i < CONFIG_UDC_DWC3_TRB_NUM - 1U; i++) {
		nb += ep_data->net_buf[i] != NULL;
	}
	DWC3_STATS(" %02x:xa=%u hd=%u tl=%u f=%u hwo=0x%x nb=%u", ep_data->cfg.addr,
	       ep_data->xfer_active, ep_data->head, ep_data->tail, ep_data->full,
	       udc_dwc3_ring_data_hwo_mask(ep_data), nb);
}

void lattice_usb23_iebm_fast_health(const struct device *dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;

	DWC3_STATS("nv: drop_nb=%u drop_hwo=%u full=%u retake=%u ev:",
	       udc_dwc3_nv_drop_nb_null, udc_dwc3_nv_drop_hwo, udc_dwc3_nv_full,
	       udc_dwc3_nv_retake);
	for (uint32_t i = 0U; i < 8U; i++) {
		if (udc_dwc3_nv_evt[i] != 0U) {
			DWC3_STATS(" %u=%u", i, udc_dwc3_nv_evt[i]);
		}
	}
	DWC3_STATS("\nnv-ep:");
	for (int i = 1; i < cfg->num_in_eps; i++) {
		if (cfg->ep_data_in[i].cfg.addr != 0x85) {
			udc_dwc3_nv_ep_dump(&cfg->ep_data_in[i]);
		}
	}
	for (int i = 1; i < cfg->num_out_eps; i++) {
		udc_dwc3_nv_ep_dump(&cfg->ep_data_out[i]);
	}
	DWC3_STATS("\n");
	DWC3_STATS("iebm-fast: isr=%u evts=%u ret=%u push=%u starts=%u(slot=%u idx=0x%x) kicks=%u def=%u spin_max=%u err=%u ovf=%u swq=%u full=%u\n",
	       iebm_fast.isr_calls, iebm_fast.isr_evts, iebm_fast.retired, iebm_fast.pushed,
	       iebm_fast.starts, iebm_fast.last_start_slot, iebm_fast.last_start_idx,
	       iebm_fast.kicks, iebm_fast.kicks_deferred,
	       iebm_fast.kick_spin_max, iebm_fast.kick_err, udc_dwc3_evt_errors.overflow,
	       iebm_fast.swq_push, iebm_fast.swq_full);
	DWC3_STATS("iebm-cyc: svc=%u retire/svc=%u refill/svc=%u kick/kick=%u evt_thr=%u cyc/evt=%u\n",
	       iebm_fast.n_service,
	       iebm_fast.n_service ? iebm_fast.cyc_retire / iebm_fast.n_service : 0U,
	       iebm_fast.n_service ? iebm_fast.cyc_refill / iebm_fast.n_service : 0U,
	       iebm_fast.kicks ? iebm_fast.cyc_kick / iebm_fast.kicks : 0U,
	       iebm_fast.n_evt_thread,
	       iebm_fast.n_evt_thread ? iebm_fast.cyc_evt_thread / iebm_fast.n_evt_thread : 0U);
}
#else /* CONFIG_UDC_DWC3_RTL_DOORBELL — ACM/RAW ring counters only */
static uint32_t udc_dwc3_nv_drop_nb_null;
static uint32_t udc_dwc3_nv_drop_hwo;
static uint32_t udc_dwc3_nv_full;
static uint32_t udc_dwc3_nv_retake;
static uint16_t udc_dwc3_nv_evt[8]; /* rs17e: 16 -> 8; rs18: u16 for RAM */
#endif /* !CONFIG_UDC_DWC3_RTL_DOORBELL */

int lattice_usb23_iebm_abort(const struct device *dev, uint8_t ep_addr)
{
#if defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	ARG_UNUSED(dev);
	ARG_UNUSED(ep_addr);
	return 0;
#else
	struct udc_dwc3_ep_data *const ep_data =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, ep_addr);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	unsigned int key;
	uint32_t leftover = 0U;
	uint32_t spins = 0U;
	bool did_end = false;
	bool did_rearm = false;

	if (ep_data == NULL || ep_addr == 0U) {
		return -EINVAL;
	}

	key = irq_lock();
	/* Detach the ISR fast lane before touching DEPCMD on 0x85. */
	iebm_fast.ep = NULL;
	iebm_fast.refill = NULL;
	iebm_fast.user = NULL;
	iebm_fast.kick_pending = false;
	iebm_fast.swq_w = 0;
	iebm_fast.swq_r = 0;
	iebm_uvc_unparked = false;
	while ((sys_read32(base + UDC_DWC3_DEPCMD(ep_data->epn)) &
		UDC_DWC3_DEPCMD_CMDACT) != 0U) {
		if (++spins > 200000U) {
			break;
		}
	}
	iebm_fast.depcmd_active = false;

	/* One EndXfer at STREAMOFF only. Do not EndXfer ACM. */
	if (ep_data->xfer_active && ep_data->xferrscidx != 0U) {
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
		did_end = true;
	}
	ep_data->xfer_active = false;
	ep_data->xferrscidx = 0;
	for (uint32_t i = 0U; i < CONFIG_UDC_DWC3_TRB_NUM; i++) {
		leftover += ep_data->net_buf[i] != NULL;
	}
	udc_dwc3_ring_flush(dev, ep_data);
	/* Match SET_CONFIG: empty StartXfer so the next STREAMON can unpark.
	 * Skip a halted EP — host STREAMOFF often CLEAR_FEATURE(HALT) first.
	 */
	if (ep_data->cfg.stat.enabled && !ep_data->cfg.stat.halted) {
		udc_dwc3_depcmd_start_xfer(dev, ep_data);
		did_rearm = true;
	}
	irq_unlock(key);
	DWC3_TRACE("dwc3: 0x%02x leftover EndXfer=%d drop=%u rearm=%d xa=%d idx=0x%x\n",
	       ep_addr, did_end, leftover, did_rearm, ep_data->xfer_active,
	       ep_data->xferrscidx);
	return 0;
#endif
}

__ramfunc int lattice_usb23_iebm_retire(const struct device *dev, uint8_t ep_addr)
{
#if defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	ARG_UNUSED(dev);
	ARG_UNUSED(ep_addr);
	return 0;
#else
	unsigned int key;
	int n;

	if (iebm_fast.ep == NULL || iebm_fast.ep->cfg.addr != ep_addr) {
		return 0;
	}

	key = irq_lock();
	n = udc_dwc3_iebm_fast_service(dev);
	irq_unlock(key);
	return n;
#endif
}

/*
 * Transfer Requests (TRB)
 *
 * DWC3 receives transfer requests from this driver through a shared memory
 * buffer, resubmitted upon every new transfer (through either Start or
 * Update command).
 */

static void udc_dwc3_trb_norm_init(const struct device *const dev,
				   struct udc_dwc3_ep_data *const ep_data)
{
	volatile struct udc_dwc3_trb *const trb = ep_data->trb_buf;
	const uint32_t i = CONFIG_UDC_DWC3_TRB_NUM - 1;
	const bool isoc = (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) ==
			  USB_EP_TYPE_ISO;

	LOG_DBG("Initializing normal TRB");

	/* TRB0 that prevents the transfer to be started (until it is overwritten) */
	trb[0].ctrl = 0;

	/* TRB LINK that loops the ring buffer back to the beginning */
	trb[i].ctrl = UDC_DWC3_TRB_CTRL_TRBCTL_LINK_TRB | UDC_DWC3_TRB_CTRL_HWO;
	trb[i].addr_lo = LO32((uintptr_t)ep_data->trb_buf);
	trb[i].addr_hi = HI32((uintptr_t)ep_data->trb_buf);

	/*
	 * Isochronous Soft-IP: defer StartXfer until uvcmanager arms TPG +
	 * Soft-IP (lattice_usb23_isoc_start_xfer). Early StartXfer expires
	 * before the first HWO TRB exists → permanent MissedIsoc / 0 fps.
	 */
	if (isoc) {
		ep_data->xfer_active = false;
		ep_data->xferrscidx = 0;
		DWC3_TRACE("dwc3: isoc ep=0x%02x TRB ring ready (StartXfer deferred)\n",
		       ep_data->cfg.addr);
		return;
	}

	/* Bulk/int: start the transfer now, update it later */
	udc_dwc3_depcmd_start_xfer(dev, ep_data);
}

static void udc_dwc3_trb_ctrl_out(const struct device *const dev,
				  struct net_buf *const buf,
				  const uint32_t ctrl)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_out[0];
	volatile struct udc_dwc3_trb *const trb = ep_data->trb_buf;

	trb[0].addr_lo = LO32((uintptr_t)buf->data);
	trb[0].addr_hi = HI32((uintptr_t)buf->data);
	trb[0].status = buf->size;
	trb[0].ctrl = ctrl | UDC_DWC3_TRB_CTRL_LST | UDC_DWC3_TRB_CTRL_HWO;

	udc_dwc3_depcmd_start_xfer(dev, ep_data);
}

/*
 * Bounce large EP0 IN through uncached SRAM. Must be volatile: otherwise the
 * compiler can DCE memcpy/patch stores because only the DMA address is
 * consumed in C (hardware reads the payload).
 */
/*
 * 768 covers the SuperSpeed configuration descriptor of ACM + UVC + ACM
 * (~420 bytes) with the 64-byte DMA offset. Larger EP0 IN payloads fall back
 * to direct DMA from the class buffer (see the size check below). The rest of
 * the 8 KiB USB RAM goes to the UDC buffer pool.
 */
static __nocache volatile uint8_t udc_dwc3_ep0_in_bounce[768] __aligned(64);

/*
 * Lattice USB23 EP0 has been observed to deliver config blobs where a few
 * UVC VS fields are OR-corrupted on the wire (e.g. 640x480 -> 642x484,
 * wTotalLength 0x0072 -> 0x0272) even when the source buffer was correct.
 * Re-assert BA81 frame geometry and VS input-header fields in the bounce
 * buffer immediately before DMA.
 */
static void udc_dwc3_ep0_patch_uvc_config(volatile uint8_t *buf, size_t len)
{
	for (size_t i = 0; i + 13 <= len; i++) {
		uint8_t bl = buf[i];
		uint8_t ep;

		/* VS Input Header: subtype 1 with bulk IN (CDC may claim 0x81/0x82) */
		if (bl < 13 || (size_t)bl + i > len || buf[i + 1] != 0x24 ||
		    buf[i + 2] != 0x01) {
			continue;
		}
		ep = buf[i + 6];
		if (ep != 0x81 && ep != 0x82 && ep != 0x83 && ep != 0x84) {
			continue;
		}

		/*
		 * wTotalLength: the header and the class-specific descriptors
		 * after it. Recomputed, not masked, so it stays right above
		 * 255 bytes; Windows refuses the camera when it is wrong.
		 */
		size_t total = 0;

		for (size_t p = i; p + 2 <= len && buf[p] != 0 &&
				   (buf[p + 1] == 0x24 || buf[p + 1] == 0x26);
		     p += buf[p]) {
			total += buf[p];
		}
		buf[i + 4] = total & 0xff;
		buf[i + 5] = total >> 8;
		buf[i + 7] = 0x00; /* bmInfo */
		buf[i + 9] = 0x00; /* bStillCaptureMethod */
		/* Both UVC functions use OT id 5; keep VS link consistent. */
		buf[i + 8] = 0x05;
	}

	/* Bulk EP: Soft-IP OR-corrupts bDescriptorType 0x05 -> 0x07 at some offs */
	for (size_t i = 0; i + 7 <= len; i++) {
		if (buf[i] == 0x07 && (buf[i + 1] == 0x05 || buf[i + 1] == 0x07) &&
		    (buf[i + 2] == 0x81 || buf[i + 2] == 0x82 ||
		     buf[i + 2] == 0x83 || buf[i + 2] == 0x84) &&
		    (buf[i + 3] == 0x02 || buf[i + 3] == 0x06)) {
			buf[i + 1] = 0x05; /* USB_DESC_ENDPOINT */
			buf[i + 3] = 0x02; /* bulk */
		}
	}

	for (size_t i = 0; i + 27 <= len; i++) {
		/* Uncompressed format with BA81 GUID */
		if (!(buf[i] == 0x1b && buf[i + 1] == 0x24 && buf[i + 2] == 0x04 &&
		      buf[i + 5] == 'B' && buf[i + 6] == 'A' && buf[i + 7] == '8' &&
		      buf[i + 8] == '1')) {
			continue;
		}

		uint8_t nframes = buf[i + 4];
		size_t p = i + buf[i];
		uint8_t fi = 1;

		while (nframes-- > 0 && p + 9 <= len && buf[p] != 0) {
			/* Accept type 0x24 or corrupted 0x26 */
			if ((buf[p + 1] == 0x24 || buf[p + 1] == 0x26) &&
			    buf[p + 2] == 0x05) {
				uint16_t w = buf[p + 5] | ((uint16_t)buf[p + 6] << 8);
				uint16_t h = buf[p + 7] | ((uint16_t)buf[p + 8] << 8);

				buf[p + 1] = 0x24;
				buf[p + 3] = fi;
				if (h == 1080 || h == 1084 || w == 1920 || w == 1924 ||
				    (w & ~0x4U) == 1920) {
					buf[p + 5] = (uint8_t)(1920);
					buf[p + 6] = (uint8_t)(1920 >> 8);
					buf[p + 7] = (uint8_t)(1080);
					buf[p + 8] = (uint8_t)(1080 >> 8);
				} else if (h == 480 || h == 484 || w == 640 || w == 642 ||
					   w == 644 || (w & ~0x6U) == 640) {
					buf[p + 5] = (uint8_t)(640);
					buf[p + 6] = (uint8_t)(640 >> 8);
					buf[p + 7] = (uint8_t)(480);
					buf[p + 8] = (uint8_t)(480 >> 8);
				} else if (h == 720 || w == 1284) {
					buf[p + 5] = (uint8_t)(1280);
					buf[p + 6] = (uint8_t)(1280 >> 8);
					buf[p + 7] = (uint8_t)(720);
					buf[p + 8] = (uint8_t)(720 >> 8);
				}
				fi++;
			}
			p += buf[p];
		}
	}
}

static void udc_dwc3_ep0_copy_to_bounce(volatile uint8_t *dst, const uint8_t *src,
					size_t len)
{
	for (size_t i = 0; i < len; i++) {
		dst[i] = src[i];
	}
}

static void udc_dwc3_trb_ctrl_in(const struct device *const dev,
				 struct net_buf *const buf,
				 const uint32_t ctrl)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_in[0];
	volatile struct udc_dwc3_trb *const trb = ep_data->trb_buf;
	const uint8_t *dma_data = buf->data;
	uint32_t dma_len = buf->len;

	memset((void *)trb, 0, sizeof(*trb) * CONFIG_UDC_DWC3_TRB_NUM);

	/*
	 * Keep EP0 DMA 64-byte aligned (DWC3 requirement). Offset 64 relocates
	 * the payload in nocache SRAM; UVC geometry fields still sit on odd
	 * byte lanes by USB descriptor layout.
	 */
	enum { EP0_BOUNCE_OFF = 64 };

	if (buf->len > 0 &&
	    buf->len + EP0_BOUNCE_OFF <= sizeof(udc_dwc3_ep0_in_bounce) &&
	    (ctrl & UDC_DWC3_TRB_CTRL_TRBCTL_MASK) ==
		    UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_DATA) {
		volatile uint8_t *payload = &udc_dwc3_ep0_in_bounce[EP0_BOUNCE_OFF];

		udc_dwc3_ep0_copy_to_bounce(payload, buf->data, buf->len);
		udc_dwc3_ep0_patch_uvc_config(payload, buf->len);
		/* Volatile read-back keeps patch stores from being DCE'd. */
		if (buf->len > 200) {
			uint16_t w = 0;
			uint16_t h = 0;

			for (size_t i = 0; i + 27 <= buf->len; i++) {
				if (payload[i] == 0x1b && payload[i + 1] == 0x24 &&
				    payload[i + 2] == 0x04 && payload[i + 5] == 'B') {
					size_t p = i + payload[i];

					if (p + 9 <= buf->len) {
						w = payload[p + 5] |
						    ((uint16_t)payload[p + 6] << 8);
						h = payload[p + 7] |
						    ((uint16_t)payload[p + 8] << 8);
					}
					break;
				}
			}
			LOG_INF("EP0 bounce UVC frm1 %ux%u len=%u off=%u", w, h, buf->len,
				EP0_BOUNCE_OFF);
		}
		compiler_barrier();
		dma_data = (const uint8_t *)payload;
		dma_len = buf->len;
	}

	if (udc_ep_buf_has_zlp(buf)) {
		trb[0].addr_lo = LO32((uintptr_t)dma_data);
		trb[0].addr_hi = HI32((uintptr_t)dma_data);
		trb[0].status = dma_len;
		trb[0].ctrl = ctrl | UDC_DWC3_TRB_CTRL_CHN | UDC_DWC3_TRB_CTRL_HWO;

		trb[1].addr_lo = 0;
		trb[1].addr_hi = 0;
		trb[1].status = 0;
		trb[1].ctrl = ctrl | UDC_DWC3_TRB_CTRL_LST | UDC_DWC3_TRB_CTRL_HWO;
	} else {
		trb[0].addr_lo = LO32((uintptr_t)dma_data);
		trb[0].addr_hi = HI32((uintptr_t)dma_data);
		trb[0].status = dma_len;
		trb[0].ctrl = ctrl | UDC_DWC3_TRB_CTRL_LST | UDC_DWC3_TRB_CTRL_HWO;
	}

	if (dma_len > 200) {
		LOG_INF("EP0 TRB addr=0x%08x len=%u", trb[0].addr_lo, dma_len);
	}

	udc_dwc3_depcmd_start_xfer(dev, ep_data);
}

/*
 * OUT run-dry park resume.
 *
 * When the ring empties between OUT packets, DWC3 parks the endpoint. On this
 * IP a DepUpdateXfer in that window is often silently dropped under UVC.
 * Retry UpdateXfer with a short settle; if the tail TRB stays HWO, escalate to
 * EndXfer(ForceRM)+StartXfer on the same slot (pipe is already dead).
 */
static uint32_t udc_dwc3_ring_data_hwo_mask(const struct udc_dwc3_ep_data *ep_data)
{
	uint32_t mask = 0U;
	const uint32_t n = CONFIG_UDC_DWC3_TRB_NUM - 1U;

	for (uint32_t i = 0U; i < n; i++) {
		if ((ep_data->trb_buf[i].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			mask |= BIT(i);
		}
	}

	return mask;
}

/*
 * OUT run-dry: ring was empty (parked) and a new buffer was just pushed.
 * One UpdateXfer is enough to unpark.  Do NOT wait for HWO clear — an armed
 * OUT keeps HWO until the host writes; treating that as failure caused
 * EndXfer recycle at SET_CONFIG, EP0 net_buf exhaustion, and host -32.
 * EndXfer retake belongs only on XferNotReady (armed TRB ignored).
 */
static void udc_dwc3_out_rundry_restart(const struct device *const dev,
					struct udc_dwc3_ep_data *const ep_data)
{
	/* Soft-IP drops the first OUT UpdateXfer into a parked ring
	 * (same defect as ACM IN). Second nudge after a short settle.
	 */
	udc_dwc3_depcmd_update_xfer(dev, ep_data);
	k_busy_wait(20U);
	udc_dwc3_depcmd_update_xfer(dev, ep_data);
}

/*
 * IN park resume: Soft-IP often drops the first UpdateXfer into a parked
 * ACM IN. Second No-Response nudge after a short settle (unlocked — do not
 * hold irq_lock across the wait). Do not wait for HWO clear.
 * Do not EndXfer here: poll_out bursts make every ACM IN look parked and
 * a retake-per-enqueue wedged 0x82 at 6771/27775 under Y16. Periodic
 * IN_PARK_RECOVER is the backstop.
 */
static void udc_dwc3_in_park_resume(const struct device *const dev,
				    struct udc_dwc3_ep_data *const ep_data)
{
	udc_dwc3_depcmd_update_xfer(dev, ep_data);
	k_busy_wait(20U);
	udc_dwc3_depcmd_update_xfer(dev, ep_data);
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
static void udc_dwc3_in_vid_acq(uint8_t addr);
static void udc_dwc3_in_vid_rel(uint8_t addr);
/*
 * rs16d devmem knob: video park around ACM/RAW IN ring posts.
 *   1 = park from post until the buffer completes (rs16c and earlier)
 *   2 = park only across the post itself (released at engine DONE)
 *   0 = no park for ring posts (port-open hold unaffected)
 * rs16c: every park that overlaps active video costs one frame whatever
 * its length (34 parks / 89 ms parked / 21.6 frames lost in a BULK_READ
 * interval), so the lever is the park count, not the duration.
 * 0x000C: the arbiter holds the next DEPCMD until CMDACT clears, which is
 * the gap this park was covering. Default off so that path is what runs.
 */
uint32_t udc_dwc3_ring_park_mode = 0U;
/*
 * rs17d: synchronous release of the ring park. rs17c measured the ring
 * parks at 0.7 ms mean (rpark=55781us/80) with the ISR release in place:
 * the DEPEVT only reaches the ISR when the event interrupt is unmasked,
 * and the thread keeps it masked from the first event until it drains
 * the ring, so the release still ran at thread pace (2 ms backstop). The
 * core writes dword3 back with HWO clear the moment the TRB is done; the
 * posting thread spins on that instead, for at most ring_sync_us, then
 * releases the park itself. 0 = off (thread/ISR release only).
 */
uint32_t udc_dwc3_ring_sync_us = 0U; /* rs17f: OFF. rs17e wedged on a parked post 190 s in (tx5=122): HWO clears when the data is in TxFIFO, not when it is on the wire; releasing video there is the historical TX wedge. */
uint32_t udc_dwc3_ring_sync_ok;
uint32_t udc_dwc3_ring_sync_to;
/* rs17e: where the parked time goes. seg0 = FSM parked -> engine post
 * returned, seg1 = post -> ring wrote HWO, seg2 = HWO set -> HWO clear. */

UDC_DWC3_XIP static void udc_dwc3_ring_sync_wait(volatile struct udc_dwc3_trb *const trb,
						 uint8_t addr, uint32_t t_acq)
{
	const uint32_t hz = sys_clock_hw_cycles_per_sec();
	const uint32_t cap = (uint32_t)((uint64_t)hz * udc_dwc3_ring_sync_us / 1000000U);
	const uint32_t t0 = k_cycle_get_32();
	uint32_t t_hwo = t0;
	bool armed = false;

	for (;;) {
		const uint32_t ctrl = trb->ctrl;

		if ((ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			if (!armed) {
				t_hwo = k_cycle_get_32();
			}
			armed = true;
		} else if (armed || (ctrl & UDC_DWC3_TRB_CTRL_SW_PENDING) == 0U) {
			break;
		}
		if ((k_cycle_get_32() - t0) >= cap) {
			udc_dwc3_ring_sync_to++;
			return;
		}
	}
	udc_dwc3_ring_sync_ok++;
	udc_dwc3_in_vid_rel(addr);
	(void)t_acq;
	(void)t_hwo;
}

static uint32_t udc_dwc3_acm_kicks;
static uint32_t udc_dwc3_acm_kick_busy;
static uint32_t udc_dwc3_acm_kick_aborted;

/*
 * Single-master bulk (ACM IN 0x82, RAW IN 0x84, RAW OUT 0x02). The BulkRing writes the TRB into this
 * endpoint's own link-TRB ring at the CPU head slot and rings UpdateXfer
 * with the CPU's xferrscidx, the way one Linux dwc3 lock covers TRB write
 * plus doorbell. The CPU keeps head/tail/net_buf and the DEPEVT retire
 * path. A bulk IN post is one TRB of the true length (HWO|NORMAL|IOC, CHN
 * clear). 0x82 keeps one more reply armed: the ring writes that TRB and
 * rings UpdateXfer before the current reply completes. The bytes are
 * copied into a 32-byte-aligned nocache bounce so the short tail is one
 * aligned line. The first reply is StartXfer; later replies are UpdateXfer
 * with the same resource index.
 *
 * -ENOTSUP: not an engine case, use the CPU TRB path.
 * -EBUSY: ring not ready, keep the buffer queued (worker retries on the
 *         next completion).
 */
/* One IN reply, true length. 0x82 is capped by CONFIG_USBD_CDC_ACM_TX_BUF_SIZE.
 * 0x84 is CDC-RAW: the class posts one bulk packet of 1024. A shorter bounce
 * makes the kick return -EINVAL, the worker leaves the buffer queued, and
 * the host read times out with no bytes on the wire.
 */
#define UDC_DWC3_ACM82_TX_LEN 512
#define UDC_DWC3_ACM82_HALF (UDC_DWC3_ACM82_TX_LEN / 2U)
#define UDC_DWC3_ACM84_TX_LEN 1024
/* 0 unused, 1 first half, 2 second half, 3 the whole 512 (reply > half). */
#define UDC_DWC3_ACM82_WHOLE 3U
/* Bit 7 marks the slot whose reply the ring split into this TRB plus the
 * next one. The tag in bits 2:0 is unchanged, so no extra map is needed. */
#define UDC_DWC3_ACM82_CHAIN 0x80U

static __nocache volatile uint8_t udc_dwc3_acm82_tx[UDC_DWC3_ACM82_TX_LEN] __aligned(32);
static __nocache volatile uint8_t udc_dwc3_acm84_tx[UDC_DWC3_ACM84_TX_LEN] __aligned(32);
static uint8_t udc_dwc3_acm82_map[CONFIG_UDC_DWC3_TRB_NUM];

UDC_DWC3_XIP static volatile uint8_t *udc_dwc3_acm_tx(uint8_t addr)
{
	if (addr == 0x82U) {
		return udc_dwc3_acm82_tx;
	}
	if (addr == 0x84U) {
		return udc_dwc3_acm84_tx;
	}
	return NULL;
}

/* Two 0x82 replies share the existing 512-byte nocache line. Each half is
 * one exact-length bounce. A reply longer than 256 bytes takes both halves
 * and is not pipelined. A second 512-byte line does not fit in nocache.
 */
UDC_DWC3_XIP static bool udc_dwc3_acm82_half_used(uint8_t tag)
{
	uint32_t i;

	for (i = 0U; i < CONFIG_UDC_DWC3_TRB_NUM; i++) {
		const uint8_t own = udc_dwc3_acm82_map[i] & 0x7U;

		if (own == tag || own == UDC_DWC3_ACM82_WHOLE) {
			return true;
		}
	}
	return false;
}

UDC_DWC3_XIP static volatile uint8_t *udc_dwc3_acm82_at(uint8_t tag)
{
	tag &= 0x7U;
	if (tag == 1U || tag == UDC_DWC3_ACM82_WHOLE) {
		return udc_dwc3_acm82_tx;
	}
	if (tag == 2U) {
		return &udc_dwc3_acm82_tx[UDC_DWC3_ACM82_HALF];
	}
	return NULL;
}

UDC_DWC3_XIP static void udc_dwc3_acm82_release(uint8_t slot)
{
	if (slot < CONFIG_UDC_DWC3_TRB_NUM) {
		udc_dwc3_acm82_map[slot] = 0U;
	}
}

UDC_DWC3_XIP static int udc_dwc3_acm82_claim(uint8_t slot, uint16_t len,
					     volatile uint8_t **dst)
{
	if (dst == NULL || slot >= CONFIG_UDC_DWC3_TRB_NUM) {
		return -EINVAL;
	}
#if defined(CONFIG_UDC_DWC3_SOFTIP_DEBUG_PORT)
	/* Arm before the doorbell. Later video reads stay outside this window. */
	sys_write32((uint32_t)(uintptr_t)udc_dwc3_acm82_tx,
		    UDC_DWC3_DBGPORT_USBIN_WATCH);
#endif
	if (len > UDC_DWC3_ACM82_TX_LEN) {
		return -EINVAL;
	}
	if (len > UDC_DWC3_ACM82_HALF) {
		if (udc_dwc3_acm82_half_used(1U) || udc_dwc3_acm82_half_used(2U)) {
			return -EBUSY;
		}
		udc_dwc3_acm82_map[slot] = UDC_DWC3_ACM82_WHOLE;
		*dst = udc_dwc3_acm82_tx;
		return 0;
	}
	if (!udc_dwc3_acm82_half_used(1U)) {
		udc_dwc3_acm82_map[slot] = 1U;
		*dst = udc_dwc3_acm82_tx;
		return 0;
	}
	if (!udc_dwc3_acm82_half_used(2U)) {
		udc_dwc3_acm82_map[slot] = 2U;
		*dst = &udc_dwc3_acm82_tx[UDC_DWC3_ACM82_HALF];
		return 0;
	}
	return -EBUSY;
}

UDC_DWC3_XIP static uint8_t udc_dwc3_ring_used(const struct udc_dwc3_ep_data *ep)
{
	uint32_t slot = ep->tail;
	uint8_t n = 0U;

	while (slot != ep->head && n < CONFIG_UDC_DWC3_TRB_NUM) {
		n++;
		udc_dwc3_ring_inc(&slot, CONFIG_UDC_DWC3_TRB_NUM - 1U);
	}
	return n;
}

/* Copy an IN reply into that endpoint's bounce. Other endpoints keep
 * buf->data. NULL means the reply is longer than the bounce: the kick
 * must not post a shorter packet. 0x82 is claimed per slot instead.
 */
UDC_DWC3_XIP static const void *udc_dwc3_acm_dma(uint8_t addr, const struct net_buf *buf)
{
	volatile uint8_t *dst = udc_dwc3_acm_tx(addr);
	uint16_t i;

	if (addr == 0x82U) {
		return NULL;
	}
	if (dst == NULL) {
		return buf->data;
	}
	if (addr == 0x84U && buf->len > UDC_DWC3_ACM84_TX_LEN) {
		return NULL;
	}
	for (i = 0U; i < buf->len; i++) {
		dst[i] = buf->data[i];
	}
	return (const void *)dst;
}

/* Completion address is the bounce owned by this slot. A later 0x82 reply
 * uses the other half, so completing N cannot retire N+1.
 */
UDC_DWC3_XIP static bool udc_dwc3_acm_dma_match(uint8_t addr, uint8_t slot,
						const struct net_buf *buf,
						uint32_t data_addr)
{
	const volatile uint8_t *dst;

	if (addr == 0x82U) {
		dst = udc_dwc3_acm82_at(slot < CONFIG_UDC_DWC3_TRB_NUM ?
					udc_dwc3_acm82_map[slot] : 0U);
		return dst != NULL && data_addr == (uint32_t)(uintptr_t)dst;
	}
	if (buf != NULL && (uint32_t)(uintptr_t)buf->data == data_addr) {
		return true;
	}
	dst = udc_dwc3_acm_tx(addr);
	return dst != NULL && data_addr == (uint32_t)(uintptr_t)dst;
}

#define UDC_DWC3_IN_HOLD_STS  0x0010U
#define UDC_DWC3_IN_HOLD_BASE 0xb4000000U

/*
 * A short 0x82 status wedges with the TRB still HWO, BUFSIZ still 12 and the
 * UpdateXfer already complete. The FIFO numbers behind the old "the tail
 * never enters FIFO 2" reading were words, not bytes: see
 * udc_dwc3_dbg_fifo_avail. tx2 = 515 of 517 is 2 MDWIDTH words = 16 bytes of
 * FIFO in use, so the whole 12-byte packet was loaded and the core simply did
 * not transmit it. armHold does not stop TRBs the core already owns, VID_LIVE
 * reads 0 while it owns them, and an HWO-mask sample taken at post time is
 * ~0 in the healthy state - hwo=0x7f is a consequence of the stalled TX path,
 * not a precondition of the post.
 *
 * udc_dwc3_fifo_ge() used to busy-poll GDBGFIFOSPACE here for up to 2 ms per
 * post. That is the register the Soft-IP arbiter probes to decide whether this
 * endpoint's packet has left its TX FIFO, and whether to fire bulkMiss (an
 * EndXfer|ForceRM on a loaded FIFO, which the RTL documents as fatal). It is
 * gone; the waits below do not touch USB23 debug state.
 */

UDC_DWC3_XIP static bool udc_dwc3_isoc_yield_begin(const struct device *const dev)
{
	struct udc_dwc3_ep_data *const ep =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, 0x85U);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t rsc;

	if (ep == NULL || ep->trb_buf == NULL || !udc_dwc3_engine_enabled() ||
	    udc_dwc3_isoc_arm.pending || udc_dwc3_isoc_arm.softip_base == 0U ||
	    udc_dwc3_isoc_arm.ep_addr != 0x85U) {
		udc_dwc3_yield_rej_gate++;
		return false;
	}
	/*
	 * In the healthy state the sink commits one TRB and the core drains it
	 * at once, so this mask is normally 0 - the same reason VID_LIVE reads
	 * 0 while the core owns the ring. This gate therefore rejects nearly
	 * every post, which is why no "isoc restart" line was ever seen and
	 * why Y16 held 60 fps (a real yield ends video for ms per post).
	 * The counter is what makes that visible in one soak.
	 */
	if (udc_dwc3_isoc_hwo_slot(ep, 0U) < 0) {
		udc_dwc3_yield_rej_hwo++;
		return false;
	}
	rsc = ep->xferrscidx;
	if (rsc == 0U) {
		rsc = FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK,
				sys_read32(base + UDC_DWC3_DEPCMD(ep->epn)));
	}
	if (rsc == 0U && !ep->xfer_active) {
		udc_dwc3_yield_rej_rsc++;
		return false;
	}
	udc_dwc3_yield_armed++;
	udc_dwc3_isoc_arm.yield = 1U;
	udc_dwc3_isoc_arm_hold(true);
	if (rsc != 0U) {
		(void)udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep->epn),
				      UDC_DWC3_DEPCMD_DEPENDXFER |
				      UDC_DWC3_DEPCMD_HIPRI_FORCERM |
				      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, rsc));
		k_busy_wait(200);
		ep->xfer_active = false;
		ep->xferrscidx = 0U;
	}
	/* No GDBGFIFOSPACE wait for FIFO 5 here: it clobbered the arbiter's
	 * probe for this very post. The EndXfer above is what stops video. */
	return true;
}

UDC_DWC3_XIP static void udc_dwc3_isoc_yield_end(const struct device *const dev,
				    volatile struct udc_dwc3_trb *const trb)
{
	struct udc_dwc3_ep_data *const ep =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, 0x85U);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uint32_t cap = (uint32_t)((uint64_t)sys_clock_hw_cycles_per_sec() * 2000U /
					1000000U);
	const uint32_t t0 = k_cycle_get_32();
	bool armed = false;

	if (trb != NULL) {
		do {
			const uint32_t ctrl = trb->ctrl;

			if ((ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
				armed = true;
			}
			/*
			 * HWO clears when the packet is in FIFO 2, not when it
			 * is on the wire. The old wait also polled
			 * GDBGFIFOSPACE for an empty FIFO 2, which corrupted
			 * the arbiter's single probe for this hold.
			 */
			if (armed && (ctrl & UDC_DWC3_TRB_CTRL_HWO) == 0U) {
				break;
			}
		} while ((k_cycle_get_32() - t0) < cap);
	}
	if (ep != NULL) {
		udc_dwc3_isoc_restart(dev, ep,
				      FIELD_GET(UDC_DWC3_DSTS_SOFFN_MASK,
						sys_read32(base + UDC_DWC3_DSTS)),
				      true);
	}
	udc_dwc3_isoc_arm.yield = 0U;
	udc_dwc3_isoc_arm_hold(false);
}

UDC_DWC3_XIP static int udc_dwc3_acm_ring_kick(const struct device *const dev,
				  struct udc_dwc3_ep_data *const ep_data,
				  struct net_buf *const buf)
{
	const uint8_t addr = ep_data->cfg.addr;
	const bool zlp = udc_ep_buf_has_zlp(buf);
	volatile struct udc_dwc3_trb *const trb = &ep_data->trb_buf[ep_data->head];
	/* The ring writes one TRB of this length. CHN stays clear. */
	const bool split = false;
	uint32_t post_ctrl = USB_ENGINE_DESC_CTRL_IOC;
	uint32_t chain = 0U;
	uint32_t t_acq = 0U;
	const void *dma;
	int ret;
	bool claimed = false;
	bool yielded = false;

	if ((addr != 0x82U && addr != 0x84U && addr != 0x02U) || !udc_dwc3_engine_enabled() ||
	    !ep_data->xfer_active || ep_data->xferrscidx == 0U) {
		return -ENOTSUP;
	}
	/* One TRB of the posted length, CHN clear. OUT keeps CSP. */
	if (!udc_dwc3_engine_ring_synced(addr)) {
		ret = udc_dwc3_engine_ring_sync(addr,
						(uint32_t)(uintptr_t)&ep_data->trb_buf[0],
						(uint8_t)(CONFIG_UDC_DWC3_TRB_NUM - 1U),
						(uint8_t)ep_data->head);
		if (ret != 0) {
			udc_dwc3_acm_kick_busy++;
			return -EBUSY;
		}
	}

	/* One future 0x82 reply may be posted while the current one is active.
	 * 0x84 and 0x02 stay one transfer: their extra posts sit in the
	 * descriptor FIFO until that transfer completes. An empty ring owns
	 * no bounce; a flush leaves head == tail and must not keep a tag. */
	if (addr == 0x82U && udc_dwc3_ring_used(ep_data) == 0U) {
		memset(udc_dwc3_acm82_map, 0, sizeof(udc_dwc3_acm82_map));
	}
	if (addr == 0x82U && udc_dwc3_ring_used(ep_data) >= 2U) {
		udc_dwc3_acm_kick_busy++;
		return -EBUSY;
	}

	/* This slot still belongs to the previous reply until HWO clears. */
	if ((trb->ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
		udc_dwc3_acm_kick_busy++;
		return -EBUSY;
	}
	if (split) {
		chain = ep_data->head;
		udc_dwc3_ring_inc(&chain, CONFIG_UDC_DWC3_TRB_NUM - 1U);
		if (ep_data->net_buf[chain] != NULL ||
		    (ep_data->trb_buf[chain].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			udc_dwc3_acm_kick_busy++;
			return -EBUSY;
		}
	}

	if (zlp) {
		post_ctrl |= USB_ENGINE_DESC_CTRL_ZLP;
	}
	if (addr == 0x82U) {
		volatile uint8_t *dst = NULL;
		uint16_t i;

		ret = udc_dwc3_acm82_claim((uint8_t)ep_data->head, buf->len, &dst);
		if (ret != 0) {
			if (ret == -EBUSY) {
				udc_dwc3_acm_kick_busy++;
			}
			return ret;
		}
		for (i = 0U; i < buf->len; i++) {
			dst[i] = buf->data[i];
		}
		dma = (const void *)dst;
		claimed = true;
	} else {
		dma = udc_dwc3_acm_dma(addr, buf);
		if (dma == NULL) {
			return -EINVAL;
		}
	}
	/*
	 * Mark the slot before the post so a DEPEVT that lands between the
	 * post and the ring's dword3 write cannot retire it (HWO is still 0
	 * from the previous completion). HWO stays clear: the core ignores
	 * this word, and the ring overwrites it.
	 */
	trb->ctrl = UDC_DWC3_TRB_CTRL_SW_PENDING;
	if (split) {
		ep_data->trb_buf[chain].ctrl = UDC_DWC3_TRB_CTRL_SW_PENDING;
		udc_dwc3_acm82_map[ep_data->head] |= UDC_DWC3_ACM82_CHAIN;
	}
	udc_dwc3_trb_fence(trb);
	/* Ring UpdateXfer does not arm the quiet hold. A video doorbell in
	 * the gap drops this IN (command OK, HWO stuck, host read times out).
	 * Keep the manager silent until this buffer completes. */
	if (USB_EP_DIR_IS_IN(addr) && udc_dwc3_ring_park_mode != 0U) {
		udc_dwc3_in_vid_acq(addr);
		t_acq = k_cycle_get_32();
	}
	if (addr == 0x82U && udc_dwc3_isoc_yield_en != 0U) {
		yielded = udc_dwc3_isoc_yield_begin(dev);
	}
	ret = udc_dwc3_engine_post_slot(addr, buf, post_ctrl, dma);
	if (ret != 0) {
		trb->ctrl = 0U;
		if (split) {
			ep_data->trb_buf[chain].ctrl = 0U;
		}
		if (claimed) {
			udc_dwc3_acm82_release((uint8_t)ep_data->head);
		}
		if (USB_EP_DIR_IS_IN(addr)) {
			udc_dwc3_in_vid_rel(addr);
		}
		if (yielded) {
			udc_dwc3_isoc_yield_end(dev, NULL);
		}
		udc_dwc3_acm_kick_busy++;
		return -EBUSY;
	}
	if (USB_EP_DIR_IS_IN(addr) && udc_dwc3_ring_park_mode == 2U) {
		udc_dwc3_in_vid_rel(addr);
	} else if (USB_EP_DIR_IS_IN(addr) && udc_dwc3_ring_park_mode == 1U &&
		   udc_dwc3_ring_sync_us != 0U) {
		udc_dwc3_ring_sync_wait(trb, addr, t_acq);
	}

	/* Same bookkeeping as udc_dwc3_push_trb; the ring writes the words.
	 * The chain slot stays empty so a completion pops the prefix only.
	 */
	ep_data->net_buf[ep_data->head] = buf;
	udc_dwc3_ring_inc(&ep_data->head, CONFIG_UDC_DWC3_TRB_NUM - 1);
	if (split) {
		udc_dwc3_ring_inc(&ep_data->head, CONFIG_UDC_DWC3_TRB_NUM - 1);
	}
	ep_data->full = (ep_data->head == ep_data->tail);
	if (zlp) {
		ep_data->total = 0;
	} else {
		ep_data->total += buf->len;
		if (ep_data->total % ep_data->cfg.mps != 0U) {
			ep_data->total = 0;
		}
	}
	udc_dwc3_acm_kicks++;
	if (yielded) {
		udc_dwc3_isoc_yield_end(dev, trb);
	}
	if (udc_dwc3_acm_kicks <= 8U) {
		DWC3_TRACE("dwc3: 0x%02x ring kick slot=%u len=%u idx=0x%x\n",
		       addr, (uint32_t)(trb - &ep_data->trb_buf[0]), buf->len,
		       ep_data->xferrscidx);
	}
	return 0;
}

/*
 * The ring aborted a posted slot (ENABLE fell before it armed, or while it
 * waited for the completion). Arm it from the CPU path so the buffer still
 * goes out. A slot the core already took is rewritten with identical words.
 */
void udc_dwc3_engine_slot_aborted(const struct device *dev, uint8_t addr,
				  uint32_t data_addr)
{
	struct udc_dwc3_ep_data *const ep_data =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, addr);
	uint32_t i;

	if (ep_data == NULL || ep_data->trb_buf == NULL) {
		return;
	}
	udc_dwc3_acm_kick_aborted++;
	for (i = 0U; i < CONFIG_UDC_DWC3_TRB_NUM - 1U; i++) {
		struct net_buf *const buf = ep_data->net_buf[i];
		volatile struct udc_dwc3_trb *const trb = &ep_data->trb_buf[i];

		if (buf == NULL ||
		    !udc_dwc3_acm_dma_match(addr, (uint8_t)i, buf, data_addr)) {
			continue;
		}
		{
			const void *dma;

			if (addr == 0x82U) {
				dma = (const void *)udc_dwc3_acm82_at(udc_dwc3_acm82_map[i]);
			} else {
				dma = udc_dwc3_acm_dma(addr, buf);
			}
			if (dma == NULL) {
				continue;
			}
			if (addr == 0x82U) {
				uint16_t n;

				for (n = 0U; n < buf->len; n++) {
					((volatile uint8_t *)dma)[n] = buf->data[n];
				}
			}
			trb->addr_lo = LO32((uintptr_t)dma);
			trb->addr_hi = HI32((uintptr_t)dma);
		}
		trb->status = USB_EP_DIR_IS_IN(addr) ? buf->len : buf->size;
		trb->ctrl = UDC_DWC3_TRB_CTRL_HWO | UDC_DWC3_TRB_CTRL_IOC |
			    (USB_EP_DIR_IS_OUT(addr) ? UDC_DWC3_TRB_CTRL_CSP : 0U) |
			    (udc_ep_buf_has_zlp(buf) ? UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL_ZLP :
						       UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL);
		udc_dwc3_trb_fence(trb);
		DWC3_TRACE("dwc3: 0x%02x ring abort -> CPU arm slot=%u len=%u xa=%d\n",
		       addr, i, buf->len, ep_data->xfer_active);
		if (ep_data->xfer_active && ep_data->xferrscidx != 0U) {
			udc_dwc3_depcmd_update_xfer(dev, ep_data);
		}
		return;
	}
	DWC3_TRACE("dwc3: 0x%02x ring abort data=0x%08x not on ring\n", addr, data_addr);
}
#endif /* CONFIG_UDC_DWC3_USB_ENGINE */

static int udc_dwc3_trb_bulk(const struct device *const dev,
			     struct udc_dwc3_ep_data *const ep_data,
			     struct net_buf *const buf)
{
	uint32_t ctrl = UDC_DWC3_TRB_CTRL_HWO;

	/* CSP is an OUT flag. An IN short packet must end the TRB. */
	if (USB_EP_DIR_IS_OUT(ep_data->cfg.addr)) {
		ctrl |= UDC_DWC3_TRB_CTRL_CSP;
	}

	LOG_DBG("TRB_BULK_EP_0x%02x, buf %p, data %p, size %u, len %u",
		ep_data->cfg.addr, (void *)buf, (void *)buf->data, buf->size, buf->len);

	if (ep_data->full) {
		if (ep_data->cfg.addr == 0x85) {
			DWC3_TRACE("dwc3: 0x85 trb_bulk full head=%u tail=%u\n",
			       ep_data->head, ep_data->tail);
		} else {
			udc_dwc3_nv_full++;
			if (udc_dwc3_nv_full <= 4U) {
				DWC3_TRACE("dwc3: nv full ep=0x%02x hd=%u tl=%u hwo=0x%x\n",
				       ep_data->cfg.addr, ep_data->head, ep_data->tail,
				       udc_dwc3_ring_data_hwo_mask(ep_data));
			}
		}
		return -EBUSY;
	}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
	{
		const int kret = udc_dwc3_acm_ring_kick(dev, ep_data, buf);

		if (kret != -ENOTSUP) {
			return kret;
		}
	}
	/* CPU path on an engine EP: the ring's write slot no longer tracks
	 * head. Resync before the next kick. */
	if (usb_engine_bulk_idx(ep_data->cfg.addr) >= 0) {
		udc_dwc3_engine_ring_unsync(ep_data->cfg.addr);
	}
#endif

	if (udc_ep_buf_has_zlp(buf)) {
		LOG_DBG("Buffer has a ZLP flag, terminating the transfer");
		ctrl |= UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL_ZLP;
		ep_data->total = 0;
	} else {
		ctrl |= UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL;
		{
			const uint8_t addr = ep_data->cfg.addr;
			const bool bulk_in = (addr == 0x82U || addr == 0x84U || addr == 0x85U);

			ep_data->total += buf->len;

			/* 0x82/0x84/0x85 match Lattice: each bulk IN TRB is a
			 * finished packet (IOC, no CHN), MPS multiple included.
			 */
			if (!bulk_in && USB_EP_DIR_IS_IN(addr) &&
			    ep_data->total % ep_data->cfg.mps == 0) {
				LOG_DBG("Buffer is a multiple of %d, continuing this transfer of %u bytes",
					ep_data->cfg.mps, ep_data->total);
				ctrl |= UDC_DWC3_TRB_CTRL_CHN;
				ctrl |= UDC_DWC3_TRB_CTRL_IOC;
			} else {
				LOG_DBG("End of USB transfer, %u bytes transferred", ep_data->total);
				ep_data->total = 0;
				ctrl |= UDC_DWC3_TRB_CTRL_IOC;
			}
		}
	}

	/*
	 * Sample park before push. IN and OUT both park when the ring drains;
	 * Soft-IP UVC makes fire-and-forget UpdateXfer on ACM IN drop (shell
	 * timeout → host Write timeout → xHCI death).
	 */
	const bool resume_from_park =
		ep_data->xfer_active && udc_dwc3_ring_data_hwo_mask(ep_data) == 0U;
	const bool out_resume_from_park =
		resume_from_park && USB_EP_DIR_IS_OUT(ep_data->cfg.addr);
	const uint32_t push_slot = ep_data->head;
	const bool in_resume_from_park =
		resume_from_park && USB_EP_DIR_IS_IN(ep_data->cfg.addr);

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	/*
	 * Enable-time StartXfer parks an empty 0x85. One EndXfer frees that
	 * stale resource; later pages must wait for XferComplete (inflight=1)
	 * so a second StartXfer does not hit CMDERR/no-resource.
	 */
	if (ep_data->cfg.addr == 0x85 && resume_from_park && !iebm_uvc_unparked) {
		DWC3_TRACE("dwc3: 0x85 unpark EndXfer (empty ring)\n");
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
		iebm_uvc_unparked = true;
	}
#endif

	udc_dwc3_push_trb(dev, ep_data, buf, ctrl);

	if (ep_data->cfg.addr == 0x85) {
		static uint32_t n85;

		if (n85 < 6U) {
			DWC3_TRACE("dwc3: 0x85 push slot=%u data=%p len=%u ctrl=0x%x xa=%d\n",
			       push_slot, (void *)buf->data, buf->len, ctrl,
			       ep_data->xfer_active);
			n85++;
		}
	}

	if (!ep_data->xfer_active) {
		if (ep_data->cfg.addr == 0x85) {
			static uint32_t n85s;

			/* After LST the resource is freed. StartXfer at
			 * trb_buf[0] would see a retired HWO=0 descriptor
			 * and never walk to this page.
			 */
			udc_dwc3_depcmd_start_xfer_trb(dev, ep_data,
						       &ep_data->trb_buf[push_slot]);
			if (n85s < 3U) {
				DWC3_TRACE("dwc3: 0x85 StartXfer slot=%u xa=%d idx=0x%x trb=0x%x\n",
				       push_slot, ep_data->xfer_active,
				       ep_data->xferrscidx,
				       ep_data->trb_buf[push_slot].ctrl);
				n85s++;
			}
		} else {
			udc_dwc3_depcmd_start_xfer(dev, ep_data);
		}
	} else if (out_resume_from_park) {
		udc_dwc3_out_rundry_restart(dev, ep_data);
	} else if (in_resume_from_park && ep_data->tail == push_slot) {
		udc_dwc3_in_park_resume(dev, ep_data);
	} else {
#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
		/*
		 * IEBM video kicks CmdAct=1 thousands of times/s. A single
		 * ACM IN UpdateXfer is dropped (1 Hz SRP dies by tick 4;
		 * 0.1 Hz by tick 10). Second nudge after 20 us, same as
		 * park-resume: Soft-IP also needed two doorbells on 0x82.
		 */
		if (iebm_fast.ep != NULL &&
		    USB_EP_DIR_IS_IN(ep_data->cfg.addr) &&
		    ep_data->cfg.addr != 0x85) {
			udc_dwc3_in_park_resume(dev, ep_data);
		} else {
			udc_dwc3_depcmd_update_xfer(dev, ep_data);
		}
#else
		udc_dwc3_depcmd_update_xfer(dev, ep_data);
#endif
	}

	return 0;
}

/*
 * Control buffers
 *
 * There is no worker for control buffers, and instead buffers are udc_dwc3_next_ctrl() is called
 * whenever there is an opportunity to send more, and only when all conditions are met.
 */

static void udc_dwc3_next_ctrl_in(const struct device *const dev,
				  struct net_buf *const buf)
{
	struct udc_data *const data = dev->data;
	const struct usb_setup_packet *const setup = (void *)data->setup;
	struct udc_buf_info *const bi = udc_get_buf_info(buf);

	if (bi->data) {
		LOG_DBG("TRB_CONTROL_IN_DATA len=%d buf=%p", buf->len, buf);
		udc_dwc3_trb_ctrl_in(dev, buf, UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_DATA);
	} else if (bi->status && setup->wLength == 0) {
		buf->size = 0;
		LOG_DBG("TRB_CONTROL_IN_STATUS_2 len=%d buf=%p", buf->len, buf);
		udc_dwc3_trb_ctrl_in(dev, buf, UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_STATUS_2);
	} else if (bi->status) {
		buf->size = 0;
		LOG_DBG("TRB_CONTROL_IN_STATUS_3 len=%d buf=%p", buf->len, buf);
		udc_dwc3_trb_ctrl_in(dev, buf, UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_STATUS_3);
	} else {
		LOG_ERR("Unknown buffer IN type");
		udc_submit_ep_event(dev, buf, -EINVAL);
	}
}

static void udc_dwc3_next_ctrl_out(const struct device *const dev,
				   struct net_buf *const buf)
{
	struct udc_buf_info *const bi = udc_get_buf_info(buf);

	if (bi->setup) {
		buf->size = MIN(buf->size, sizeof(struct usb_setup_packet));
		LOG_DBG("TRB_CONTROL_OUT_SETUP size=%d buf=%p", buf->size, buf);
		udc_dwc3_trb_ctrl_out(dev, buf, UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_SETUP);
	} else if (bi->data) {
		LOG_DBG("TRB_CONTROL_OUT_DATA size=%d buf=%p", buf->size, buf);
		udc_dwc3_trb_ctrl_out(dev, buf, UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_DATA);
	} else if (bi->status) {
		buf->size = 0;
		LOG_DBG("TRB_CONTROL_OUT_STATUS_3 size=%d buf=%p", buf->size, buf);
		udc_dwc3_trb_ctrl_out(dev, buf, UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_STATUS_3);
	} else {
		LOG_ERR("Unknown buffer OUT, size=%d buf=%p", buf->size, buf);
		udc_submit_ep_event(dev, buf, -EINVAL);
	}
}

/* Error path only; XIP so the reinit caller does not clone it into SRAM. */
UDC_DWC3_XIP static void udc_dwc3_ep0_flush_pending(const struct device *const dev, const int err)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct net_buf *buf;

	while ((buf = udc_buf_get(&cfg->ep_data_out[0].cfg)) != NULL) {
		udc_submit_ep_event(dev, buf, err);
	}
	while ((buf = udc_buf_get(&cfg->ep_data_in[0].cfg)) != NULL) {
		udc_submit_ep_event(dev, buf, err);
	}
	udc_ep_set_busy(&cfg->ep_data_out[0].cfg, false);
	udc_ep_set_busy(&cfg->ep_data_in[0].cfg, false);
}

static void udc_dwc3_next_ctrl(const struct device *const dev,
			       struct udc_dwc3_ep_data *const ep_data);

static void udc_dwc3_print_last_setup(const char *const why)
{
	DWC3_TRACE("ep0: %s last SETUP %02x %02x %02x %02x %02x %02x %02x %02x\n",
	       why,
	       udc_dwc3_last_setup[0], udc_dwc3_last_setup[1],
	       udc_dwc3_last_setup[2], udc_dwc3_last_setup[3],
	       udc_dwc3_last_setup[4], udc_dwc3_last_setup[5],
	       udc_dwc3_last_setup[6], udc_dwc3_last_setup[7]);
}

static void udc_dwc3_ep0_stall_and_restart(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);

	udc_dwc3_health_ep0_rst++;
	priv->ep0_setup_pending = false;
	priv->ep0_status_nrd = false;
	priv->ep0_data_inflight = false;
	priv->ep0_data_dir = 0U;

	udc_dwc3_depcmd_set_stall(dev, &cfg->ep_data_out[0]);
	udc_dwc3_depcmd_set_stall(dev, &cfg->ep_data_in[0]);
	udc_dwc3_ep0_flush_pending(dev, -ECONNRESET);
	udc_dwc3_print_last_setup("stall-and-restart");
	LOG_WRN("EP0 stall-and-restart");
}

/*
 * STATUS/DATA IN completed with TRBSTS_SETUPPENDING: the host already
 * sent the next SETUP. USBD queued that SETUP on EP0 OUT at the same
 * time as STATUS IN (wLength=0 CLEAR_FEATURE). Do not EndXfer OUT —
 * that discarded the new SETUP and Windows retried four times.
 */
static void udc_dwc3_ep0_in_setup_pending(const struct device *const dev,
					  const char *const why)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	struct udc_dwc3_ep_data *const out = &cfg->ep_data_out[0];
	const uint32_t out_trbctl = out->trb_buf[0].ctrl & UDC_DWC3_TRB_CTRL_TRBCTL_MASK;
	struct net_buf *buf;

	priv->ep0_setup_pending = false;
	priv->ep0_status_nrd = false;
	priv->ep0_data_inflight = false;
	priv->ep0_data_dir = 0U;

	/*
	 * The next SETUP is already queued on EP0 OUT. EndXfer here discarded
	 * it and the host retried the probe until it timed out. Drop a STATUS
	 * or DATA buffer from the software queue and let next_ctrl arm the
	 * SETUP. Leave the hardware transfer alone.
	 */
	if (udc_ep_is_busy(&out->cfg) &&
	    out_trbctl != UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_SETUP) {
		udc_ep_set_busy(&out->cfg, false);
	}

	while ((buf = udc_buf_peek(&out->cfg)) != NULL) {
		struct udc_buf_info *const bi = udc_get_buf_info(buf);

		if (bi->setup) {
			break;
		}
		(void)udc_buf_get(&out->cfg);
		udc_submit_ep_event(dev, buf, -ECONNRESET);
	}

	udc_dwc3_print_last_setup(why);
	udc_dwc3_next_ctrl(dev, out);
}

static void udc_dwc3_ep0_restart_for_setup(const struct device *const dev,
					   const char *const why)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);

	priv->ep0_setup_pending = false;
	priv->ep0_status_nrd = false;
	priv->ep0_data_inflight = false;
	priv->ep0_data_dir = 0U;

	udc_dwc3_depcmd_end_xfer(dev, &cfg->ep_data_in[0], UDC_DWC3_DEPCMD_HIPRI_FORCERM);
	udc_dwc3_ep0_flush_pending(dev, -ECONNRESET);
	udc_dwc3_print_last_setup(why);
	udc_dwc3_next_ctrl(dev, &cfg->ep_data_out[0]);
}

static bool udc_dwc3_ep0_trb_setup_pending(struct udc_dwc3_ep_data *const ep_data)
{
	return (ep_data->trb_buf[0].status & UDC_DWC3_TRB_STATUS_TRBSTS_MASK) ==
	       UDC_DWC3_TRB_STATUS_TRBSTS_SETUPPENDING;
}

static void udc_dwc3_next_ctrl(const struct device *const dev,
			       struct udc_dwc3_ep_data *const ep_data)
{
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	struct net_buf *buf;
	struct udc_buf_info *bi;

	if (udc_ep_is_busy(&ep_data->cfg)) {
		return;
	}

	buf = udc_buf_peek(&ep_data->cfg);
	if (buf == NULL) {
		return;
	}

	bi = udc_get_buf_info(buf);
	/* Lattice-ref: never pre-arm STATUS while DATA is in flight. */
	if (bi->status && !priv->ep0_status_nrd) {
		return;
	}

	udc_ep_set_busy(&ep_data->cfg, true);

	if (bi->data) {
		priv->ep0_data_inflight = true;
		priv->ep0_data_dir = USB_EP_DIR_IS_IN(ep_data->cfg.addr) ? 1U : 0U;
	}

	/* In DWC3 */
	if (USB_EP_DIR_IS_IN(ep_data->cfg.addr)) {
		udc_dwc3_next_ctrl_in(dev, buf);
	} else {
		udc_dwc3_next_ctrl_out(dev, buf);
	}
}

/*
 * Events
 *
 * Process the events from the event ring buffer. Interrupts gives us a
 * hint that an event is available, which we fetch from a ring buffer shared
 * with the hardware.
 */

/*
 * SS bulk burst, the same numbers as the endpoint companions and the
 * TxFIFO depths below (8 B/word). BrstSiz must equal bMaxBurst, and an
 * IN FIFO must hold one burst (maxburst * (1024 + 8) + 8).
 *   0x82 ACM IN  bMaxBurst 0   FIFO2  384 words (3 KiB)
 *   0x84 RAW IN  bMaxBurst 0   FIFO4  192 words (1.5 KiB)
 *   0x85 UVC IN  bMaxBurst 6   FIFO5 1024 words (8 KiB; seven packets)
 *   0x01 ACM OUT bMaxBurst 15  RxFIFO
 *   0x02 RAW OUT bMaxBurst 15  RxFIFO
 * Any other bulk endpoint keeps BrstSiz 0.
 */
struct udc_dwc3_bulk_burst {
	uint8_t addr;
	uint8_t brstsiz;
};

static const struct udc_dwc3_bulk_burst udc_dwc3_bulk_burst[] = {
	{ 0x82, 0 },
	{ 0x84, 0 },
	{ 0x85, 6 },
	{ 0x01, 15 },
	{ 0x02, 15 },
};

UDC_DWC3_XIP static uint8_t udc_dwc3_bulk_brstsiz(uint8_t addr)
{
	for (size_t i = 0; i < ARRAY_SIZE(udc_dwc3_bulk_burst); i++) {
		if (udc_dwc3_bulk_burst[i].addr == addr) {
			return udc_dwc3_bulk_burst[i].brstsiz;
		}
	}

	return 0;
}

/*
 * Lattice lsc_usb_hw_init, after DCTL.CSFTRST:
 *   GSBUSCFG1[11:8] = 0 (one outstanding AXI request; the RAM bridge is
 *   single-outstanding), GSBUSCFG0[0] = 0 (undefined-length INCR off),
 *   GCTL scale-down / scramble-disable / U2-exit-LFPS cleared and
 *   PRTCAPDIR = device. Bulk IN rings 0x84 and 0x82 drop CSP from the
 *   TRB template (HWO|NORMAL|IOC). The OUT ring keeps the reset 0x819.
 */
UDC_DWC3_XIP static void udc_dwc3_lattice_core_cfg(const mm_reg_t base)
{
	uint32_t reg;
	const uint32_t in_trb = UDC_DWC3_TRB_CTRL_HWO | UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL |
				UDC_DWC3_TRB_CTRL_IOC;

	reg = sys_read32(base + UDC_DWC3_GSBUSCFG1);
	reg &= ~UDC_DWC3_GSBUSCFG1_PIPETRANSLIMIT_MASK;
	sys_write32(reg, base + UDC_DWC3_GSBUSCFG1);
	sys_clear_bits(base + UDC_DWC3_GSBUSCFG0, UDC_DWC3_GSBUSCFG0_INCRBRSTENA);

	reg = sys_read32(base + UDC_DWC3_GCTL);
	reg &= ~(UDC_DWC3_GCTL_SCALEDOWN_MASK | UDC_DWC3_GCTL_DISSCRAMBLE |
		 UDC_DWC3_GCTL_U2EXIT_LFPS | UDC_DWC3_GCTL_PRTCAPDIR_MASK);
	reg |= FIELD_PREP(UDC_DWC3_GCTL_PRTCAPDIR_MASK, 2U);
	sys_write32(reg, base + UDC_DWC3_GCTL);

	/*
	 * Version 1 (pre-Spinal) engines answer the magic but do not decode the
	 * ring windows at 0x190: a store there is a bus error.
	 */
	const uint32_t eng_id = sys_read32(USB_ENGINE_BASE + USB_ENGINE_ENG_ID);
	const bool eng_rings =
		(eng_id & USB_ENGINE_ID_MAGIC_MASK) == USB_ENGINE_MAGIC &&
		(eng_id >> USB_ENGINE_ID_VER_SHIFT) >= USB_ENGINE_VER_RINGS;

	if (eng_rings) {
		sys_write32(in_trb, USB_ENGINE_BASE + USB_ENGINE_RING_TRB_CTRL(0));
		sys_write32(in_trb, USB_ENGINE_BASE + USB_ENGINE_RING_TRB_CTRL(1));
	}

#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	/*
	 * DepCmdArbiter VID_CMD bit0 resets to 1, and no firmware in this tree
	 * ever wrote it. With it set, a video UpdateXfer is issued with CMDACT
	 * stripped (DepCmdArbiter.scala:611) and the FSM skips POLL
	 * (line 619): it reaches IDLE in ~2 cycles and can grant the next
	 * DEPCMD ~50 ns later, so the core's single command engine gets
	 * back-to-back work with no handshake. That is the one hole in the
	 * arbiter's own guarantee ("two rings cannot occupy the one-command
	 * engine"), and it is the highest-rate command in the system.
	 *
	 * Clearing bit0 makes the video doorbell an ordinary polled command.
	 * Cost is one register read-back per doorbell, paced by the arbiter's
	 * existing 250 ns pollGap - sub-microsecond against a ~104 us video
	 * TRB interval. The 800 us endpoint hold that was tried instead cost
	 * 8x the whole ring and dropped frames.
	 *
	 * DepCmdArbiter.scala:600 states firmware was already expected to do
	 * this ("moved video off the CMDACT-clear write ... because the core
	 * drops it"), with the xm0v signature "a ring UpdateXfer on 0x82 was
	 * written and the armed TRB was never fetched" - the wedge.
	 *
	 * Watch for the opposite failure: if the core does not clear CMDACT
	 * promptly the arbiter sits in POLL to its 1 ms cmdTimeout and stalls
	 * video doorbells, which drops frames. QUIET_TO / TO_CMD below count
	 * that.
	 */
	sys_write32(0U, UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_VID_CMD);
	printk("dwc3: arb VID_CMD=0x%08x HOLD_SEL=0x%08x QUIET_OTHER=%u\n",
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_VID_CMD),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_HOLD_SEL),
	       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_QUIET_OTHER));
#endif
	printk("dwc3: GSBUSCFG0=0x%08x GSBUSCFG1=0x%08x GCTL=0x%08x trb=%08x/%08x\n",
	       sys_read32(base + UDC_DWC3_GSBUSCFG0),
	       sys_read32(base + UDC_DWC3_GSBUSCFG1),
	       sys_read32(base + UDC_DWC3_GCTL),
	       eng_rings ? sys_read32(USB_ENGINE_BASE + USB_ENGINE_RING_TRB_CTRL(0)) : 0U,
	       eng_rings ? sys_read32(USB_ENGINE_BASE + USB_ENGINE_RING_TRB_CTRL(1)) : 0U);
}

/*
 * Lattice lsc_usb_phy_reset, run right after DCTL.CSFTRST. Nothing in
 * this tree or in the Soft-IP programmed the PHY before; it ran at its
 * power-on defaults. Word offsets 0x4000..0x6002 are the USB3/USB2 PHY
 * CSRs inside the USB23 LMMI window (bridge consumes address [16:0]).
 * Values are the "PE & New Eval board, internal clock" set, the ones the
 * licensed Lattice image used on this board.
 */
/*
 * tinyCLUNX33: 0. The table below is the FLIR UAB's "internal clock" PHY
 * setup. This board clocks the PHY from REFIN_CLK_P_M (selected in the
 * lattice_usb23 quirk) and enumerates at SuperSpeed with the PHY CSRs at
 * their power-on defaults; with this table applied it falls back to
 * full-speed and EP0 fails (descriptor read error -71).
 */
uint32_t udc_dwc3_lattice_phy;

UDC_DWC3_XIP static void udc_dwc3_lattice_phy_init(const mm_reg_t base)
{
	static const struct {
		uint32_t off;
		uint32_t val;
	} csr[] = {
		{ 0x18008U, 0x00000100U }, /* 6002 USB2 PHY */
		{ 0x14010U, 0x00000000U }, /* 5004 USB3 PHY */
		{ 0x18004U, 0x83008B69U }, /* 6001 internal clock */
		{ 0x18000U, 0x75440018U }, /* 6000 */
		{ 0x100C8U, 0x00000040U }, /* 4032 */
		{ 0x1008CU, 0x90940001U }, /* 4023 */
		{ 0x10090U, 0x3f7a03d0U }, /* 4024 */
		{ 0x10094U, 0x03d09000U }, /* 4025 */
		{ 0x10040U, 0x7FE7C032U }, /* 4010 */
		{ 0x10010U, 0x80003F25U }, /* 4004 RX EQ */
	};

	/* Core in reset: full write, as Lattice does (GCTL ends up 0). */
	sys_write32(UDC_DWC3_GCTL_CORESOFTRESET, base + UDC_DWC3_GCTL);
	sys_write32(UDC_DWC3_GUSB3PIPECTL_PHYSOFTRST |
		    UDC_DWC3_GUSB3PIPECTL_REQUEST_P1P2P3 |
		    UDC_DWC3_GUSB3PIPECTL_DELAYP0TOP1P2P3 |
		    BIT(19) | /* DELAYP1P2P3 = 1 */
		    FIELD_PREP(UDC_DWC3_GUSB3PIPECTL_TXDEEMPHASIS_MASK, 1U),
		    base + UDC_DWC3_GUSB3PIPECTL);
	sys_write32(UDC_DWC3_GUSB2PHYCFG_PHYSOFTRST |
		    BIT(6) |          /* SUSPHY */
		    (2U << 19) |      /* LSIPD 3 bit times */
		    (9U << 10),       /* USBTRDTIM 8-bit UTMI */
		    base + UDC_DWC3_GUSB2PHYCFG);
	k_busy_wait(5000);

	for (size_t i = 0; i < ARRAY_SIZE(csr); i++) {
		sys_write32(csr[i].val, base + csr[i].off);
	}

	sys_clear_bits(base + UDC_DWC3_GUSB3PIPECTL, UDC_DWC3_GUSB3PIPECTL_PHYSOFTRST);
	sys_clear_bits(base + UDC_DWC3_GUSB2PHYCFG, UDC_DWC3_GUSB2PHYCFG_PHYSOFTRST);
	k_busy_wait(5000);
	sys_clear_bits(base + UDC_DWC3_GCTL, UDC_DWC3_GCTL_CORESOFTRESET);

	printk("dwc3: lattice phy GUSB3PIPECTL=0x%08x GUSB2PHYCFG=0x%08x GCTL=0x%08x rxeq=0x%08x\n",
	       sys_read32(base + UDC_DWC3_GUSB3PIPECTL),
	       sys_read32(base + UDC_DWC3_GUSB2PHYCFG),
	       sys_read32(base + UDC_DWC3_GCTL),
	       sys_read32(base + 0x10010U));
}

static void udc_dwc3_on_soft_reset(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t reg;

	/* Configure and reset the Device Controller */
	/* TODO confirm that DWC_USB3_EN_LPM_ERRATA == 1 */
	reg = UDC_DWC3_DCTL_CSFTRST;
	reg |= FIELD_PREP(UDC_DWC3_DCTL_LPM_NYET_THRES_MASK, 15);
	sys_write32(reg, base + UDC_DWC3_DCTL);
	for (uint32_t spins = 0U; sys_read32(base + UDC_DWC3_DCTL) & UDC_DWC3_DCTL_CSFTRST;) {
		if (++spins > 1000000U) {
			LOG_ERR("DCTL.CSFTRST never cleared: 0x%08x",
				sys_read32(base + UDC_DWC3_DCTL));
			break;
		}
	}

	if (udc_dwc3_lattice_phy != 0U) {
		udc_dwc3_lattice_phy_init(base);
	}

	/* Enable AXI64 bursts for various sizes expected */
	reg = UDC_DWC3_GSBUSCFG0_INCR256BRSTENA;
	reg |= UDC_DWC3_GSBUSCFG0_INCR128BRSTENA;
	reg |= UDC_DWC3_GSBUSCFG0_INCR64BRSTENA;
	reg |= UDC_DWC3_GSBUSCFG0_INCR32BRSTENA;
	reg |= UDC_DWC3_GSBUSCFG0_INCR16BRSTENA;
	reg |= UDC_DWC3_GSBUSCFG0_INCR8BRSTENA;
	reg |= UDC_DWC3_GSBUSCFG0_INCR4BRSTENA;
	sys_set_bits(base + UDC_DWC3_GSBUSCFG0, reg);
	udc_dwc3_lattice_core_cfg(base);

	/*
	 * SS bulk "park mode" (GUCTL1[17]=0, the reset default) lets the
	 * core park one bursting bulk IN endpoint and keep scheduling it.
	 * Linux carries snps,parkmode-disable-ss-quirk for exactly the
	 * failure seen here: with several SS bulk IN endpoints active
	 * (0x85 video burst + 0x82/0x84 ACM), the host starting/stopping
	 * its reads on another bulk IN pipe (cdc-acm port open/close, 16
	 * read URBs) occasionally hangs the whole DP transmit path — link
	 * U0, OUT and EP0 TPs fine, TxFIFO5 full, host -71 EPROTO, only
	 * RUN/STOP recovers. rs13 trace: video doorbells stop within the
	 * SET_CONTROL_LINE_STATE pair of the open, no CPU DepCmd but EP0.
	 * GUCTL1 read 0x0004198a on the wedged board (bit 17 clear).
	 */
	sys_set_bits(base + UDC_DWC3_GUCTL1, UDC_DWC3_GUCTL1_PARKMODE_DISABLE_SS);
	printk("dwc3: GUCTL1=0x%08x (SS park mode off)\n",
	       sys_read32(base + UDC_DWC3_GUCTL1));

	/*
	 * TX thresholding. Lattice leaves GTXTHRCFG at reset (off): a packet
	 * goes out as soon as it is in the FIFO. With PktCnt=4 the core
	 * waits for four packets before it starts a burst; a CHN TRB of one
	 * packet in a 4 KiB FIFO4 then never transmits (xm0w_m: every 0x84
	 * bulk read stopped after its first TRB), and the databook wants
	 * the FIFO to hold the whole threshold, which 3 KiB FIFO2 did not.
	 */
	if (udc_dwc3_txfifo_por != 0U) {
		sys_write32(0U, base + UDC_DWC3_GTXTHRCFG);
	} else {
		reg = UDC_DWC3_GTXTHRCFG_USBTXPKTCNTSEL;
		reg |= FIELD_PREP(UDC_DWC3_GTXTHRCFG_USBTXPKTCNT_MASK, 4);
		reg |= FIELD_PREP(UDC_DWC3_GTXTHRCFG_USBMAXTXBURSTSIZE_MASK, 8);
		sys_write32(reg, base + UDC_DWC3_GTXTHRCFG);
	}

	/* Read the chip identification */
	reg = sys_read32(base + UDC_DWC3_GCOREID);
	LOG_INF("event: coreid=0x%04lx rel=0x%04lx",
		FIELD_GET(UDC_DWC3_GCOREID_CORE_MASK, reg),
		FIELD_GET(UDC_DWC3_GCOREID_REL_MASK, reg));
	__ASSERT_NO_MSG(FIELD_GET(UDC_DWC3_GCOREID_CORE_MASK, reg) == 0x5533);
	/* Always-on boot marker: a dead register block reads 0 here */
	printk("dwc3: GCOREID=0x%08x GHWPARAMS7=0x%08x%s\n", reg,
	       sys_read32(base + UDC_DWC3_GHWPARAMS7),
	       FIELD_GET(UDC_DWC3_GCOREID_CORE_MASK, reg) == 0x5533 ? "" :
	       " (CORE NOT RESPONDING)");

	/* Letting GUID unchanged */
	/* Letting GUSB2PHYCFG and GUSB3PIPECTL unchanged */

	/*
	 * Rebalance TX FIFOs (FIFONUM n = IN ep 0x8n, see DEPCFG). Default
	 * dep≈517 MDWIDTH words (~4KiB @ 64-bit) is tight for the video
	 * endpoints; give each video FIFONUM 8 KiB and size the rest by role.
	 * A bulk IN endpoint needs at least one SS max packet (1024 B = 128
	 * words) plus margin or the core never starts the transfer — an ACM IN
	 * on a 64-word FIFO sits at "remain=N" forever while the host polls.
	 * RAM1 depth from GHWPARAMS7 (0x0ac1 = 2753 words on USB23) must cover
	 * the sum of depths.
	 *
	 * Dual-UVC product: ACM0, UVC0, UVC1, ACM1 → video on FIFO3/4.
	 * FLIR IEBM (app_flir): ACM0, RAW, UVC last → video on FIFO5 0x85.
	 * A 64-word FIFO5 cannot start SS bulk (MPS 1024); that matches
	 * StartXfer xa=1 + HWO stuck + host C Bi 0 bytes.
	 */
	{
		const uint32_t ram1 =
			(uint32_t)FIELD_GET(GENMASK(15, 0),
					    sys_read32(base + UDC_DWC3_GHWPARAMS7));
		/* depths in MDWIDTH units (64-bit → 8 B/unit on this core) */
#if defined(CONFIG_UDC_DWC3_TXFIFO_VIDEO_EP5)
		/*
		 * FIFO5 = UVC 0x85, 8 KiB. FIFO3/4 = RAW INT/bulk.
		 * Phase 1c: FIFONUM2 (ACM0 IN 0x82) 192->384 words. park82 A/B
		 * dumps under live Y16 + CDC-RAW bulk show tx2 (FIFO2 avail)
		 * frozen at 190/192 with ep82 HWO stuck and IN-RECOVER
		 * remain=12 — FIFO2 was full and not draining. 384 words
		 * (3 KiB) gives the ACM0 IN path more margin against the
		 * TxFIFO2/5 refill DMA being starved on the shared AXI slave
		 * during a live video + bulk overlap. sum stays well under
		 * ram1 (2753 words on USB23).
		 */
		const uint16_t dep[] = { 66, 64, 384, 64, 192, 1024, 32, 32 };
#else
		const uint16_t dep[] = { 66, 64, 192, 1024, 1024, 64, 192, 32 };
#endif
		uint32_t addr = 0;
		uint32_t sum = 0;

		for (uint32_t i = 0; i < ARRAY_SIZE(dep); i++) {
			sum += dep[i];
		}
		if (udc_dwc3_txfifo_por != 0U) {
			/* Lattice: GTXFIFOSIZ left at the core reset layout
			 * (FIFO0 0x42, FIFO1..5 0x205 each; GDBGFIFOSPACE
			 * showed tx2=tx5=517 on xm0w_m). FIFO6/7 do not exist
			 * on this core: reading them hangs the bus. */
			const uint32_t d2 = udc_dwc3_txfifo_dep(base, 2U);
			const uint32_t d5 = udc_dwc3_txfifo_dep(base, 5U);

			printk("dwc3: TXFIFO POR d2=%u d5=%u w=%uB%s\n",
			       d2, d5, UDC_DWC3_FIFO_WORD_BYTES,
			       (d2 == UDC_DWC3_TXFIFO_EMPTY_WORDS &&
				d5 == UDC_DWC3_TXFIFO_EMPTY_WORDS) ? "" :
				       " RTL517MISMATCH");
		} else if (sum <= ram1) {
			for (uint32_t i = 0; i < ARRAY_SIZE(dep); i++) {
				sys_write32(FIELD_PREP(UDC_DWC3_GTXFIFOSIZ_TXFSTADDR_MASK,
						       addr) |
						    FIELD_PREP(UDC_DWC3_GTXFIFOSIZ_TXFDEP_MASK,
							       dep[i]),
					    base + UDC_DWC3_GTXFIFOSIZ(i));
				addr += dep[i];
			}
			printk("dwc3: TXFIFO dep %u/%u/%u/%u/%u/%u/%u/%u sum=%u ram1=%u\n",
			       dep[0], dep[1], dep[2], dep[3], dep[4], dep[5],
			       dep[6], dep[7], sum, ram1);
			LOG_INF("TX FIFO rebalance: video FIFONUM3/4/5 dep=%u/%u/%u (sum=%u ram1=%u)",
				dep[3], dep[4], dep[5], sum, ram1);
		} else {
			LOG_WRN("TX FIFO rebalance skipped: need %u > ram1 %u", sum, ram1);
		}
	}

	LOG_INF("GTXTHRCFG=0x%08x GTXFIFOSIZ[0]=0x%08x[dep=%u] [1]=0x%08x[dep=%u] "
		"[2]=0x%08x[dep=%u] [3]=0x%08x[dep=%u] GHWPARAMS7=0x%08x",
		sys_read32(base + UDC_DWC3_GTXTHRCFG),
		sys_read32(base + UDC_DWC3_GTXFIFOSIZ(0)),
		(uint32_t)FIELD_GET(UDC_DWC3_GTXFIFOSIZ_TXFDEP_MASK,
				    sys_read32(base + UDC_DWC3_GTXFIFOSIZ(0))),
		sys_read32(base + UDC_DWC3_GTXFIFOSIZ(1)),
		(uint32_t)FIELD_GET(UDC_DWC3_GTXFIFOSIZ_TXFDEP_MASK,
				    sys_read32(base + UDC_DWC3_GTXFIFOSIZ(1))),
		sys_read32(base + UDC_DWC3_GTXFIFOSIZ(2)),
		(uint32_t)FIELD_GET(UDC_DWC3_GTXFIFOSIZ_TXFDEP_MASK,
				    sys_read32(base + UDC_DWC3_GTXFIFOSIZ(2))),
		sys_read32(base + UDC_DWC3_GTXFIFOSIZ(3)),
		(uint32_t)FIELD_GET(UDC_DWC3_GTXFIFOSIZ_TXFDEP_MASK,
				    sys_read32(base + UDC_DWC3_GTXFIFOSIZ(3))),
		sys_read32(base + UDC_DWC3_GHWPARAMS7));

	/* Setup the event buffer address, size and start event reception */
	memset((void *)cfg->evt_buf, 0, CONFIG_UDC_DWC3_EVENTS_NUM * sizeof(uint32_t));
	sys_write32(HI32((uintptr_t)cfg->evt_buf), base + UDC_DWC3_GEVNTADR_HI(0));
	sys_write32(LO32((uintptr_t)cfg->evt_buf), base + UDC_DWC3_GEVNTADR_LO(0));
	sys_write32(CONFIG_UDC_DWC3_EVENTS_NUM * sizeof(uint32_t), base + UDC_DWC3_GEVNTSIZ(0));
	LOG_INF("Event buffer size is %u bytes", sys_read32(base + UDC_DWC3_GEVNTSIZ(0)));
	sys_write32(0, base + UDC_DWC3_GEVNTCOUNT(0));

	/* Set the USB device configuration, including max supported speed */
	sys_write32(UDC_DWC3_DCFG_PERFRINT_90, base + UDC_DWC3_DCFG);
	switch (cfg->maximum_speed_idx) {
	case UDC_DWC3_SPEED_IDX_SUPER_SPEED:
		LOG_DBG("UDC_DWC3_SPEED_IDX_SUPER_SPEED");
		sys_set_bits(base + UDC_DWC3_DCFG, UDC_DWC3_DCFG_DEVSPD_SUPER_SPEED);
		break;
	case UDC_DWC3_SPEED_IDX_HIGH_SPEED:
		LOG_DBG("UDC_DWC3_SPEED_IDX_HIGH_SPEED");
		sys_set_bits(base + UDC_DWC3_DCFG, UDC_DWC3_DCFG_DEVSPD_HIGH_SPEED);
		break;
	case UDC_DWC3_SPEED_IDX_FULL_SPEED:
		LOG_DBG("UDC_DWC3_SPEED_IDX_FULL_SPEED");
		sys_set_bits(base + UDC_DWC3_DCFG, UDC_DWC3_DCFG_DEVSPD_FULL_SPEED);
		break;
	default:
		CODE_UNREACHABLE;
	}

	/* Set the number of USB3 packets the device can receive at once */
	reg = sys_read32(base + UDC_DWC3_DCFG);
	reg &= ~UDC_DWC3_DCFG_NUMP_MASK;
	reg |= FIELD_PREP(UDC_DWC3_DCFG_NUMP_MASK, 15);
	sys_write32(reg, base + UDC_DWC3_DCFG);

	/* Enable reception of all USB events except UDC_DWC3_DEVTEN_ULSTCNGEN */
	reg = UDC_DWC3_DEVTEN_INACTTIMEOUTRCVEDEN;
	reg |= UDC_DWC3_DEVTEN_VNDRDEVTSTRCVEDEN;
	reg |= UDC_DWC3_DEVTEN_EVNTOVERFLOWEN;
	reg |= UDC_DWC3_DEVTEN_CMDCMPLTEN;
	reg |= UDC_DWC3_DEVTEN_ERRTICERREN;
	reg |= UDC_DWC3_DEVTEN_HIBERNATIONREQEVTEN;
	reg |= UDC_DWC3_DEVTEN_WKUPEVTEN;
	reg |= UDC_DWC3_DEVTEN_CONNECTDONEEN;
	reg |= UDC_DWC3_DEVTEN_USBRSTEN;
	reg |= UDC_DWC3_DEVTEN_DISCONNEVTEN;
	sys_write32(reg, base + UDC_DWC3_DEVTEN);

	/*
	 * Control endpoint pool only. Non-control resources are allocated when
	 * the first of those endpoints is enabled after SET_CONFIGURATION.
	 */
	udc_dwc3_depcmd_start_config(dev, &cfg->ep_data_out[0], 0U);
	DEV_DATA(dev)->startcfg_nonctrl_done = false;
}

static void udc_dwc3_on_usb_reset(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;

	LOG_DBG("Going through DWC3 reset logic");

	/* The RTL must not keep ringing a video endpoint the host just reset */
	udc_dwc3_hw_owned_revoke_all(dev, "usb-reset");
	udc_dwc3_engine_disable();

	/* Host will re-enumerate; non-control pool must be reallocated. */
	DEV_DATA(dev)->startcfg_nonctrl_done = false;

	/* Reset all ongoing transfers on non-control IN endpoints */
	for (int epn = 1; epn < cfg->num_in_eps; epn++) {
		struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_in[epn];

		continue; /* TODO */
		udc_dwc3_depcmd_end_xfer(dev, ep_data, 0);
		udc_dwc3_depcmd_clear_stall(dev, ep_data);
	}

	/* Reset all ongoing transfers on non-control OUT endpoints */
	for (int epn = 1; epn < cfg->num_out_eps; epn++) {
		struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_out[epn];

		continue; /* TODO */
		udc_dwc3_depcmd_end_xfer(dev, ep_data, 0);
		udc_dwc3_depcmd_clear_stall(dev, ep_data);
	}

	/* Perform the USB reset operations manually to improve latency */
	udc_dwc3_set_address(dev, 0);

	/* Let Zephyr set the device address 0 */
	udc_submit_event(dev, UDC_EVT_RESET, 0);
}

static void udc_dwc3_on_connect_done(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	int mps = 0;

	/* Adjust parameters against the connection speed */
	switch (sys_read32(base + UDC_DWC3_DSTS) & UDC_DWC3_DSTS_CONNECTSPD_MASK) {
	case UDC_DWC3_DSTS_CONNECTSPD_FS:
	case UDC_DWC3_DSTS_CONNECTSPD_HS:
		mps = 64;
		break;
	case UDC_DWC3_DSTS_CONNECTSPD_SS:
		mps = 512;
		break;
	}
	__ASSERT_NO_MSG(mps != 0);

	/* Reconfigure control endpoints connection speed */
	udc_get_ep_cfg(dev, USB_CONTROL_EP_OUT)->mps = mps;
	udc_get_ep_cfg(dev, USB_CONTROL_EP_IN)->mps = mps;
	udc_dwc3_depcmd_ep_config(dev, &cfg->ep_data_in[0]);
	udc_dwc3_depcmd_ep_config(dev, &cfg->ep_data_out[0]);

	/* Letting GTXFIFOSIZn unchanged */
	udc_dwc3_evt_fast = true;
}

static void udc_dwc3_on_link_state_event(const struct device *const dev)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t reg;

	reg = sys_read32(base + UDC_DWC3_DSTS);

	switch (reg & UDC_DWC3_DSTS_CONNECTSPD_MASK) {
	case UDC_DWC3_DSTS_CONNECTSPD_SS:
		switch (reg & UDC_DWC3_DSTS_USBLNKST_MASK) {
		case UDC_DWC3_DSTS_USBLNKST_USB3_U0:
			LOG_DBG("DSTS_USBLNKST_USB3_U0");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_U1:
			LOG_DBG("DSTS_USBLNKST_USB3_U1");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_U2:
			LOG_DBG("DSTS_USBLNKST_USB3_U2");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_U3:
			LOG_DBG("DSTS_USBLNKST_USB3_U3");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_SS_DIS:
			LOG_DBG("DSTS_USBLNKST_USB3_SS_DIS");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_RX_DET:
			LOG_DBG("DSTS_USBLNKST_USB3_RX_DET");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_SS_INACT:
			LOG_DBG("DSTS_USBLNKST_USB3_SS_INACT");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_POLL:
			LOG_DBG("DSTS_USBLNKST_USB3_POLL");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_RECOV:
			LOG_DBG("DSTS_USBLNKST_USB3_RECOV");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_HRESET:
			LOG_DBG("DSTS_USBLNKST_USB3_HRESET");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_CMPLY:
			LOG_DBG("DSTS_USBLNKST_USB3_CMPLY");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_LPBK:
			LOG_DBG("DSTS_USBLNKST_USB3_LPBK");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB3_RESET_RESUME:
			LOG_DBG("DSTS_USBLNKST_USB3_RESET_RESUME");
			break;
		default:
			LOG_ERR("unknown USB3 link state");
		}
		break;
	case UDC_DWC3_DSTS_CONNECTSPD_HS:
	case UDC_DWC3_DSTS_CONNECTSPD_FS:
		switch (reg & UDC_DWC3_DSTS_USBLNKST_MASK) {
		case UDC_DWC3_DSTS_USBLNKST_USB2_ON_STATE:
			LOG_DBG("DSTS_USBLNKST_USB2_ON_STATE");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB2_SLEEP_STATE:
			LOG_DBG("DSTS_USBLNKST_USB2_SLEEP_STATE");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB2_SUSPEND_STATE:
			LOG_DBG("DSTS_USBLNKST_USB2_SUSPEND_STATE");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB2_DISCONNECTED:
			LOG_DBG("DSTS_USBLNKST_USB2_DISCONNECTED");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB2_EARLY_SUSPEND:
			LOG_DBG("DSTS_USBLNKST_USB2_EARLY_SUSPEND");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB2_RESET:
			LOG_DBG("DSTS_USBLNKST_USB2_RESET");
			break;
		case UDC_DWC3_DSTS_USBLNKST_USB2_RESUME:
			LOG_DBG("DSTS_USBLNKST_USB2_RESUME");
			break;
		default:
			LOG_ERR("unknown USB2 link state");
		}
		break;
	default:
		LOG_ERR("unknown connection speed");
	}
}

/*
 * Handle completion of a CONTROL IN packet (device -> host).
 *
 * Further characterize which type of CONTROL IN packet that is.
 * Handle actions common to all CONTROL IN packets.
 */
static void udc_dwc3_on_ctrl_in(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_in[0];
	const uint32_t trb_trbctl = ep_data->trb_buf[0].ctrl & UDC_DWC3_TRB_CTRL_TRBCTL_MASK;
	struct net_buf *buf;

	if (udc_dwc3_ep0_trb_setup_pending(ep_data)) {
		udc_dwc3_health_setup_pending++;
		priv->ep0_setup_pending = true;
		priv->ep0_data_inflight = false;
		buf = udc_buf_get(&ep_data->cfg);
		if (buf != NULL) {
			udc_submit_ep_event(dev, buf, -ECONNRESET);
		}
		udc_ep_set_busy(&ep_data->cfg, false);
		/* Re-arm and return. A snapshot here runs on the event thread
		 * and the host's next SETUP arrives before this one is serviced. */
		udc_dwc3_ep0_in_setup_pending(dev, "IN-setup-pending");
		return;
	}

	buf = udc_buf_get(&ep_data->cfg);
	if (buf == NULL) {
		/* Stale EP0 completion under UVC — do not raise UDC_EVT_ERROR. */
		LOG_WRN("CTRL IN completion with no buffer");
		return;
	}

	if (trb_trbctl == UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_STATUS_2 ||
	    trb_trbctl == UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_STATUS_3) {
		buf->len = 0;
		priv->ep0_status_nrd = false;
		LOG_HEXDUMP_DBG(buf->data, buf->len, "CTRL STATUS packet sent");
	} else if (trb_trbctl == UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_DATA) {
		const uint32_t residual =
			FIELD_GET(UDC_DWC3_TRB_STATUS_BUFSIZ_MASK, ep_data->trb_buf[0].status);

		priv->ep0_data_inflight = false;
		if (residual != 0) {
			LOG_WRN("CTRL DATA IN short: requested %u residual %u (sent %u)",
				buf->len, residual, buf->len - residual);
		}
		LOG_HEXDUMP_DBG(buf->data, buf->len, "CTRL DATA packet sent");
	} else if (trb_trbctl == UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_SETUP) {
		LOG_ERR("Unexpected SETUP IN packet");
	} else {
		LOG_ERR("Unexpected IN packet type: 0x%x", trb_trbctl);
	}

	udc_submit_ep_event(dev, buf, 0);

	/* Used when receiving a completed buffer from the hardware: mark as free */
	udc_ep_set_busy(&ep_data->cfg, false);

	udc_dwc3_next_ctrl(dev, ep_data);
}

/*
 * Handle completion of a CONTROL OUT packet (host -> device).
 *
 * Further characterize which type of CONTROL OUT packet that is.
 * Handle actions common to all CONTROL OUT packets.
 */
static void udc_dwc3_on_ctrl_out(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_out[0];
	const uint32_t trb_trbctl = ep_data->trb_buf[0].ctrl & UDC_DWC3_TRB_CTRL_TRBCTL_MASK;
	const uint32_t trb_status = ep_data->trb_buf[0].status;
	struct net_buf *buf;

	if (trb_trbctl != UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_SETUP &&
	    udc_dwc3_ep0_trb_setup_pending(ep_data)) {
		udc_dwc3_health_setup_pending++;
		priv->ep0_setup_pending = true;
		priv->ep0_data_inflight = false;
		buf = udc_buf_get(&ep_data->cfg);
		if (buf != NULL) {
			udc_submit_ep_event(dev, buf, -ECONNRESET);
		}
		udc_ep_set_busy(&ep_data->cfg, false);
		udc_dwc3_ep0_restart_for_setup(dev, "OUT-setup-pending");
		return;
	}

	if (trb_trbctl == UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_SETUP) {
		struct usb_setup_packet *setup;

		buf = udc_buf_peek(&ep_data->cfg);
		if (buf == NULL) {
			LOG_WRN("missing buffer for SETUP packet");
			return;
		}

		setup = (struct usb_setup_packet *)buf->data;

		/* Latency optimization: set the address immediately to be able to be able
		 * to ACK/NAK the first packets from the host with the new address,
		 * otherwise the host issue a reset.
		 */
		if (setup->bmRequestType == USB_REQTYPE_TYPE_STANDARD &&
		    setup->bRequest == USB_SREQ_SET_ADDRESS) {
			udc_dwc3_set_address(dev, setup->wValue);
		}

		/* Update the size to what the hardware reports */
		buf->len = buf->size - FIELD_GET(UDC_DWC3_TRB_STATUS_BUFSIZ_MASK, trb_status);
		memcpy(udc_dwc3_last_setup, buf->data, sizeof(udc_dwc3_last_setup));
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
		/* CDC SET_CONTROL_LINE_STATE: park video only on the DTR 0->1
		 * edge (acm_port_activate submits its 16 read URBs right after
		 * this status stage). rs15 armed on every 21 22 incl. close, so
		 * one hold spanned close -> reopen gap -> 03 -> 01: ~5 frames
		 * per command instead of ~1. */
		if (udc_dwc3_last_setup[0] == 0x21U && udc_dwc3_last_setup[1] == 0x22U) {
			udc_dwc3_open_hold_dtr(udc_dwc3_last_setup[2] & 0x01U);
		}
#endif
		DWC3_TRACE("ep0: SETUP %02x %02x %02x %02x %02x %02x %02x %02x\n",
		       udc_dwc3_last_setup[0], udc_dwc3_last_setup[1],
		       udc_dwc3_last_setup[2], udc_dwc3_last_setup[3],
		       udc_dwc3_last_setup[4], udc_dwc3_last_setup[5],
		       udc_dwc3_last_setup[6], udc_dwc3_last_setup[7]);

		LOG_HEXDUMP_DBG(buf->data, buf->len, "SETUP received");

		/* The buffer will directly be taken from the UDC queue */
		udc_setup_received(dev, NULL);
	} else {
		buf = udc_buf_get(&ep_data->cfg);
		if (buf == NULL) {
			LOG_WRN("CTRL OUT completion with no buffer");
			return;
		}

		/* Update the size to what the hardware reports */
		buf->len = buf->size - FIELD_GET(UDC_DWC3_TRB_STATUS_BUFSIZ_MASK, trb_status);

		if (trb_trbctl == UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_DATA) {
			priv->ep0_data_inflight = false;
			LOG_HEXDUMP_DBG(buf->data, buf->len, "CTRL DATA received");
		} else if (trb_trbctl == UDC_DWC3_TRB_CTRL_TRBCTL_CONTROL_STATUS_3) {
			buf->len = 0;
			priv->ep0_status_nrd = false;
			LOG_HEXDUMP_DBG(buf->data, buf->len, "CTRL STATUS received");
		} else {
			LOG_ERR("Unexpected OUT packet type: 0x%x", trb_trbctl);
		}

		udc_submit_ep_event(dev, buf, 0);
	}

	/* Used when receiving a completed buffer from the hardware: mark as free */
	udc_ep_set_busy(&ep_data->cfg, false);

	udc_dwc3_next_ctrl(dev, ep_data);
}

static void udc_dwc3_on_xfer_not_ready(const struct device *const dev,
				       const uint32_t evt)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	const int epn = FIELD_GET(UDC_DWC3_DEPEVT_EPN_MASK, evt);

	switch (evt & UDC_DWC3_DEPEVT_STATUS_B3_MASK) {
	case UDC_DWC3_DEPEVT_STATUS_B3_CONTROL_SETUP:
		LOG_DBG("UDC_DWC3_DEPEVT_XFERNOTREADY_CONTROL_SETUP");
		break;
	case UDC_DWC3_DEPEVT_STATUS_B3_CONTROL_DATA:
		LOG_DBG("UDC_DWC3_DEPEVT_XFERNOTREADY_CONTROL_DATA");
		/* Wrong-direction DATA NRDY: Lattice-ref EndXfer + stall-restart. */
		if (priv->ep0_data_inflight && (uint8_t)epn != priv->ep0_data_dir) {
			struct udc_dwc3_ep_data *const ep_data =
				(priv->ep0_data_dir != 0U) ? &cfg->ep_data_in[0]
							   : &cfg->ep_data_out[0];

			udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
			udc_dwc3_ep0_stall_and_restart(dev);
		}
		break;
	case UDC_DWC3_DEPEVT_STATUS_B3_CONTROL_STATUS:
		LOG_DBG("UDC_DWC3_DEPEVT_XFERNOTREADY_CONTROL_STATUS");
		if (priv->ep0_setup_pending) {
			udc_dwc3_ep0_restart_for_setup(dev, "STATUS-setup-pending");
			break;
		}
		priv->ep0_status_nrd = true;
		udc_dwc3_next_ctrl(dev, &cfg->ep_data_in[0]);
		udc_dwc3_next_ctrl(dev, &cfg->ep_data_out[0]);
		break;
	}
}

#if defined(CONFIG_UDC_DWC3_OUT_NOTREADY_RETAKE)
/*
 * Drop and retake a bulk OUT transfer resource without clearing the ring
 * (ordinary DepEndXfer zeroes head/tail and desyncs the class).
 */
static void udc_dwc3_out_notready_recycle(const struct device *const dev,
					  struct udc_dwc3_ep_data *const ep_data)
{
	const uint32_t tail = ep_data->tail;

	udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn),
			UDC_DWC3_DEPCMD_DEPENDXFER |
			FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, ep_data->xferrscidx));
	k_busy_wait(1000);

	udc_dwc3_depcmd_start_xfer_trb(dev, ep_data, &ep_data->trb_buf[tail]);
}

static void udc_dwc3_on_xfer_not_ready_norm(const struct device *const dev,
					    const uint32_t evt)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	const int epn = FIELD_GET(UDC_DWC3_DEPEVT_EPN_MASK, evt);
	struct udc_dwc3_ep_data *const ep_data =
		(epn & 1) ? &cfg->ep_data_in[epn >> 1] : &cfg->ep_data_out[epn >> 1];
	static int64_t last_retake_ms[16];
	const int64_t now = k_uptime_get();
	const uint8_t oidx = USB_EP_GET_IDX(ep_data->cfg.addr);

	if (ep_data->trb_buf == NULL || USB_EP_DIR_IS_IN(ep_data->cfg.addr)) {
		return;
	}

	if (ep_data->net_buf[ep_data->tail] == NULL ||
	    (ep_data->trb_buf[ep_data->tail].ctrl & UDC_DWC3_TRB_CTRL_HWO) == 0U) {
		return;
	}

	/* Cooldown: EndXfer spam under UVC wedges EP0 (Malformed setup). */
	if (oidx < ARRAY_SIZE(last_retake_ms) &&
	    (now - last_retake_ms[oidx]) < 200) {
		return;
	}

	/*
	 * Prefer UpdateXfer first.  EndXfer(ForceRM) under Soft-IP UVC has
	 * wedged EP0; only recycle if the armed TRB is still stuck after a
	 * nudge (next NOTREADY after cooldown).
	 */
	static uint8_t notready_escalated[16];

	if (oidx < ARRAY_SIZE(notready_escalated) && notready_escalated[oidx] == 0U) {
		DWC3_TRACE("OUT-NOTREADY ep=0x%02x armed, UpdateXfer (tail=%u)\n",
		       ep_data->cfg.addr, ep_data->tail);
		udc_dwc3_depcmd_update_xfer(dev, ep_data);
		notready_escalated[oidx] = 1U;
	} else {
		/* Prefer UpdateXfer-only under Soft-IP; EndXfer kept as last resort. */
		DWC3_TRACE("OUT-NOTREADY ep=0x%02x armed, UpdateXfer-retry (tail=%u)\n",
		       ep_data->cfg.addr, ep_data->tail);
		udc_dwc3_depcmd_update_xfer(dev, ep_data);
		if (oidx < ARRAY_SIZE(notready_escalated)) {
			notready_escalated[oidx] = 0U;
		}
	}
	if (oidx < ARRAY_SIZE(last_retake_ms)) {
		last_retake_ms[oidx] = now;
	}
}
#endif /* CONFIG_UDC_DWC3_OUT_NOTREADY_RETAKE */
static void udc_dwc3_on_xfer_not_ready_nonctrl(const struct device *const dev,
					       const uint32_t evt)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	const int epn = FIELD_GET(UDC_DWC3_DEPEVT_EPN_MASK, evt);
	struct udc_dwc3_ep_data *const ep_data = _EP_DATA_FROM_EPN(cfg, epn);

	if (ep_data->net_buf[ep_data->tail] != NULL ||
	    udc_buf_peek(&ep_data->cfg) != NULL) {
		udc_dwc3_depcmd_start_xfer(dev, ep_data);
	}

	k_work_submit_to_queue(udc_get_work_q(), &ep_data->work);
}

static void udc_dwc3_on_xfer_done(const struct device *const dev,
				  struct udc_dwc3_ep_data *const ep_data)
{
	volatile struct udc_dwc3_trb *const trb = &ep_data->trb_buf[ep_data->tail];

	switch (trb->status & UDC_DWC3_TRB_STATUS_TRBSTS_MASK) {
	case UDC_DWC3_TRB_STATUS_TRBSTS_OK:
		break;
	case UDC_DWC3_TRB_STATUS_TRBSTS_MISSEDISOC:
		LOG_ERR("UDC_DWC3_TRB_STATUS_TRBSTS_MISSEDISOC");
		break;
	case UDC_DWC3_TRB_STATUS_TRBSTS_SETUPPENDING:
		udc_dwc3_health_setup_pending++;
		LOG_ERR("UDC_DWC3_TRB_STATUS_TRBSTS_SETUPPENDING");
		break;
	case UDC_DWC3_TRB_STATUS_TRBSTS_XFERINPROGRESS:
		LOG_ERR("UDC_DWC3_TRB_STATUS_TRBSTS_XFERINPROGRESS");
		break;
	case UDC_DWC3_TRB_STATUS_TRBSTS_ZLPPENDING:
		LOG_ERR("UDC_DWC3_TRB_STATUS_TRBSTS_ZLPPENDING");
		break;
	default:
		CODE_UNREACHABLE;
	}
}

static bool udc_dwc3_ep_is_hw_in(const struct udc_dwc3_ep_data *ep_data)
{
	const uint8_t addr = ep_data->cfg.addr;

	if (!USB_EP_DIR_IS_IN(addr)) {
		return false;
	}

	return (CONFIG_UDC_DWC3_HW_IN_EP_MASK & BIT(USB_EP_GET_IDX(addr))) != 0U;
}

/*
 * Bulk IN XferNotReady with a hardware-owned TRB already queued.
 *
 * The core posts this when the host polls the pipe and the active transfer
 * does not match the ring. Status bit 15 set means a transfer resource is
 * live but has no TRB (UpdateXfer). Clear means no transfer is active
 * (StartXfer on the armed TRB). Video stays on the RTL ring.
 */
UDC_DWC3_XIP static void udc_dwc3_on_bulk_in_not_ready(const struct device *const dev,
						    const uint32_t evt_raw)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	const int epn = FIELD_GET(UDC_DWC3_DEPEVT_EPN_MASK, evt_raw);
	struct udc_dwc3_ep_data *ep_data;
	volatile struct udc_dwc3_trb *trb;
	static uint32_t last_ms[16];
	uint32_t now;
	uint8_t idx;
	uint32_t old_rsc;
	bool was_active;

	if ((epn & 1) == 0 || (epn >> 1) >= cfg->num_in_eps) {
		return;
	}

	ep_data = &cfg->ep_data_in[epn >> 1];
	if (ep_data->trb_buf == NULL ||
	    (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) != USB_EP_TYPE_BULK ||
	    udc_dwc3_ep_is_hw_in(ep_data)) {
		return;
	}

	trb = &ep_data->trb_buf[ep_data->tail];
	if (ep_data->net_buf[ep_data->tail] == NULL ||
	    (trb->ctrl & (UDC_DWC3_TRB_CTRL_HWO | UDC_DWC3_TRB_CTRL_SW_PENDING)) !=
		    UDC_DWC3_TRB_CTRL_HWO) {
		return;
	}

	idx = USB_EP_GET_IDX(ep_data->cfg.addr);
	now = k_uptime_get_32();
	/*
	 * Stamp bit 1 is "last command was UpdateXfer". A 0x10ca StartXfer
	 * is followed within about 10 ms by 0x90ca, which asks for
	 * UpdateXfer. One shared cooldown dropped that second event and
	 * left DEPCMD on StartXfer.
	 */
	{
		const uint32_t stamp = (idx < ARRAY_SIZE(last_ms)) ? last_ms[idx] : 0U;
		const bool recent = stamp != 0U && (now - (stamp & ~3U)) < 100U;
		const bool last_upd = (stamp & 2U) != 0U;
		const bool active =
			(evt_raw & UDC_DWC3_DEPEVT_STATUS_TRANSFER_ACTIVE) != 0U &&
			ep_data->xfer_active && ep_data->xferrscidx != 0U;

		if (active) {
			uint32_t fifo = 0U;

			if (recent && last_upd) {
				return;
			}
			if (idx < ARRAY_SIZE(last_ms)) {
				last_ms[idx] = (now & ~3U) | 1U | 2U;
			}
			/* POR depth of FIFO2 (0x82) and FIFO4 (0x84) is 517.
			 * Less than that means the beat is already in the
			 * FIFO. UpdateXfer then leaves it there, HWO set. */
			if (ep_data->cfg.addr == 0x82U) {
				fifo = 2U;
			} else if (ep_data->cfg.addr == 0x84U) {
				fifo = 4U;
			}
			if (fifo != 0U) {
				/* 0x82/0x84 doorbells belong to the ring.
				 * This resource index is the software copy
				 * and is not the TRB the ring armed. */
				return;
			}
			printk("dwc3: IN-NRDY ep=0x%02x UpdateXfer rsc=%u tail=%u\n",
			       ep_data->cfg.addr, ep_data->xferrscidx, ep_data->tail);
			udc_dwc3_depcmd_update_xfer(dev, ep_data);
			return;
		}
		if (recent) {
			return;
		}
		/*
		 * 0x82/0x84 doorbells belong to BulkRing. Active-bit-clear
		 * NRDY still arrives while resource 3 is held: post_n is
		 * already 0, StartXfer returns CMDERR 0x00031006, and the
		 * EndXfer below drops the resource the ring is waiting on.
		 * That retry blocks the event thread and video doorbells
		 * stop. The ring's miss path is the recovery. CPU
		 * StartXfer remains for any other bulk IN.
		 */
		if (ep_data->cfg.addr == 0x82U || ep_data->cfg.addr == 0x84U) {
			return;
		}
		if (idx < ARRAY_SIZE(last_ms)) {
			last_ms[idx] = (now & ~3U) | 1U;
		}
	}

	/*
	 * Core says no transfer is active. start_xfer_trb skips the command
	 * while xfer_active is set, which is how this NRDY was ignored.
	 * A failed StartXfer means the old resource is still held: end that
	 * resource without touching the ring, then start the armed TRB.
	 */
	old_rsc = ep_data->xferrscidx;
	was_active = ep_data->xfer_active;
	ep_data->xfer_active = false;
	ep_data->xferrscidx = 0U;
	printk("dwc3: IN-NRDY ep=0x%02x StartXfer tail=%u old=%u\n",
	       ep_data->cfg.addr, ep_data->tail, old_rsc);
	udc_dwc3_depcmd_start_xfer_trb(dev, ep_data, trb);
	/* was_active is cleared by the failed StartXfer above, and also by
	 * the previous NRDY. The resource index can still be live in the
	 * core (CMDERR 0x00031006, idx 3) while xfer_active is already
	 * false. Skipping EndXfer in that case retries StartXfer forever. */
	if (ep_data->xfer_active || old_rsc == 0U) {
		return;
	}

	printk("dwc3: IN-NRDY ep=0x%02x EndXfer rsc=%u after StartXfer CMDERR\n",
	       ep_data->cfg.addr, old_rsc);
	udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn),
			UDC_DWC3_DEPCMD_DEPENDXFER |
			FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, old_rsc));
	k_busy_wait(1000);
	ep_data->xfer_active = false;
	ep_data->xferrscidx = 0U;
	udc_dwc3_depcmd_start_xfer_trb(dev, ep_data, trb);
}

/* rs15c: OUT-side counterpart of the ACM82 trace (SRP CRC_ERR on 0x01). */
__attribute__((noinline, section(".text")))
static void udc_dwc3_acm01_trace(uint32_t evt, const struct net_buf *buf,
				 uint32_t sts, const struct udc_dwc3_ep_data *ep_data)
{
	DWC3_TRACE("ACM01 t=%u evt=0x%08x len=%u sts=0x%08x tl=%u hd=%u d=%02x%02x%02x%02x\n",
	       (uint32_t)k_uptime_get(), evt, buf->len, sts, ep_data->tail,
	       ep_data->head, buf->len > 0U ? buf->data[0] : 0U,
	       buf->len > 1U ? buf->data[1] : 0U, buf->len > 2U ? buf->data[2] : 0U,
	       buf->len > 3U ? buf->data[3] : 0U);
}

static void udc_dwc3_on_xfer_done_norm(const struct device *const dev,
				       const uint32_t evt)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	const int epn = FIELD_GET(UDC_DWC3_DEPEVT_EPN_MASK, evt);
	struct udc_dwc3_ep_data *const ep_data =
		(epn & 1) ? &cfg->ep_data_in[epn >> 1] : &cfg->ep_data_out[epn >> 1];
	volatile struct udc_dwc3_trb *const trb = &ep_data->trb_buf[ep_data->tail];
	struct net_buf *buf;
	int ret;
	const int acm_slot = udc_dwc3_acm_slot(ep_data->cfg.addr);

	if (acm_slot >= 0) {
		udc_dwc3_acm_xfer_evt[acm_slot]++;
	}
	if (ep_data->cfg.addr == 0x82U) {
		DWC3_TRACE("ACM82 t=%u evt=0x%08x hwo=%u nb=%u tl=%u hd=%u\n",
		       (uint32_t)k_uptime_get(), evt,
		       (trb->ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U,
		       ep_data->net_buf[ep_data->tail] != NULL,
		       ep_data->tail, ep_data->head);
	}
	if (udc_dwc3_restart_skip_ep != 0U &&
	    ep_data->cfg.addr == udc_dwc3_restart_skip_ep) {
		udc_dwc3_restart_skip_ep = 0U;
		return;
	}

	/*
	 * RTL-owned UVC IN: uvcmanager writes TRBs and rings UpdateXfer.  There
	 * is no software net_buf on the ring; retiring here races the hardware
	 * and produces host-side EPROTO (-71).
	 */
	if (ep_data->cfg.addr == 0x85) {
		static uint32_t n85d;

		if (n85d < 0U) { /* off: see ev85 */
			DWC3_TRACE("dwc3: 0x85 xfer_done hw_owned=%d hwin=%d tail=%u hwo=%d nb=%p\n",
			       ep_data->hw_owned, udc_dwc3_ep_is_hw_in(ep_data),
			       ep_data->tail,
			       (trb->ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U,
			       ep_data->net_buf[ep_data->tail]);
			n85d++;
		}
	}

	if (ep_data->hw_owned) {
		ep_data->hw_owned_evts++;
		if (ep_data->cfg.addr == 0x82U) {
			DWC3_TRACE("ACM82 t=%u drop hw_owned\n", (uint32_t)k_uptime_get());
		}
		return;
	}
	if (udc_dwc3_ep_is_hw_in(ep_data)) {
		if (ep_data->cfg.addr == 0x82U) {
			DWC3_TRACE("ACM82 t=%u drop hwin\n", (uint32_t)k_uptime_get());
		}
		return;
	}

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	if (ep_data->cfg.addr == 0x85) {
		(void)lattice_usb23_iebm_retire(dev, 0x85);
		return;
	}
#endif

	/* No CPU buffer at tail: residual HWO=0 on an idle slot — ignore. */
	if (ep_data->net_buf[ep_data->tail] == NULL) {
		udc_dwc3_nv_drop_nb_null++;
		if (ep_data->cfg.addr == 0x82U) {
			DWC3_TRACE("ACM82 t=%u drop nobuf\n", (uint32_t)k_uptime_get());
		}
		return;
	}

	/*
	 * Soft-IP posts XferInProgress while the descriptor can still be HWO.
	 * Retiring early desyncs ACM IN (shell output stalls, then OUT wedges).
	 */
	if ((trb->ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
		udc_dwc3_nv_drop_hwo++;
		if (udc_dwc3_nv_drop_hwo <= 8U) {
			DWC3_TRACE("dwc3: nv hwo-set ep=0x%02x tl=%u hd=%u ctrl=0x%08x sts=0x%08x evt=0x%08x\n",
			       ep_data->cfg.addr, ep_data->tail, ep_data->head,
			       trb->ctrl, trb->status, evt);
		}
		return;
	}
	/* Slot posted to the BulkRing and not yet written by it. */
	if ((trb->ctrl & UDC_DWC3_TRB_CTRL_SW_PENDING) != 0U) {
		if (ep_data->cfg.addr == 0x82U) {
			DWC3_TRACE("ACM82 t=%u drop pending tl=%u\n",
			       (uint32_t)k_uptime_get(), ep_data->tail);
		}
		return;
	}

	/*
	 * Latch TRB status before retiring the ring slot. Soft-IP pop_trb()
	 * does not zero the TRB today, but LiteX soak proved reading residual
	 * after clear yields MPS-sized garbage into CDC ACM (shell fed its
	 * own prompt). Keep the latch + underflow guard for both trees.
	 */
	const uint32_t trb_status_done = trb->status;

	buf = udc_dwc3_pop_trb(dev, ep_data);
	if (buf == NULL) {
		/*
		 * Under UVC the controller posts occasional DEPEVTs with no
		 * matching CPU net_buf (stale / HW-IN bleed). Raising
		 * UDC_EVT_ERROR here used to take ACM down mid-SRP.
		 */
		if (ep_data->cfg.addr == 0x82U) {
			DWC3_TRACE("ACM82 t=%u drop pop\n", (uint32_t)k_uptime_get());
		}
		return;
	}

	LOG_DBG("XFER_DONE_NORM: EP 0x%02x, data %p", ep_data->cfg.addr, (void *)buf->data);
	if (acm_slot >= 0) {
		udc_dwc3_acm_xfer_ret[acm_slot]++;
	}
	if (ep_data->cfg.addr == 0x82U) {
		DWC3_TRACE("ACM82 t=%u ret len=%u sts=0x%08x\n",
		       (uint32_t)k_uptime_get(), buf->len, trb_status_done);
	}
	udc_dwc3_on_xfer_done(dev, ep_data);

	/* For buffers coming from the host, update the size actually received */
	if (USB_EP_DIR_IS_OUT(ep_data->cfg.addr)) {
		const uint32_t residual =
			FIELD_GET(UDC_DWC3_TRB_STATUS_BUFSIZ_MASK, trb_status_done);

		buf->len = (residual <= buf->size) ? (buf->size - residual) : 0U;
		udc_dwc3_out_data_fence(buf);
		if (ep_data->cfg.addr == 0x01U) {
			udc_dwc3_acm01_trace(evt, buf, trb_status_done, ep_data);
		}
	}

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	{
		struct udc_dwc3_data *const priv = udc_get_private(dev);

		if (ep_data->cfg.addr == 0x85 &&
		    (priv->iebm_complete_cb != NULL ||
		     priv->iebm_complete_ep == 0x85)) {
			/* IEBM pages are not class-owned; submitting them
			 * returns -ENOTSUP and the stack takes the EP down.
			 * Keep xfer_active so the next page is UpdateXfer.
			 * After STREAMOFF the cb is cleared; still unref.
			 */
			if (priv->iebm_complete_cb != NULL &&
			    priv->iebm_complete_ep == ep_data->cfg.addr) {
				priv->iebm_complete_cb(dev, ep_data->cfg.addr,
						       priv->iebm_complete_user);
			}
			net_buf_unref(buf);
			k_work_submit(&ep_data->work);
			return;
		}
	}
#endif

	ret = udc_submit_ep_event(dev, buf, 0);
	if (ret != 0) {
		LOG_ERR("Failed to submit buffer %p: %d", buf, ret);
	}

	/* We just made some room for a new buffer, check if something more to enqueue */
	k_work_submit(&ep_data->work);
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
/*
 * BulkRing pushed a completion for this buffer and the CPU ring still
 * holds it. The matching DEPEVT is dropped when HWO or SW_PENDING is
 * set, and that event is not retried. Clear those bits and retire this
 * tail only. A later DEPEVT then sees an empty slot or the next buffer
 * still owned, and does not pop it.
 */
void udc_dwc3_engine_slot_done(const struct device *dev, uint8_t addr,
			       uint32_t data_addr, uint32_t len)
{
	struct udc_dwc3_ep_data *const ep_data =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, addr);
	struct net_buf *buf;
	volatile struct udc_dwc3_trb *trb;
	uint32_t epn;
	static uint32_t nret;

	ARG_UNUSED(len);
	if (ep_data == NULL || ep_data->trb_buf == NULL) {
		return;
	}
	buf = ep_data->net_buf[ep_data->tail];
	if (buf == NULL ||
	    !udc_dwc3_acm_dma_match(addr, (uint8_t)ep_data->tail, buf, data_addr)) {
		return;
	}
	if (USB_EP_DIR_IS_IN(addr)) {
		udc_dwc3_in_vid_rel(addr);
	}
	trb = &ep_data->trb_buf[ep_data->tail];
	if ((trb->ctrl & (UDC_DWC3_TRB_CTRL_HWO | UDC_DWC3_TRB_CTRL_SW_PENDING)) != 0U) {
		trb->ctrl &= ~(UDC_DWC3_TRB_CTRL_HWO | UDC_DWC3_TRB_CTRL_SW_PENDING);
		if (nret < 8U) {
			DWC3_TRACE("dwc3: engine retire ep=0x%02x addr=%08x\n",
			       addr, data_addr);
		}
		nret++;
	}
	epn = ((uint32_t)USB_EP_GET_IDX(addr) << 1) |
	      (USB_EP_DIR_IS_IN(addr) ? 1U : 0U);
	{
		const uint8_t done = (uint8_t)ep_data->tail;
		const uint8_t tag = (addr == 0x82U) ? udc_dwc3_acm82_map[done] : 0U;

		udc_dwc3_on_xfer_done_norm(dev, epn << 1);
		/* Pop cleared this slot. The successor keeps its own half. */
		if (addr == 0x82U && ep_data->net_buf[done] == NULL) {
			udc_dwc3_acm82_release(done);
		}
		/* The ring consumed two hardware slots for one reply. pop()
		 * ignores the empty tail, so step past it here. */
		if ((tag & UDC_DWC3_ACM82_CHAIN) != 0U &&
		    ep_data->net_buf[ep_data->tail] == NULL) {
			ep_data->trb_buf[ep_data->tail].ctrl = 0U;
			udc_dwc3_ring_inc(&ep_data->tail,
					  CONFIG_UDC_DWC3_TRB_NUM - 1U);
			ep_data->full = false;
		}
	}
}
#endif

#if defined(CONFIG_UDC_DWC3_IN_COMPLETION_POLL)
/*
 * Soft-IP sometimes clears HWO on a CPU-managed IN TRB without posting a
 * DEPEVT. Require HWO clear across two 100 ms wakes before retiring to avoid
 * the desync seen with immediate software-retire.
 */
static uint8_t udc_dwc3_in_poll_grace[32];

static void udc_dwc3_in_completion_poll_tick(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	uint32_t mask = CONFIG_UDC_DWC3_IN_RECOVER_EP_MASK &
			~CONFIG_UDC_DWC3_HW_IN_EP_MASK;

	while (mask != 0U) {
		const uint8_t idx = (uint8_t)__builtin_ctz(mask);
		struct udc_dwc3_ep_data *ep_data;
		volatile struct udc_dwc3_trb *trb;

		mask &= ~BIT(idx);
		if (idx >= cfg->num_in_eps || idx >= ARRAY_SIZE(udc_dwc3_in_poll_grace)) {
			continue;
		}

		ep_data = &cfg->ep_data_in[idx];
		if (ep_data->trb_buf == NULL || udc_dwc3_ep_is_hw_in(ep_data)) {
			udc_dwc3_in_poll_grace[idx] = 0;
			continue;
		}
		if (ep_data->net_buf[ep_data->tail] == NULL) {
			udc_dwc3_in_poll_grace[idx] = 0;
			continue;
		}

		trb = &ep_data->trb_buf[ep_data->tail];
		if ((trb->ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			udc_dwc3_in_poll_grace[idx] = 0;
			continue;
		}

		/*
		 * Grace ticks of the 100 ms event-thread timeout.  Prior
		 * grace=2 (~200 ms) raced live DEPEVT and cliffed at ~6 ACM
		 * OK; use ~800 ms so only true dropped completions retire.
		 */
		if (udc_dwc3_in_poll_grace[idx] < 8U) {
			udc_dwc3_in_poll_grace[idx]++;
			continue;
		}

		udc_dwc3_in_poll_grace[idx] = 0;
		/* Re-check under lock so event-thread retire cannot double-pop. */
		{
			unsigned int key = irq_lock();

			if (ep_data->net_buf[ep_data->tail] == NULL ||
			    (ep_data->trb_buf[ep_data->tail].ctrl &
			     UDC_DWC3_TRB_CTRL_HWO) != 0U) {
				irq_unlock(key);
				continue;
			}
			DWC3_TRACE("IN-POLL: retire lost-cmpl ep=0x%02x tail=%u\n",
			       ep_data->cfg.addr, ep_data->tail);
			udc_dwc3_on_xfer_done_norm(dev,
				UDC_DWC3_DEPEVT_XFERINPROGRESS(ep_data->epn));
			irq_unlock(key);
		}
	}
}
#endif /* CONFIG_UDC_DWC3_IN_COMPLETION_POLL */

#if defined(CONFIG_UDC_DWC3_OUT_COMPLETION_POLL)
/*
 * Same dropped-DEPEVT defect as the IN poll above, on CPU-managed bulk OUT.
 * Observed under isoc UVC: CDC OUT 0x01 sat at nb=1 hwo=0 rem=1016 (an 8-byte
 * packet already in the TRB) for seconds, so the class never saw the data and
 * every reply arrived one transfer late.
 */
static uint8_t udc_dwc3_out_poll_grace[8];

static void udc_dwc3_out_completion_poll_tick(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;

	for (int idx = 1; idx < cfg->num_out_eps &&
			  idx < (int)ARRAY_SIZE(udc_dwc3_out_poll_grace); idx++) {
		struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_out[idx];

		if (ep_data->trb_buf == NULL ||
		    (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) !=
			    USB_EP_TYPE_BULK ||
		    ep_data->net_buf[ep_data->tail] == NULL ||
		    (ep_data->trb_buf[ep_data->tail].ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U) {
			udc_dwc3_out_poll_grace[idx] = 0;
			continue;
		}

		if (udc_dwc3_out_poll_grace[idx] <
		    (uint8_t)CONFIG_UDC_DWC3_OUT_COMPLETION_POLL_TICKS) {
			udc_dwc3_out_poll_grace[idx]++;
			continue;
		}

		udc_dwc3_out_poll_grace[idx] = 0;
		/* Re-check under lock so event-thread retire cannot double-pop. */
		{
			unsigned int key = irq_lock();

			if (ep_data->net_buf[ep_data->tail] == NULL ||
			    (ep_data->trb_buf[ep_data->tail].ctrl &
			     UDC_DWC3_TRB_CTRL_HWO) != 0U) {
				irq_unlock(key);
				continue;
			}
			DWC3_TRACE("OUT-POLL: retire lost-cmpl ep=0x%02x tail=%u\n",
			       ep_data->cfg.addr, ep_data->tail);
			udc_dwc3_on_xfer_done_norm(dev,
				UDC_DWC3_DEPEVT_XFERINPROGRESS(ep_data->epn));
			irq_unlock(key);
		}
	}
}
#endif /* CONFIG_UDC_DWC3_OUT_COMPLETION_POLL */

#if defined(CONFIG_UDC_DWC3_OUT_STALL_REFRESH)
/*
 * UpdateXfer-only backstop (no EndXfer). Soft-IP drops OUT UpdateXfer under
 * UVC; a periodic nudge is a no-op on a healthy idle OUT and can unwedge a
 * parked ring without the EP0 storms from EndXfer spam.
 */
static void udc_dwc3_out_stall_refresh_tick(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	static int64_t last_nudge_ms;
	const int64_t now = k_uptime_get();

	if ((now - last_nudge_ms) < CONFIG_UDC_DWC3_OUT_STALL_REFRESH_MS) {
		return;
	}
	last_nudge_ms = now;

	for (int i = 1; i < cfg->num_out_eps; i++) {
		struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_out[i];

		if (ep_data->trb_buf == NULL || !ep_data->xfer_active ||
		    (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) !=
			    USB_EP_TYPE_BULK) {
			continue;
		}
		if (ep_data->net_buf[ep_data->tail] == NULL) {
			continue;
		}
		if ((ep_data->trb_buf[ep_data->tail].ctrl & UDC_DWC3_TRB_CTRL_HWO) == 0U) {
			continue;
		}

		udc_dwc3_depcmd_update_xfer(dev, ep_data);
	}
}
#endif /* CONFIG_UDC_DWC3_OUT_STALL_REFRESH */

#if defined(CONFIG_UDC_DWC3_IN_PARK_RECOVER)
/*
 * Soft-IP IN recover: UpdateXfer first. Under IEBM the 0x82 doorbell is
 * accepted but the TRB is never fetched (HWO stays set through STREAMOFF).
 * IN_START_ENDXFER_ESCALATE then EndXfer(ForceRM)+StartXfer on the same
 * slot without zeroing the ring (ordinary DepEndXfer resets head/tail).
 */
#define UDC_DWC3_IN_PARK_COOLDOWN_MS 400
#define UDC_DWC3_IN_PARK_NUDGE_CAP 6
#define UDC_DWC3_IN_PARK_BACKOFF_MS 5000
#define UDC_DWC3_IN_NUDGE_EP_MASK CONFIG_UDC_DWC3_IN_RECOVER_EP_MASK

#if CONFIG_UDC_DWC3_HW_IN_EP_MASK != 0
/*
 * 0x82 HWO+unchanged remain for 100 ms is the normal ACM IN wait under
 * 60 fps Y16: the host is chewing video URBs and has not IN-polled ACM
 * yet. EndXfer+StartXfer of that live ring is what we sampled at every
 * UVC+SRP abort (EP82 back to STARTXFER, uvcvideo -71, 9-byte timeout).
 * Hold recover for the whole STREAMON. SRP-only still recovers.
 */
static bool udc_dwc3_hw_video_live(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	uint32_t mask = CONFIG_UDC_DWC3_HW_IN_EP_MASK;

	if (udc_dwc3_engine_vid_live()) {
		return true;
	}

	while (mask != 0U) {
		const uint8_t idx = (uint8_t)__builtin_ctz(mask);
		const struct udc_dwc3_ep_data *ep;

		mask &= ~BIT(idx);
		if (idx >= cfg->num_in_eps) {
			continue;
		}
		ep = &cfg->ep_data_in[idx];
		if (ep->hw_mgr_base != 0U) {
			if ((sys_read32(ep->hw_mgr_base +
					UDC_DWC3_UVCMGR_CONTROL_STATUS) &
			     BIT(0)) != 0U) {
				return true;
			}
		} else if (udc_dwc3_ep_is_hw_in(ep) && ep->xfer_active) {
			return true;
		}
	}
	return false;
}
#endif

static void udc_dwc3_in_park_retake(const struct device *const dev,
				    struct udc_dwc3_ep_data *const ep_data)
{
	const uint32_t n = CONFIG_UDC_DWC3_TRB_NUM - 1U;
	const uint32_t tail = ep_data->tail;

	if (ep_data->xfer_active && ep_data->xferrscidx != 0U) {
		udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn),
				UDC_DWC3_DEPCMD_DEPENDXFER |
					FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK,
						   ep_data->xferrscidx));
		k_busy_wait(1000);
		ep_data->xfer_active = false;
		ep_data->xferrscidx = 0;
	}

	/*
	 * ForceRM returns the descriptors with BUFSIZ=0. OR-ing HWO on a
	 * zero-length TRB StartXfers nothing (1 Hz probe: remain=0, 17
	 * retakes, ACM still deaf). Rebuild each live slot from net_buf.
	 */
	for (uint32_t i = 0U; i < n; i++) {
		struct net_buf *const buf = ep_data->net_buf[i];
		volatile struct udc_dwc3_trb *const trb = &ep_data->trb_buf[i];

		if (buf == NULL) {
			continue;
		}
		trb->addr_lo = LO32((uintptr_t)buf->data);
		trb->addr_hi = HI32((uintptr_t)buf->data);
		trb->status = USB_EP_DIR_IS_IN(ep_data->cfg.addr) ? buf->len : buf->size;
		trb->ctrl = UDC_DWC3_TRB_CTRL_HWO | UDC_DWC3_TRB_CTRL_CSP |
			    UDC_DWC3_TRB_CTRL_TRBCTL_NORMAL | UDC_DWC3_TRB_CTRL_IOC;
	}

	udc_dwc3_depcmd_start_xfer_trb(dev, ep_data, &ep_data->trb_buf[tail]);
#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	udc_dwc3_nv_retake++;
#endif
}

struct udc_dwc3_in_park_state {
	int64_t since;
	int64_t cooldown_until;
	uint32_t tail;
	uint32_t remain;
	uint8_t nudges;
};

/* Indexed by IN endpoint number; the DWC3 has at most 16 per direction. */
static struct udc_dwc3_in_park_state udc_dwc3_park[16];
static uint8_t udc_dwc3_park0_snap;
static int64_t udc_dwc3_park0_t0;

static bool udc_dwc3_depcmd_is_idle(const struct device *const dev,
				    const uint8_t epn)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uint32_t reg = sys_read32(base + UDC_DWC3_DEPCMD(epn));

	return (reg & UDC_DWC3_DEPCMD_CMDACT) == 0U;
}

static void udc_dwc3_in_recover_one(const struct device *const dev,
				    const uint8_t idx)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_ep_data *ep_data;
	struct udc_dwc3_in_park_state *park;
	volatile struct udc_dwc3_trb *trb;
	struct net_buf *buf;
	uint32_t remain;
	int64_t now;
	uint32_t tail;
	const bool allow_nudge = (UDC_DWC3_IN_NUDGE_EP_MASK & BIT(idx)) != 0U;

	if (idx >= cfg->num_in_eps || idx >= ARRAY_SIZE(udc_dwc3_park)) {
		return;
	}

	ep_data = &cfg->ep_data_in[idx];
	if (ep_data->trb_buf == NULL || udc_dwc3_ep_is_hw_in(ep_data)) {
		return;
	}

	park = &udc_dwc3_park[idx];
	now = k_uptime_get();
	if (now < park->cooldown_until) {
		return;
	}

	tail = ep_data->tail;
	buf = ep_data->net_buf[tail];
	if (buf == NULL) {
		park->since = 0;
		park->nudges = 0;
		return;
	}

	trb = &ep_data->trb_buf[tail];
	/* Do not software-retire HWO=0 — wait for real DEPEVT only. */
	if ((trb->ctrl & UDC_DWC3_TRB_CTRL_HWO) == 0U) {
		park->since = 0;
		park->nudges = 0;
		return;
	}

	if (!allow_nudge) {
		park->since = 0;
		park->nudges = 0;
		return;
	}

	remain = FIELD_GET(UDC_DWC3_TRB_STATUS_BUFSIZ_MASK, trb->status);
	if (park->since == 0 || park->tail != tail || park->remain != remain) {
		park->since = now;
		park->tail = tail;
		park->remain = remain;
		park->nudges = 0;
		return;
	}

	if ((now - park->since) < CONFIG_UDC_DWC3_IN_PARK_RECOVER_MS) {
		return;
	}

	if (ep_data->cfg.addr == 0x82) {
		if (udc_dwc3_park0_snap == 0U) {
			udc_dwc3_park_snapshot(dev, "A");
			udc_dwc3_park0_snap = 1U;
			udc_dwc3_park0_t0 = now;
		} else if (udc_dwc3_park0_snap == 1U &&
			   (now - udc_dwc3_park0_t0) >= 100) {
			udc_dwc3_park_snapshot(dev, "B");
			udc_dwc3_park0_snap = 2U;
		}
	}

#if defined(CONFIG_UDC_DWC3_IN_START_ENDXFER_ESCALATE)
	/*
	 * Enqueue already double-UpdateXfer'd. IEBM 1 Hz probe: 0x82 stays
	 * HWO through STREAMOFF, so another nudge cannot unstick it.
	 */
	if (park->nudges >= 1U || ep_data->cfg.addr == 0x82) {
		/*
		 * 0x82 under Y16: UpdateXfer never fetches. Immediate
		 * EndXfer+StartXfer every 400 ms (3682 times in 8 min)
		 * starved video DEPCMD and froze Y16 at the ACM-death
		 * tick. Three retakes, then 30 s quiet.
		 */
		if (ep_data->cfg.addr == 0x82 && park->nudges >= 3U) {
			DWC3_TRACE("IN-RECOVER: quiet ep=0x82 remain=%u\n", remain);
			park->nudges = 0;
			park->since = now;
			/* 30 s left the host 9-byte read dead. 2 s is enough
			 * for video to run after three failed retakes. */
			park->cooldown_until = now + 2000;
			return;
		}
#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
		if (udc_dwc3_nv_retake < 8U)
#endif
		{
			DWC3_TRACE("IN-RECOVER: retake ep=0x%02x tail=%u remain=%u n=%u\n",
			       ep_data->cfg.addr, tail, remain, park->nudges);
		}
		udc_dwc3_in_park_retake(dev, ep_data);
		park->nudges++;
		park->since = now;
		park->cooldown_until = now + UDC_DWC3_IN_PARK_BACKOFF_MS;
		return;
	}
#endif

	if (park->nudges >= UDC_DWC3_IN_PARK_NUDGE_CAP) {
		DWC3_TRACE("IN-RECOVER: backoff ep=0x%02x remain=%u nudges=%u\n",
		       ep_data->cfg.addr, remain, park->nudges);
		park->nudges = 0;
		park->since = now;
		park->cooldown_until = now + UDC_DWC3_IN_PARK_BACKOFF_MS;
		return;
	}

	if (!udc_dwc3_depcmd_is_idle(dev, ep_data->epn)) {
		const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

		DWC3_TRACE("IN-RECOVER: busy ep=0x%02x cmd=0x%08x — NoResp nudge\n",
		       ep_data->cfg.addr,
		       sys_read32(base + UDC_DWC3_DEPCMD(ep_data->epn)));
	}

	DWC3_TRACE("IN-RECOVER: park ep=0x%02x nudge remain=%u n=%u\n",
	       ep_data->cfg.addr, remain, park->nudges);
	udc_dwc3_depcmd_update_xfer(dev, ep_data);
	park->nudges++;
	park->since = now;
	park->cooldown_until = now + UDC_DWC3_IN_PARK_COOLDOWN_MS;
}

static void udc_dwc3_in_recover_tick(const struct device *const dev)
{
	uint32_t mask = CONFIG_UDC_DWC3_IN_RECOVER_EP_MASK;
#if CONFIG_UDC_DWC3_HW_IN_EP_MASK != 0
	static bool held;

	if (udc_dwc3_hw_video_live(dev)) {
		if (!held) {
			DWC3_TRACE("IN-RECOVER: hold (video live)\n");
			held = true;
		}
		return;
	}
	if (held) {
		DWC3_TRACE("IN-RECOVER: release\n");
		held = false;
	}
#endif

	while (mask != 0U) {
		const uint8_t idx = (uint8_t)__builtin_ctz(mask);

		mask &= ~BIT(idx);
		udc_dwc3_in_recover_one(dev, idx);
	}
}

#endif /* CONFIG_UDC_DWC3_IN_PARK_RECOVER */

#if defined(CONFIG_UDC_DWC3_CDC_TRACE)
/*
 * CDC endpoint stall trace on the console.
 *
 * With the shell on UART this is the only view of CDC state once the ACM data
 * pipe goes silent under Soft-IP isoc. Read the printed nb/hwo pair as:
 *   nb=0        nothing queued — the stall is upstream of this driver
 *   nb=1 hwo=1  TRB handed to hardware and never completed (lost doorbell)
 *   nb=1 hwo=0  completion arrived but the ring was not retired
 */
#define UDC_DWC3_CDC_TRACE_STALL_MS 2000
#define UDC_DWC3_CDC_TRACE_PERIOD_MS 5000

struct udc_dwc3_cdc_trace {
	int64_t since;
	int64_t last_print;
	uint32_t sig;
};

static void udc_dwc3_cdc_trace_ep(const struct device *const dev,
				  struct udc_dwc3_ep_data *const ep_data,
				  struct udc_dwc3_cdc_trace *const tr,
				  const int64_t now)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uint32_t tail = ep_data->tail;
	volatile struct udc_dwc3_trb *const trb = &ep_data->trb_buf[tail];
	const uint32_t ctrl = trb->ctrl;
	const uint32_t status = trb->status;
	const bool armed = ep_data->net_buf[tail] != NULL;
	const bool hwo = (ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U;
	const uint32_t sig = (tail << 24) | (ep_data->head << 16) |
			     ((uint32_t)armed << 9) | ((uint32_t)hwo << 8) |
			     (status & 0xFFU);

	if (tr->sig != sig || tr->since == 0) {
		tr->sig = sig;
		tr->since = now;
		return;
	}

	if ((now - tr->since) < UDC_DWC3_CDC_TRACE_STALL_MS ||
	    (now - tr->last_print) < UDC_DWC3_CDC_TRACE_PERIOD_MS) {
		return;
	}

	tr->last_print = now;
	DWC3_TRACE("CDC-TRACE ep=0x%02x act=%u hd=%u tl=%u nb=%u hwo=%u rem=%u "
	       "sts=0x%08x depcmd=0x%08x dsts=0x%08x quiet_ms=%lld\n",
	       ep_data->cfg.addr, ep_data->xfer_active, ep_data->head, tail,
	       armed, hwo,
	       (uint32_t)FIELD_GET(UDC_DWC3_TRB_STATUS_BUFSIZ_MASK, status),
	       status, sys_read32(base + UDC_DWC3_DEPCMD(ep_data->epn)),
	       sys_read32(base + UDC_DWC3_DSTS), now - tr->since);
}

static void udc_dwc3_cdc_trace_tick(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	static struct udc_dwc3_cdc_trace trace_in[8];
	static struct udc_dwc3_cdc_trace trace_out[8];
	const int64_t now = k_uptime_get();

	for (int i = 1; i < cfg->num_in_eps && i < (int)ARRAY_SIZE(trace_in); i++) {
		struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_in[i];

		if (ep_data->trb_buf == NULL || !ep_data->cfg.stat.enabled ||
		    udc_dwc3_ep_is_hw_in(ep_data)) {
			continue;
		}

		udc_dwc3_cdc_trace_ep(dev, ep_data, &trace_in[i], now);
	}

	for (int i = 1; i < cfg->num_out_eps && i < (int)ARRAY_SIZE(trace_out); i++) {
		struct udc_dwc3_ep_data *const ep_data = &cfg->ep_data_out[i];

		if (ep_data->trb_buf == NULL || !ep_data->cfg.stat.enabled) {
			continue;
		}

		udc_dwc3_cdc_trace_ep(dev, ep_data, &trace_out[i], now);
	}
}
#endif /* CONFIG_UDC_DWC3_CDC_TRACE */

#define NORMAL_EP(n, fn) fn(n + 2)

static void udc_dwc3_handle_event(const struct device *const dev, const uint32_t evt_raw)
{
	const uint32_t evt = evt_raw & UDC_DWC3_EVT_MASK;
	static uint32_t ev85;

	if ((evt_raw & 1U) == 0U) { /* DEPEVT: tally per physical epn */
		const uint8_t epn = (uint8_t)((evt_raw >> 1) & 0x1fU);
		const uint8_t addr = (uint8_t)((epn >> 1) | ((epn & 1U) ? 0x80U : 0U));

		udc_dwc3_nv_evt[epn & 0x7U]++;
		/*
		 * EVT_OWN=0: CPU still owns the event ring. Do not swallow
		 * ACM DEPEVT — BulkRing is doorbell-only until it actually
		 * completes (cmpl stays 0 if we hide the event from Zephyr).
		 */
		ARG_UNUSED(addr);
	} else {
		udc_dwc3_nv_evt[0]++; /* DEVT bucket */
	}

	/* Physical epn 11 = 0x85 IN. Print the first few DEPEVTs. */
	if (((evt_raw >> 1) & 0x1f) == 11U && ev85 < 0U) { /* off: evt thread printk (~6 ms) overflows the ring */
		DWC3_TRACE("dwc3: evt 0x85 raw=0x%08x\n", evt_raw);
		ev85++;
	}

	switch (evt) {
	case UDC_DWC3_DEPEVT_XFERCOMPLETE(0):
		LOG_DBG("DEPEVT_XFERCOMPLETE(0)");
		udc_dwc3_on_ctrl_out(dev);
		break;
	case UDC_DWC3_DEPEVT_XFERCOMPLETE(1):
		LOG_DBG("DEPEVT_XFERCOMPLETE(1)");
		udc_dwc3_on_ctrl_in(dev);
		break;
	case LISTIFY(30, NORMAL_EP, (: case), UDC_DWC3_DEPEVT_XFERCOMPLETE):
	case LISTIFY(30, NORMAL_EP, (: case), UDC_DWC3_DEPEVT_XFERINPROGRESS):
		LOG_DBG("DEPEVT_XFERINPROGRESS");
		udc_dwc3_on_xfer_done_norm(dev, evt);
		break;
	case UDC_DWC3_DEPEVT_EPCMDCMPLT(0):
	case UDC_DWC3_DEPEVT_EPCMDCMPLT(1):
	case LISTIFY(30, NORMAL_EP, (: case), UDC_DWC3_DEPEVT_EPCMDCMPLT):
		/*
		 * CMDACT=1 (mailbox + video UpdateXfer) posts one of these per
		 * command. Completion is the CMDACT poll; do not LOG_ERR —
		 * a printk here refills the event ring and kills ACM under Y16.
		 */
		break;
	case UDC_DWC3_DEPEVT_XFERNOTREADY(0):
	case UDC_DWC3_DEPEVT_XFERNOTREADY(1):
		udc_dwc3_on_xfer_not_ready(dev, evt);
		break;
	case LISTIFY(30, NORMAL_EP, (: case), UDC_DWC3_DEPEVT_XFERNOTREADY):
		/* Rate probe: count XferNotReady on the RTL-owned video IN. Both
		 * handlers below ignore that endpoint, so this is the only
		 * CPU-side effect of enabling the bit. */
		if ((FIELD_GET(UDC_DWC3_DEPEVT_EPN_MASK, evt_raw) & 1U) != 0U &&
		    (CONFIG_UDC_DWC3_HW_IN_EP_MASK &
		     BIT(FIELD_GET(UDC_DWC3_DEPEVT_EPN_MASK, evt_raw) >> 1)) != 0U) {
			udc_dwc3_vid_nrdy_n++;
		}
		/* Linux isoc: StartXfer from XferNotReady EventParam UF. */
		udc_dwc3_on_isoc_xfer_not_ready(dev, evt_raw);
#if defined(CONFIG_UDC_DWC3_OUT_NOTREADY_RETAKE)
		udc_dwc3_on_xfer_not_ready_norm(dev, evt);
#endif
		udc_dwc3_on_bulk_in_not_ready(dev, evt_raw);
		break;
	case UDC_DWC3_DEVT_DISCONNEVT:
		LOG_DBG("DEVT_DISCONNEVT");
		udc_dwc3_hw_owned_revoke_all(dev, "disconnect");
		udc_dwc3_engine_disable();
		break;
	case UDC_DWC3_DEVT_USBRST:
		LOG_DBG("DEVT_USBRST");
		udc_dwc3_on_usb_reset(dev);
		break;
	case UDC_DWC3_DEVT_CONNECTDONE:
		LOG_DBG("DEVT_CONNECTDONE");
		udc_dwc3_on_connect_done(dev);
		break;
	case LISTIFY(30, _NORMAL_EP, (: case), UDC_DWC3_DEPEVT_XFERNOTREADY):
		udc_dwc3_on_xfer_not_ready_nonctrl(dev, evt);
		break;
	case UDC_DWC3_DEVT_ULSTCHNG:
		udc_dwc3_ulst_n++;
		LOG_DBG("DEVT_ULSTCHNG");
		udc_dwc3_on_link_state_event(dev);
		break;
	case UDC_DWC3_DEVT_WKUPEVT:
		LOG_DBG("DEVT_WKUPEVT");
		break;
	case UDC_DWC3_DEVT_SUSPEND:
		LOG_DBG("DEVT_SUSPEND");
		break;
	case UDC_DWC3_DEVT_SOF:
		LOG_DBG("DEVT_SOF");
		break;
	case UDC_DWC3_DEVT_CMDCMPLT:
		LOG_DBG("DEVT_CMDCMPLT");
		break;
	case UDC_DWC3_DEVT_VNDRDEVTSTRCVED:
		LOG_DBG("DEVT_VNDRDEVTSTRCVED");
		break;
	case UDC_DWC3_DEVT_ERRTICERR:
		/*
		 * Erratic error / event overflow: both used to be
		 * CODE_UNREACHABLE, i.e. undefined behaviour in a release build.
		 * The event ring stays consistent (GEVNTCOUNT is acknowledged per
		 * entry), so count, log and keep draining: recovery must not
		 * depend on the next event, and a wedge here takes ACM and video
		 * down together.
		 */
		udc_dwc3_evt_errors.erratic++;
		printk("dwc3: DEVT_ERRTICERR (n=%u)\n", udc_dwc3_evt_errors.erratic);
		break;
	case UDC_DWC3_DEVT_EVNTOVERFLOW:
		udc_dwc3_evt_errors.overflow++;
		/*
		 * Count only. A line here is ~6 ms at 115200 and refills the
		 * ring, so the cooperative thread never leaves this drain.
		 * The caller stops the drain and blocks; the 2 ms backstop
		 * returns if events are still queued.
		 */
		udc_dwc3_evt_errors.leave = true;
		break;
	default:
		udc_dwc3_evt_errors.unknown++;
		if ((udc_dwc3_evt_errors.unknown & (udc_dwc3_evt_errors.unknown - 1U)) == 0U) {
			printk("dwc3: unhandled event 0x%x (n=%u)\n",
			       evt, udc_dwc3_evt_errors.unknown);
		}
	}
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
/* A ring UpdateXfer on 0x82/0x84 does not arm quiet. Video doorbells in
 * that window drop the IN: the command returns OK, HWO stays set, and the
 * host read times out. Hold the manager doorbell from the post until the
 * buffer completes. EndXfer+StartXfer does not revive that TRB. Quiet
 * stays 0.
 *
 * These functions stay in XIP. udc_dwc3.c text is copied into the 64 KiB
 * SRAM; putting this path there filled RAM and the image never reached
 * the console. noinline so the bodies are not copied back into the
 * SRAM-resident event thread. */
#define UDC_DWC3_IN_RESTART_MS 250U
#define UDC_DWC3_VID_RESTART_MS 100U
#define UDC_DWC3_XIP __attribute__((noinline, section(".text")))

/* idx 0 = 0x84, idx 1 = 0x82. owned: this IN is holding the video
 * doorbell. acked: haltAck was seen, so the last release must clear it.
 * The mailbox build stubs udc_dwc3_uvcmgr_pause_doorbell(), so this
 * writes HALT_DOORBELL itself. Quiet stays 0. */
static uint8_t udc_dwc3_in_vid_owned;
static uint8_t udc_dwc3_in_vid_acked;
static uint32_t udc_dwc3_in_vid_since[3];
static uint32_t udc_dwc3_in_vid_mask;

/* idx 2: CPU mailbox DepCmd (EP0, 0x01 re-arm, ring sync). */
#define UDC_DWC3_IN_HOLD_CPU     0x00U
#define UDC_DWC3_IN_HOLD_CPU_IDX 2

#define UDC_DWC3_IN_HOLD_EN   BIT(0)
#define UDC_DWC3_IN_HOLD_HALT BIT(15)
#define UDC_DWC3_IN_HOLD_ACK  BIT(16)
/* control_status bit 17 is UDC_DWC3_SOFTIP_CTRL_ARM_HOLD. */

/* uvcmanager control/status bits 5:2: TRBRamSink FSM state. haltReq only
 * gates IDLE->READ and WAIT_US, so after HALT the FSM can still finish a
 * sequence and ring one more doorbell. */
#define UDC_DWC3_IN_HOLD_FSM_MASK GENMASK(5, 2)
#define UDC_DWC3_IN_HOLD_FSM_IDLE 1U
#define UDC_DWC3_IN_HOLD_FSM_WAIT 2U
#define UDC_DWC3_IN_HOLD_SETTLE_US 10U
/*
 * rs9: the first CPU hold under video timed out at 500 us with the FSM
 * in WRITE_TRB_SZ (6): haltReq does not gate that state, it is waiting
 * for the next frame data (vertical blanking is ms long). The command
 * then went out unparked and the next doorbell wedged TX. Wait out the
 * blanking: the FSM finishes the sequence, rings once, and parks in IDLE.
 * rs10: 4 ms was still short (4 of the first 8 holds timed out in state
 * 6). One 60 fps frame period plus margin: a park is then certain unless
 * the stream itself is dead.
 */
#define UDC_DWC3_IN_HOLD_WAIT_US 20000U

uint32_t udc_dwc3_in_vid_settle_to;
uint32_t udc_dwc3_in_vid_settle_max;
uint32_t udc_dwc3_in_vid_settle_sts;

/*
 * Spin until the manager reports HALT_ACK and the mailbox command counter
 * has been still for quiet cycles. Returns 0 parked, -1 after cap cycles.
 * *sts_out gets the last control/status word.
 *
 * eng03 (UsbEngine version 0x0009): HALT only defers the video UpdateXfer;
 * the sink keeps committing TRBs into the ring while halted, so the FSM
 * no longer parks in IDLE/WAIT_US. HALT_ACK = halted with no UpdateXfer
 * posted or in flight, and is the only valid park indication. On the
 * eng02nr bit HALT_ACK mirrors HALT (always set once written), so this
 * firmware must not run on that bit.
 */
UDC_DWC3_XIP static int udc_dwc3_in_vid_wait_parked(uint32_t quiet, uint32_t cap,
						    uint32_t *sts_out)
{
	const mm_reg_t reg = UDC_DWC3_IN_HOLD_BASE + UDC_DWC3_IN_HOLD_STS;
	const mm_reg_t cnt = UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_CMD_COUNT;
	const uint32_t t0 = k_cycle_get_32();
	uint32_t last_cmd = sys_read32(cnt);
	uint32_t t_cmd = t0;
	uint32_t sts;
	int rc;

	for (;;) {
		const uint32_t cmd = sys_read32(cnt);
		const uint32_t now = k_cycle_get_32();

		if (cmd != last_cmd) {
			last_cmd = cmd;
			t_cmd = now;
		}
		sts = sys_read32(reg);
		if ((sts & UDC_DWC3_IN_HOLD_ACK) != 0U &&
		    (now - t_cmd) >= quiet) {
			rc = 0;
			break;
		}
		if ((now - t0) >= cap) {
			rc = -1;
			break;
		}
	}
	if (sts_out != NULL) {
		*sts_out = sts;
	}
	return rc;
}

/*
 * Diagnostic: for the first few 5 s health prints with the manager
 * enabled, watch the mailbox counter and FSM for 40 ms (event thread,
 * blocking). Reports the longest gap between video doorbells, the FSM
 * state during that gap, and how many samples sat in WRITE_TRB_SZ (6)
 * vs WAIT_US (2). Tells whether a multi-ms state-6 dwell is normal
 * blanking or a dead stream.
 */
/* rs11/rs12 measured: ~9800 doorbells/s, max gap 545 us, FSM 6 ~98 %.
 * 0 = off (each run blocks the event thread for 40 ms). */
#define UDC_DWC3_VID_GAP_RUNS 0U
#define UDC_DWC3_VID_GAP_MS   40U
static uint8_t udc_dwc3_vid_gap_runs;

UDC_DWC3_XIP static void udc_dwc3_vid_gap_probe(void)
{
	const mm_reg_t reg = UDC_DWC3_IN_HOLD_BASE + UDC_DWC3_IN_HOLD_STS;
	const mm_reg_t cnt = UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_CMD_COUNT;
	const uint32_t hz = sys_clock_hw_cycles_per_sec();
	const uint32_t win = (uint32_t)((uint64_t)hz * UDC_DWC3_VID_GAP_MS / 1000U);
	uint32_t t0, last_cmd, t_cmd, gap_max = 0U, gap_fsm = 0U;
	uint32_t n = 0U, s6 = 0U, s2 = 0U, s1 = 0U, cmds;
	uint32_t fsm_cur = 0U;

	if ((uint32_t)udc_dwc3_vid_gap_runs + 1U > UDC_DWC3_VID_GAP_RUNS ||
	    (sys_read32(reg) & UDC_DWC3_IN_HOLD_EN) == 0U) {
		return;
	}
	udc_dwc3_vid_gap_runs++;

	t0 = k_cycle_get_32();
	last_cmd = sys_read32(cnt);
	cmds = last_cmd;
	t_cmd = t0;
	for (;;) {
		const uint32_t cmd = sys_read32(cnt);
		const uint32_t now = k_cycle_get_32();
		const uint32_t fsm = FIELD_GET(UDC_DWC3_IN_HOLD_FSM_MASK, sys_read32(reg));

		n++;
		if (fsm == 6U) {
			s6++;
		} else if (fsm == UDC_DWC3_IN_HOLD_FSM_WAIT) {
			s2++;
		} else if (fsm == UDC_DWC3_IN_HOLD_FSM_IDLE) {
			s1++;
		}
		if (cmd != last_cmd) {
			if ((now - t_cmd) > gap_max) {
				gap_max = now - t_cmd;
				gap_fsm = fsm_cur;
			}
			last_cmd = cmd;
			t_cmd = now;
		}
		fsm_cur = fsm;
		if ((now - t0) >= win) {
			if ((now - t_cmd) > gap_max) {
				gap_max = now - t_cmd;
				gap_fsm = fsm_cur;
			}
			break;
		}
	}
	DWC3_TRACE("VIDGAP run=%u cmds=%u max=%uus fsm=%u n=%u s6=%u s2=%u s1=%u\n",
	       udc_dwc3_vid_gap_runs, last_cmd - cmds,
	       (uint32_t)((uint64_t)gap_max * 1000000U / hz), gap_fsm,
	       n, s6, s2, s1);
}

/*
 * eng02rs7 wedge (video + 0x82 + EP0 IN dead, link U0, OUT fine): the
 * 0x82 UpdateXfer landed while the hold was "acked" but the manager was
 * mid-sequence, so a video doorbell went to the core back-to-back with
 * it. haltAck is wired to haltReq in RTL, so it says nothing about the
 * FSM. Wait for the FSM to park (IDLE or WAIT_US) and for the mailbox
 * command counter to sit still for SETTLE_US before the ring posts.
 */
/* Runtime knob (devmem): park cap in us. */
uint32_t udc_dwc3_in_hold_cap_us = UDC_DWC3_IN_HOLD_WAIT_US;
/* rs16c: parked-time accounting. Every HALT park (ring post, port open)
 * costs about one frame regardless of length; park_n vs the doorbell
 * deficit says whether count or duration is what drops frames. */
uint32_t udc_dwc3_in_vid_park_n;
uint32_t udc_dwc3_in_vid_park_sum_us;
uint32_t udc_dwc3_in_vid_park_max_us;
uint32_t udc_dwc3_in_vid_acq_n[3];
/* rs17c: parked time (FSM IDLE -> HALT clear) of ring (0x82/0x84) parks only. */
uint32_t udc_dwc3_in_vid_rpark_sum_us;
uint32_t udc_dwc3_in_vid_rpark_max_us;
/* rs17e: ring park length histogram: <100 <150 <200 <300 <500 >=500 us. */
uint16_t udc_dwc3_in_vid_rpark_h[6]; /* rs18: bins <300 <500 <700 <1000 <2000 >=2000 us */
static uint32_t udc_dwc3_in_vid_park_t0;

/* rs18: the rs17 frame-align probe (udc_dwc3_in_vid_align) was removed;
 * blanking is ~0.5 ms (VIDGAP max 545 us), nothing to align into. */

/* rs15: the rs11 first-hold probe (1 ms pre-sample) was removed for RAM. */
UDC_DWC3_XIP static int udc_dwc3_in_vid_pause(void)
{
	const mm_reg_t reg = UDC_DWC3_IN_HOLD_BASE + UDC_DWC3_IN_HOLD_STS;
	const uint32_t hz = sys_clock_hw_cycles_per_sec();
	uint32_t sts = sys_read32(reg);
	uint32_t t0, dt;

	if ((sts & UDC_DWC3_IN_HOLD_EN) == 0U) {
		return 0;
	}
	sys_write32(sts | UDC_DWC3_IN_HOLD_HALT, reg);

	t0 = k_cycle_get_32();
	if (udc_dwc3_in_vid_wait_parked(
		    (uint32_t)((uint64_t)hz * UDC_DWC3_IN_HOLD_SETTLE_US / 1000000U),
		    (uint32_t)((uint64_t)hz * udc_dwc3_in_hold_cap_us / 1000000U),
		    &sts) != 0) {
		udc_dwc3_in_vid_settle_to++;
		udc_dwc3_in_vid_settle_sts = sts;
	}
	dt = k_cycle_get_32() - t0;
	if (dt > udc_dwc3_in_vid_settle_max) {
		udc_dwc3_in_vid_settle_max = dt;
	}
	udc_dwc3_in_vid_mask = 1U;
	/* rs17c: park time counts from the FSM park, not the HALT write
	 * (settle_max showed the FSM runs the frame out first, up to 15 ms). */
	udc_dwc3_in_vid_park_t0 = k_cycle_get_32();
	udc_dwc3_in_vid_park_n++;
	return 1;
}

UDC_DWC3_XIP static void udc_dwc3_in_vid_unpause(bool ring)
{
	const mm_reg_t reg = UDC_DWC3_IN_HOLD_BASE + UDC_DWC3_IN_HOLD_STS;

	if (udc_dwc3_in_vid_mask != 0U) {
		const uint32_t sts = sys_read32(reg);
		const uint32_t us = (uint32_t)((uint64_t)(k_cycle_get_32() -
						       udc_dwc3_in_vid_park_t0) *
					       1000000U / sys_clock_hw_cycles_per_sec());

		sys_write32(sts & ~UDC_DWC3_IN_HOLD_HALT, reg);
		udc_dwc3_in_vid_park_sum_us += us;
		if (us > udc_dwc3_in_vid_park_max_us) {
			udc_dwc3_in_vid_park_max_us = us;
		}
		if (ring) {
			static const uint16_t lim[5] = {300U, 500U, 700U, 1000U, 2000U};
			int b = 0;

			while (b < 5 && us >= lim[b]) {
				b++;
			}
			udc_dwc3_in_vid_rpark_h[b]++;
			udc_dwc3_in_vid_rpark_sum_us += us;
			if (us > udc_dwc3_in_vid_rpark_max_us) {
				udc_dwc3_in_vid_rpark_max_us = us;
			}
		}
	}
	udc_dwc3_in_vid_mask = 0U;
}

static int udc_dwc3_in_vid_idx(uint8_t addr)
{
	if (addr == 0x84U) {
		return 0;
	}
	if (addr == 0x82U) {
		return 1;
	}
	if (addr == UDC_DWC3_IN_HOLD_CPU) {
		return UDC_DWC3_IN_HOLD_CPU_IDX;
	}
	return -1;
}

UDC_DWC3_XIP static void udc_dwc3_in_vid_acq(uint8_t addr)
{
	const int idx = udc_dwc3_in_vid_idx(addr);
	unsigned int key;
	int rc;

	if (idx < 0) {
		return;
	}
	key = irq_lock();
	if ((udc_dwc3_in_vid_owned & BIT(idx)) != 0U) {
		irq_unlock(key);
		return;
	}
	/* Claim first; the park wait can now be ms long (blanking), so it
	 * runs with IRQs on. A second owner pausing in parallel only
	 * rewrites HALT. */
	udc_dwc3_in_vid_owned |= (uint8_t)BIT(idx);
	udc_dwc3_in_vid_since[idx] = k_uptime_get_32();
	udc_dwc3_in_vid_acq_n[idx]++;
	irq_unlock(key);

	rc = udc_dwc3_in_vid_pause();

	key = irq_lock();
	if (rc == 1 && (udc_dwc3_in_vid_owned & BIT(idx)) != 0U) {
		udc_dwc3_in_vid_acked |= (uint8_t)BIT(idx);
	} else if (rc == 1 && udc_dwc3_in_vid_owned == 0U) {
		/* Released underneath us: do not leave HALT set. */
		udc_dwc3_in_vid_unpause(false);
	}
	irq_unlock(key);
}

UDC_DWC3_XIP static void udc_dwc3_in_vid_rel(uint8_t addr)
{
	const int idx = udc_dwc3_in_vid_idx(addr);
	unsigned int key;
	bool clear;

	if (idx < 0) {
		return;
	}
	key = irq_lock();
	if ((udc_dwc3_in_vid_owned & BIT(idx)) == 0U) {
		irq_unlock(key);
		return;
	}
	udc_dwc3_in_vid_owned &= (uint8_t)~BIT(idx);
	clear = (udc_dwc3_in_vid_owned == 0U) &&
		(udc_dwc3_in_vid_acked != 0U);
	if (udc_dwc3_in_vid_owned == 0U) {
		udc_dwc3_in_vid_acked = 0U;
	}
	if (clear) {
		udc_dwc3_in_vid_unpause(idx != UDC_DWC3_IN_HOLD_CPU_IDX);
	}
	irq_unlock(key);
}

/*
 * Port-open hold. rs13/rs14 traces (identical doorbell deltas in both):
 * the video doorbells stop in the ~0.3 ms after the status stage of the
 * open's SET_CONTROL_LINE_STATE(DTR|RTS) completes, before the next
 * SETUP (21 22 01). That is where the Linux cdc-acm open submits its 16
 * bulk IN read URBs on 0x82, i.e. the host restarts polling a second SS
 * bulk IN pipe while 0x85 is bursting. No CPU DepCmd but EP0 is in
 * flight, hold en=0, SS park mode off (rs14) — none of that mattered.
 * Keep the uvcmanager halted from the first 21 22 / 21 20 SETUP until
 * UDC_DWC3_OPEN_HOLD_MS after the last one, so the host's restart poll
 * and the remaining EP0 traffic meet an idle 0x85. Released from the
 * 2 ms event-thread tick. Cost ~20 ms of video per port open.
 */
#define UDC_DWC3_OPEN_HOLD_MS 10U
/* 0: DTR rise does not halt video. Same reason as ring_park_mode. */
uint32_t udc_dwc3_open_hold_en = 0U;
uint32_t udc_dwc3_open_hold_n;
uint32_t udc_dwc3_open_hold_max_ms;
uint32_t udc_dwc3_open_hold_sum_ms;
static uint32_t udc_dwc3_open_hold_t0;
static uint32_t udc_dwc3_open_hold_start;
static bool udc_dwc3_open_hold_on;
static bool udc_dwc3_open_hold_dtr_prev;

UDC_DWC3_XIP static void udc_dwc3_open_hold_dtr(uint8_t dtr)
{
	const bool rise = (dtr != 0U) && !udc_dwc3_open_hold_dtr_prev;

	if (udc_dwc3_open_hold_en == 0U) {
		udc_dwc3_open_hold_dtr_prev = (dtr != 0U);
		return;
	}

	udc_dwc3_open_hold_dtr_prev = (dtr != 0U);
	if (!rise) {
		return;
	}
	if (!udc_dwc3_open_hold_on) {
		udc_dwc3_open_hold_on = true;
		udc_dwc3_open_hold_start = k_uptime_get_32();
		udc_dwc3_open_hold_n++;
		udc_dwc3_in_vid_acq(UDC_DWC3_IN_HOLD_CPU);
	}
	/* rs17b: stamp AFTER the park is in place. rs17 stamped before a
	 * 24 ms align wait, the timer had expired by the time HALT landed,
	 * and the tick released the park as the status stage was armed:
	 * the URB submission ran unprotected and the 10th open wedged. */
	udc_dwc3_open_hold_t0 = k_uptime_get_32();
}

UDC_DWC3_XIP static void udc_dwc3_open_hold_tick(void)
{
	uint32_t now, held;

	if (!udc_dwc3_open_hold_on) {
		return;
	}
	now = k_uptime_get_32();
	if ((now - udc_dwc3_open_hold_t0) < UDC_DWC3_OPEN_HOLD_MS) {
		return;
	}
	udc_dwc3_open_hold_on = false;
	udc_dwc3_in_vid_rel(UDC_DWC3_IN_HOLD_CPU);
	held = now - udc_dwc3_open_hold_start;
	udc_dwc3_open_hold_sum_ms += held;
	if (held > udc_dwc3_open_hold_max_ms) {
		udc_dwc3_open_hold_max_ms = held;
	}
}

/*
 * CPU mailbox DepCmd hold. Pause before the post (FSM parked + mailbox
 * counter still), keep the park UDC_DWC3_CPU_HOLD_US past DONE so the
 * core's TRB fetch for that command does not meet a video UpdateXfer,
 * then release. Depth-counted: EP0 and a 0x01 re-arm can overlap.
 * udc_dwc3_cpu_hold_us is a plain global: `devmem <addr> 32 <us>`.
 */
uint32_t udc_dwc3_cpu_hold_us = 200U;
uint32_t udc_dwc3_cpu_hold_n;
uint32_t udc_dwc3_cpu_hold_max;
uint32_t udc_dwc3_cpu_hold_to;
static uint32_t udc_dwc3_cpu_hold_t0;
static uint8_t udc_dwc3_cpu_hold_depth;

UDC_DWC3_XIP static void udc_dwc3_cpu_vid_acq(void)
{
	const unsigned int key = irq_lock();

	if (udc_dwc3_cpu_hold_depth++ == 0U) {
		udc_dwc3_cpu_hold_t0 = k_cycle_get_32();
		udc_dwc3_in_vid_acq(UDC_DWC3_IN_HOLD_CPU);
	}
	irq_unlock(key);
}

UDC_DWC3_XIP static void udc_dwc3_cpu_vid_rel(void)
{
	unsigned int key = irq_lock();
	bool engaged;
	uint32_t dt;

	if (udc_dwc3_cpu_hold_depth == 0U || --udc_dwc3_cpu_hold_depth != 0U) {
		irq_unlock(key);
		return;
	}
	engaged = (udc_dwc3_in_vid_acked & BIT(UDC_DWC3_IN_HOLD_CPU_IDX)) != 0U;
	irq_unlock(key);

	if (engaged) {
		const uint32_t hz = sys_clock_hw_cycles_per_sec();

		/* Parked (not mid-sequence) and no doorbell for hold_us
		 * after DONE. A sequence in flight at DONE rings once
		 * (haltReq cannot stop it) and then parks; wait that out. */
		if (udc_dwc3_in_vid_wait_parked(
			    (uint32_t)((uint64_t)hz * udc_dwc3_cpu_hold_us / 1000000U),
			    (uint32_t)((uint64_t)hz * udc_dwc3_in_hold_cap_us / 1000000U),
			    NULL) != 0) {
			udc_dwc3_cpu_hold_to++;
		}
		udc_dwc3_cpu_hold_n++;
	}
	udc_dwc3_in_vid_rel(UDC_DWC3_IN_HOLD_CPU);
	dt = k_cycle_get_32() - udc_dwc3_cpu_hold_t0;
	if (engaged && dt > udc_dwc3_cpu_hold_max) {
		udc_dwc3_cpu_hold_max = dt;
	}
}

/* Drop a hold the host has not finished. Releasing before the IN lands
 * is what sticks HWO, so this is only the backstop. */
UDC_DWC3_XIP static void udc_dwc3_in_restart_bulk(const struct device *const dev, int idx)
{
	const uint8_t addr = (idx == 0) ? 0x84U : 0x82U;
	uint32_t now;

	if (idx > 1 || (udc_dwc3_in_vid_owned & BIT(idx)) == 0U) {
		return;
	}
	now = k_uptime_get_32();
	if ((now - udc_dwc3_in_vid_since[idx]) < 500U) {
		return;
	}
	printk("IN-HOLD drop ep=0x%02x age=%u\n",
	       addr, now - udc_dwc3_in_vid_since[idx]);
	udc_dwc3_park_snapshot(dev, "hold");
	udc_dwc3_in_vid_rel(addr);
#if 0
	static uint32_t since[2];
	static uint32_t held[2];
	static uint8_t tries[2];
	static bool fired[2];
	/* Set when the re-post left the ring idle. kicked is then 0, so
	 * the active-bit gate would drop a buffer the host still has not
	 * taken. */
	static bool idle_arm[2];
	const uint8_t addr = (idx == 0) ? 0x84U : 0x82U;
	struct udc_dwc3_ep_data *const ep =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, addr);
	const mm_reg_t epb = USB_ENGINE_BASE + USB_ENGINE_BULK_BASE +
			     (uint32_t)idx * USB_ENGINE_BULK_WINDOW;
	volatile struct udc_dwc3_trb *trb;
	uint32_t st;
	uint32_t data;
	uint32_t now;
	uint32_t live;
	uint32_t rsc;
	uint32_t reg;
	unsigned int key;
	int paused;

	if (idx > 1 || ep == NULL || ep->trb_buf == NULL ||
	    !udc_dwc3_engine_enabled()) {
		return;
	}
	trb = &ep->trb_buf[ep->tail];
	data = (ep->net_buf[ep->tail] != NULL) ?
	       (uint32_t)(uintptr_t)ep->net_buf[ep->tail]->data : 0U;
	st = sys_read32(epb + USB_ENGINE_EP_STATE);
	now = k_uptime_get_32();
	{
		const bool ring_stuck = udc_dwc3_engine_kicked(addr) != 0U &&
			(st & USB_ENGINE_EP_STATE_ACTIVE) != 0U;

		if (data == 0U || (trb->ctrl & UDC_DWC3_TRB_CTRL_HWO) == 0U ||
		    (!ring_stuck && !idle_arm[idx])) {
			since[idx] = 0U;
			held[idx] = 0U;
			fired[idx] = false;
			tries[idx] = 0U;
			idle_arm[idx] = false;
			return;
		}
	}
	if (held[idx] != data) {
		held[idx] = data;
		since[idx] = now;
		fired[idx] = false;
		tries[idx] = 0U;
		idle_arm[idx] = false;
		return;
	}
	if (fired[idx] || (now - since[idx]) < UDC_DWC3_IN_RESTART_MS) {
		return;
	}
	if (tries[idx] >= 8U) {
		fired[idx] = true;
		return;
	}
	tries[idx]++;

	live = sys_read32(DEVICE_MMIO_NAMED_GET(dev, base) +
			  UDC_DWC3_DEPCMD(ep->epn));
	rsc = FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, live);
	if (rsc == 0U) {
		rsc = ep->xferrscidx;
	}
	/* The EndXfer completion is not the host taking the buffer. */
	udc_dwc3_restart_skip_ep = addr;
	udc_dwc3_engine_restart_arm(addr);
	key = irq_lock();
	paused = udc_dwc3_uvcmgr_pause_doorbell();
	irq_unlock(key);
	reg = udc_dwc3_depcmd_reg(dev, UDC_DWC3_DEPCMD(ep->epn),
				  FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, rsc) |
				  UDC_DWC3_DEPCMD_DEPENDXFER,
				  true);
	k_busy_wait(1000);
	udc_dwc3_engine_poll(dev, NULL);
	st = sys_read32(epb + USB_ENGINE_EP_STATE);
	/* With EVT_OWN off the ring does not see this CPU EndXfer, so the
	 * XferComplete it is waiting on has to be injected. With EVT_OWN on
	 * EventDrain owns GEVNTCOUNT and sees the real one; injecting here
	 * would be a duplicate. StartXfer on top of WAIT_EVT leaves lastCmd 7
	 * and the host never takes the IN. */
	if (!udc_dwc3_engine_evt_own() &&
	    !udc_dwc3_engine_restart_ate(addr) &&
	    (st & USB_ENGINE_EP_STATE_ACTIVE) != 0U) {
		sys_write32(UDC_DWC3_DEPEVT_XFERCOMPLETE(ep->epn),
			    USB_ENGINE_BASE + USB_ENGINE_EVT_INJ);
		k_busy_wait(50);
		udc_dwc3_engine_poll(dev, NULL);
		st = sys_read32(epb + USB_ENGINE_EP_STATE);
	}
#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	{
		uint32_t stolen;
		unsigned int skey;
		int n;

		for (n = 0; n < 8; n++) {
			skey = irq_lock();
			if (!iebm_swq_get(&stolen)) {
				irq_unlock(skey);
				break;
			}
			irq_unlock(skey);
			udc_dwc3_handle_event(dev, stolen);
		}
	}
#endif
	if (udc_dwc3_restart_skip_ep == addr) {
		/* No EndXfer event arrived. Do not eat the host completion. */
		udc_dwc3_restart_skip_ep = 0U;
	}
	if (udc_dwc3_engine_restart_ate(addr) &&
	    (st & USB_ENGINE_EP_STATE_ACTIVE) == 0U &&
	    ep->head != ep->tail) {
		/* slotLoad onto the stuck slot. XFER_IDX is written 0 and
		 * the End command clears `started`, so the following post
		 * is a ring StartXfer of that TRB, then wrSlot advances
		 * back to head. */
		(void)udc_dwc3_engine_restart_resync(dev, addr,
			(uint32_t)(uintptr_t)&ep->trb_buf[0],
			(uint8_t)(CONFIG_UDC_DWC3_TRB_NUM - 1U),
			(uint8_t)ep->tail);
		st = sys_read32(epb + USB_ENGINE_EP_STATE);
	}
	udc_dwc3_engine_restart_disarm(addr);
	{
		uint32_t started = 0U;
		int post = -1;

		if ((st & USB_ENGINE_EP_STATE_ACTIVE) == 0U &&
		    ep->net_buf[ep->tail] != NULL) {
			struct net_buf *const buf = ep->net_buf[ep->tail];
			const uint32_t old_ctrl = trb->ctrl;
			uint32_t post_ctrl = USB_ENGINE_DESC_CTRL_IOC;

			if ((old_ctrl & UDC_DWC3_TRB_CTRL_CHN) != 0U) {
				post_ctrl |= USB_ENGINE_DESC_CTRL_CHN;
			}
			if (((old_ctrl >> 4) & 0x3fU) == 9U) {
				post_ctrl |= USB_ENGINE_DESC_CTRL_ZLP;
			}
			/* Ring overwrites dword3. SW_PENDING keeps a
			 * completion that lands first from retiring it. */
			trb->ctrl = UDC_DWC3_TRB_CTRL_SW_PENDING;
			udc_dwc3_trb_fence(trb);
			{
				const void *const dma = udc_dwc3_acm_dma(addr, buf);

				post = (dma == NULL) ? -EINVAL :
				       udc_dwc3_engine_post_slot(addr, buf, post_ctrl, dma);
			}
			k_busy_wait(200);
			udc_dwc3_engine_poll(dev, NULL);
			st = sys_read32(epb + USB_ENGINE_EP_STATE);
			started = sys_read32(DEVICE_MMIO_NAMED_GET(dev, base) +
					     UDC_DWC3_DEPCMD(ep->epn));
			if (post == 0 &&
			    (started & UDC_DWC3_DEPCMD_STATUS_MASK) ==
			    UDC_DWC3_DEPCMD_STATUS_OK &&
			    (started & 0xfU) == UDC_DWC3_DEPCMD_DEPSTRTXFER) {
				ep->xferrscidx =
					FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK,
						  started);
				ep->xfer_active = true;
				sys_write32(ep->xferrscidx,
					    epb + USB_ENGINE_EP_XFER_IDX);
			}
			/* Ring went active: the normal stuck gate watches
			 * it. Still idle: keep the HWO buffer armed for
			 * another pass instead of dropping it. */
			idle_arm[idx] =
				(st & USB_ENGINE_EP_STATE_ACTIVE) == 0U;
			since[idx] = k_uptime_get_32();
		} else {
			/* Still in WAIT_EVT. Another pass after the hold. */
			since[idx] = now;
		}
		DWC3_TRACE("IN-RESTART ep=0x%02x old=%u end=0x%08x start=0x%08x st=0x%x ate=%u post=%d trb=0x%08x\n",
		       addr, rsc, reg, started, st,
		       udc_dwc3_engine_restart_ate(addr) ? 1U : 0U,
		       post, LO32((uintptr_t)trb));
	}
	key = irq_lock();
	udc_dwc3_uvcmgr_resume_doorbell(paused == 1);
	irq_unlock(key);
#endif
}

/*
 * Log a bulk IN that stays active on one slot. The host is left attached;
 * a controller re-init is not started from here.
 */
#define UDC_DWC3_WEDGE_MS         2500U
#define UDC_DWC3_WEDGE_HOLDOFF_MS 30000U

static uint32_t udc_dwc3_wedge_since[2];
static uint8_t udc_dwc3_wedge_slot[2];
static uint32_t udc_dwc3_wedge_last_ms;
static uint32_t udc_dwc3_wedge_pump_ms;
uint32_t udc_dwc3_wedge_n;

/*
 * The measured wedge: a 0x82 reply whose packet is entirely in TX FIFO 2
 * (f2=16 bytes for a 13-byte status; the AXI read was ARLEN=1 ARSIZE=3, both
 * beats accepted, r_err=0), the TRB still HWO with the byte count unchanged,
 * the UpdateXfer long since complete (cmd5=0x00030007), the link in U0, and
 * the last event on that endpoint XferNotReady with the transfer active
 * (0x000090ca). The core is asking for data it already holds.
 *
 * Ruled out by measurement: it is not video contention - the same state
 * persists in a later sample with FIFO 5 empty and the video ring idle. It is
 * not a short AXI read or a missing tail. Another UpdateXfer does nothing, and
 * EndXfer|ForceRM on a loaded FIFO wedges every bulk IN until a bus reset
 * (BulkRing.scala endForce).
 *
 * DGCMD SET_ENDPOINT_NRDY puts the endpoint back into flow control, so the
 * UpdateXfer that follows makes the core emit a fresh ERDY and the host
 * re-requests the bytes already in the FIFO. Linux defines this command but
 * never issues it (debug.h name table only), so this is databook territory,
 * not a path the reference stack exercises - hence the runtime switch and the
 * before/after print rather than a silent retry.
 *
 * Called only after the wedge detector has already declared this endpoint
 * dead, so GDBGFIFOSPACE here is post-mortem and cannot race the Soft-IP
 * arbiter's probe for a live post.
 */
/*
 * One line of the wedged endpoint's state. Returns true while the TRB is still
 * HWO, i.e. still stuck. GDBGFIFOSPACE here is post-mortem only.
 */
UDC_DWC3_XIP static bool udc_dwc3_wedge_stuck(const struct device *const dev,
					      struct udc_dwc3_ep_data *const ep,
					      const char *tag)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uint32_t fifo = udc_dwc3_tx_fifo_num(ep->cfg.addr);
	const uint32_t dep = udc_dwc3_txfifo_dep(base, fifo);
	const uint32_t av = udc_dwc3_dbg_fifo_avail(base, fifo,
						    UDC_DWC3_GDBGFIFOSPACE_QUEUETYPE_TX);
	const uint32_t ctrl = ep->trb_buf[ep->tail].ctrl;

	sys_write32(UDC_DWC3_GDBGLSPMUX_EPSELECT_PHYS((uint32_t)ep->epn),
		    base + UDC_DWC3_GDBGLSPMUX_DEV);
	printk("dwc3: RECOVER %s ep=0x%02x ctrl=0x%08x st=0x%08x f%u=%ub hwo=0x%x "
	       "lsp=0x%08x idx=%u\n",
	       tag, ep->cfg.addr, ctrl, ep->trb_buf[ep->tail].status, fifo,
	       (av == UDC_DWC3_FIFO_AVAIL_UNKNOWN) ? 0U :
		       (dep - av) * UDC_DWC3_FIFO_WORD_BYTES,
	       udc_dwc3_ring_data_hwo_mask(ep), sys_read32(base + UDC_DWC3_GDBGLSP),
	       ep->xferrscidx);
	return (ctrl & UDC_DWC3_TRB_CTRL_HWO) != 0U;
}

/*
 * Escalating recovery for the measured wedge: the whole reply loaded in TX
 * FIFO 2, TRB still HWO with BUFSIZ frozen at the full length, transfer
 * resource still active, link U0 — and the endpoint's transmit path parked.
 * Parked, not retrying: across 20 wedge snapshots and 231 pump samples over
 * ~20 min, lsp, GDBGBMU, the PROTOCOL queue and tx2 never moved, and the host
 * logged no USB error at all. That is why the two protocol-level nudges
 * already tried both reported success and changed nothing: UpdateXfer
 * (cmd5=0x00030007) and DGCMD SET_ENDPOINT_NRDY (nrdy=0, four times).
 *
 * So this walks three progressively harder resets of the endpoint's own
 * state, stopping at the first that clears HWO:
 *
 *   s1  DGCMD FIFOFLUSHONE on this endpoint's TX FIFO, then one UpdateXfer.
 *       Drops the orphaned bytes without touching the transfer. The param
 *       must carry UDC_DWC3_DGCMDPAR_TX_FIFO; the first cut passed the bare
 *       FIFO number, which is the RX encoding, so it flushed RxFIFO 2 and
 *       still reported rc=0.
 *   s2  EndXfer *without* HIPRI_FORCERM, then StartXfer the same slot.
 *       BulkRing.scala is specific that ForceRM is what is fatal with words
 *       loaded ("0x908: EndXfer, CmdIOC, ForceRM. 0x108 drops ForceRM"), not
 *       EndXfer itself. The standing "no EndXfer plus repost" rule is about
 *       the ForceRM form used as a general recovery; this is the plain form,
 *       once, on an endpoint the detector has already declared dead.
 *   s3  DEPCFG with ACTION_MODIFY (cfg.stat.enabled is set, so
 *       udc_dwc3_depcmd_ep_config picks MODIFY — the action Linux applies to
 *       a live endpoint, gadget.c:4198), then one UpdateXfer. MODIFY is
 *       defined to preserve endpoint state, so this is the weak form.
 *   s4  SetStall then ClearStall, then one UpdateXfer. DEPCSTALL resets the
 *       endpoint's transmit state and data sequence number, which is the
 *       stage the fill02 measurement isolated; both halves are issued here so
 *       no host CLEAR_FEATURE(HALT) is needed, and the transfer resource
 *       survives.
 *   s5  DALEPENA off, DEPCFG with ACTION_INIT, DEPXFERCFG, DALEPENA on,
 *       re-post the TRB. ACTION_INIT is the action that resets the endpoint
 *       state machine, and it drops the transfer resource - so DEPXFERCFG is
 *       mandatory, bounded by UDC_DWC3_WEDGE_RSC_MAX.
 *
 * This is recovery, not prevention: the wedge still happens, it stops being
 * fatal. Runs only from the 2.5 s wedge detector, so it cannot disturb
 * healthy traffic. udc_dwc3_wedge_recover_en = 0 disables the whole ladder.
 */
UDC_DWC3_XIP static void udc_dwc3_wedge_recover(const struct device *const dev,
						struct udc_dwc3_ep_data *const ep)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t addr;
	uint32_t fifo;
	uint32_t rsc;
	volatile struct udc_dwc3_trb *trb;
	uint32_t reg;
	int ret;

	if (udc_dwc3_wedge_recover_en == 0U || ep == NULL || ep->trb_buf == NULL) {
		return;
	}
	addr = UDC_DWC3_DEPCMD(ep->epn);
	fifo = udc_dwc3_tx_fifo_num(ep->cfg.addr);
	trb = &ep->trb_buf[ep->tail];
	rsc = ep->xferrscidx;
	if (rsc == 0U) {
		rsc = FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, sys_read32(base + addr));
	}
	udc_dwc3_wedge_recover_n++;
	printk("dwc3: RECOVER begin ep=0x%02x epn=%d rsc=%u n=%u\n",
	       ep->cfg.addr, ep->epn, rsc, udc_dwc3_wedge_recover_n);
	if (!udc_dwc3_wedge_stuck(dev, ep, "pre")) {
		return;
	}

	/* s1: flush this endpoint's TX FIFO, then re-ring. */
	ret = udc_dwc3_dgcmd(base, UDC_DWC3_DGCMD_FIFOFLUSHONE,
			     UDC_DWC3_DGCMDPAR_TX_FIFO | UDC_DWC3_DGCMDPAR_FIFO_NUM(fifo));
	printk("dwc3: RECOVER s1 flush f%u rc=%d\n", fifo, ret);
	if (rsc != 0U) {
		(void)udc_dwc3_depcmd(dev, addr, UDC_DWC3_DEPCMD_DEPUPDXFER |
				      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, rsc));
	}
	k_busy_wait(2000);
	if (!udc_dwc3_wedge_stuck(dev, ep, "s1")) {
		return;
	}

	/* s2: EndXfer without ForceRM, then StartXfer the stuck slot. */
	if (rsc != 0U) {
		(void)udc_dwc3_depcmd(dev, addr, UDC_DWC3_DEPCMD_DEPENDXFER |
				      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, rsc));
		k_busy_wait(200);
		ep->xfer_active = false;
		ep->xferrscidx = 0U;
	}
	sys_write32(HI32((uintptr_t)trb), base + UDC_DWC3_DEPCMDPAR0(ep->epn));
	sys_write32(LO32((uintptr_t)trb), base + UDC_DWC3_DEPCMDPAR1(ep->epn));
	reg = udc_dwc3_depcmd_reg(dev, addr, UDC_DWC3_DEPCMD_DEPSTRTXFER, true);
	printk("dwc3: RECOVER s2 end+start reg=0x%08x\n", reg);
	if ((reg & UDC_DWC3_DEPCMD_STATUS_MASK) == UDC_DWC3_DEPCMD_STATUS_OK) {
		ep->xferrscidx = FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, reg);
		ep->xfer_active = true;
	}
	k_busy_wait(2000);
	if (!udc_dwc3_wedge_stuck(dev, ep, "s2")) {
		return;
	}

	/* s3: re-apply DEPCFG (MODIFY) and re-ring. */
	udc_dwc3_depcmd_ep_config(dev, ep);
	if (ep->xferrscidx != 0U) {
		(void)udc_dwc3_depcmd(dev, addr, UDC_DWC3_DEPCMD_DEPUPDXFER |
				      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK,
						 ep->xferrscidx));
	}
	k_busy_wait(2000);
	if (!udc_dwc3_wedge_stuck(dev, ep, "s3")) {
		return;
	}

	/*
	 * s4: SetStall then ClearStall, then re-ring.
	 *
	 * This is the step the fill02 measurement points at. At the wedge the
	 * TRB fetch path, the AXI path and the FIFO fill path all demonstrably
	 * still work - s1 empties TxFIFO 2 and the s2 StartXfer makes the core
	 * re-fetch the TRB and re-load 24 bytes into it - and the TRB stays HWO
	 * with the FIFO empty. The only stage that is not working is transmit.
	 * DEPCSTALL is the one command that resets an endpoint's transmit
	 * state and data sequence number, and both halves are issued here, so
	 * no host CLEAR_FEATURE(HALT) is needed.
	 *
	 * Less invasive than s5: the transfer resource survives, so this runs
	 * first. If the host does latch a halt on 0x82 from the brief stall,
	 * the next SRP command fails exactly as it already does, so there is no
	 * net loss on an endpoint the detector has declared dead.
	 */
	/*
	 * Issued as raw DEPCMDs rather than through udc_dwc3_depcmd_set_stall /
	 * _clear_stall: those helpers divert to USB_ENGINE_DESC_CTRL_STALL when
	 * udc_dwc3_engine_owns() is true, and they report through LOG_WRN /
	 * LOG_INF. CONFIG_UDC_DRIVER_LOG_LEVEL is WRN, so the clear's LOG_INF is
	 * compiled out - the recov5 log showed "W: DepSetStall" with no matching
	 * clear line and left it unclear whether the endpoint had been left
	 * stalled. printk both result words so that is never ambiguous again.
	 */
	reg = udc_dwc3_depcmd_reg(dev, addr, UDC_DWC3_DEPCMD_DEPSETSTALL, true);
	k_busy_wait(100);
	printk("dwc3: RECOVER s4 setstall=0x%08x clrstall=0x%08x\n", reg,
	       udc_dwc3_depcmd_reg(dev, addr, UDC_DWC3_DEPCMD_DEPCSTALL, true));
	if (ep->xferrscidx != 0U) {
		(void)udc_dwc3_depcmd(dev, addr, UDC_DWC3_DEPCMD_DEPUPDXFER |
				      FIELD_PREP(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK,
						 ep->xferrscidx));
	}
	k_busy_wait(2000);
	if (!udc_dwc3_wedge_stuck(dev, ep, "s4")) {
		return;
	}

	/*
	 * s5: the full endpoint reset. ACTION_MODIFY in s3 is defined to
	 * preserve the endpoint's internal state, so it was never going to
	 * clear this; ACTION_INIT is the one that resets it. Same sequence
	 * Linux uses for ep_disable/ep_enable (gadget.c
	 * __dwc3_gadget_ep_disable / __dwc3_gadget_ep_enable): drop the
	 * endpoint out of DALEPENA, DEPCFG with ACTION_INIT, put it back,
	 * re-post the TRB.
	 *
	 * DEPXFERCFG is required here, and omitting it is what broke the first
	 * cut of this step. ACTION_INIT drops the endpoint's transfer
	 * resource, so the StartXfer that followed returned CMDSTATUS=1
	 * (DEPEVT_TRANSFER_NO_RESOURCE, Linux core.h) and every later
	 * StartXfer on that endpoint failed the same way - the fill02 soak ran
	 * eight further recovery blocks against an endpoint with no resource.
	 * The xfer_rsc_allocated warning is about *repeated* allocation
	 * without a bus reset, so bound it by recovery count instead of
	 * refusing it: Linux reallocates on every fresh ep_enable.
	 */
	sys_clear_bit(base + UDC_DWC3_DALEPENA, ep->epn);
	ep->cfg.stat.enabled = 0U;
	udc_dwc3_depcmd_ep_config(dev, ep);
	ep->cfg.stat.enabled = 1U;
	if (udc_dwc3_wedge_recover_n <= UDC_DWC3_WEDGE_RSC_MAX) {
		udc_dwc3_depcmd_ep_xfer_config(dev, ep);
		ep->xfer_rsc_allocated = true;
	}
	sys_set_bits(base + UDC_DWC3_DALEPENA, UDC_DWC3_DALEPENA_USBACTEP(ep->epn));
	ep->xfer_active = false;
	ep->xferrscidx = 0U;
	sys_write32(HI32((uintptr_t)trb), base + UDC_DWC3_DEPCMDPAR0(ep->epn));
	sys_write32(LO32((uintptr_t)trb), base + UDC_DWC3_DEPCMDPAR1(ep->epn));
	reg = udc_dwc3_depcmd_reg(dev, addr, UDC_DWC3_DEPCMD_DEPSTRTXFER, true);
	printk("dwc3: RECOVER s5 reinit+start reg=0x%08x rsc=%u dalepena=0x%08x\n",
	       reg, (uint32_t)(udc_dwc3_wedge_recover_n <= UDC_DWC3_WEDGE_RSC_MAX),
	       sys_read32(base + UDC_DWC3_DALEPENA));
	if ((reg & UDC_DWC3_DEPCMD_STATUS_MASK) == UDC_DWC3_DEPCMD_STATUS_OK) {
		ep->xferrscidx = FIELD_GET(UDC_DWC3_DEPCMD_XFERRSCIDX_MASK, reg);
		ep->xfer_active = true;
	}
	k_busy_wait(2000);
	(void)udc_dwc3_wedge_stuck(dev, ep, "s5");
}

UDC_DWC3_XIP static void udc_dwc3_wedge_tick(const struct device *const dev, int idx)
{
	const uint8_t addr = (idx == 0) ? 0x84U : 0x82U;
	struct udc_dwc3_ep_data *const ep =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, addr);
	const mm_reg_t epb = USB_ENGINE_BASE + USB_ENGINE_BULK_BASE +
			     (uint32_t)idx * USB_ENGINE_BULK_WINDOW;
	const uint32_t now = k_uptime_get_32();
	uint32_t st;

	/* 0x84 is the OUT ring. An armed TRB with no host packet is its
	 * idle state during a long IN, and counting it started the 30 s
	 * holdoff that hid the 0x82 snapshot. */
	if (idx == 0) {
		udc_dwc3_wedge_since[0] = 0U;
		return;
	}

	if (ep == NULL || ep->trb_buf == NULL || !udc_dwc3_engine_enabled()) {
		udc_dwc3_wedge_since[idx] = 0U;
		return;
	}
	st = sys_read32(epb + USB_ENGINE_EP_STATE);
	if ((st & USB_ENGINE_EP_STATE_ACTIVE) == 0U ||
	    (ep->trb_buf[ep->tail].ctrl & UDC_DWC3_TRB_CTRL_HWO) == 0U) {
		udc_dwc3_wedge_since[idx] = 0U;
		return;
	}
	if (udc_dwc3_wedge_since[idx] == 0U || udc_dwc3_wedge_slot[idx] != ep->tail) {
		/* First look, or the ring moved: restart the clock. */
		udc_dwc3_wedge_since[idx] = now | 1U;
		udc_dwc3_wedge_slot[idx] = ep->tail;
		return;
	}
	if ((now - udc_dwc3_wedge_since[idx]) < UDC_DWC3_WEDGE_MS) {
		return;
	}
	udc_dwc3_wedge_since[idx] = 0U;
	if (udc_dwc3_wedge_n != 0U &&
	    (now - udc_dwc3_wedge_last_ms) < UDC_DWC3_WEDGE_HOLDOFF_MS) {
		printk("dwc3: WEDGE ep=0x%02x again within holdoff\n", addr);
		/* The detector retriggers in the same millisecond once the
		 * slot clock is cleared, so the pump line is gated here. */
		if ((now - udc_dwc3_wedge_pump_ms) >= 2000U) {
			udc_dwc3_wedge_pump_ms = now;
			udc_dwc3_wedge_pump(dev);
		}
		return;
	}
	udc_dwc3_wedge_last_ms = now;
	udc_dwc3_wedge_n++;
	printk("dwc3: WEDGE ep=0x%02x slot=%u st=0x%08x trb=0x%08x #%u\n",
	       addr, ep->tail, st, ep->trb_buf[ep->tail].ctrl, udc_dwc3_wedge_n);
	udc_dwc3_park_snapshot(dev, "wedge");
	udc_dwc3_wedge_recover(dev, ep);
}

UDC_DWC3_XIP static void udc_dwc3_in_restart_video(const struct device *const dev)
{
	static uint8_t last_id;
	static uint32_t since;
	static uint32_t cool;
	struct udc_dwc3_ep_data *const ep =
		(struct udc_dwc3_ep_data *)udc_get_ep_cfg(dev, 0x85U);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t now;
	uint32_t sts;
	uint8_t id;

	if (ep == NULL || ep->trb_buf == NULL || !udc_dwc3_engine_enabled() ||
	    (udc_dwc3_engine_status() & USB_ENGINE_STAT_VID_LIVE) == 0U ||
	    udc_dwc3_isoc_arm.pending) {
		since = k_uptime_get_32();
		return;
	}
	now = k_uptime_get_32();
	if ((now - cool) < 20U) {
		return;
	}
	sts = sys_read32(UDC_DWC3_IN_HOLD_BASE + UDC_DWC3_IN_HOLD_STS);
	if ((sts & UDC_DWC3_IN_HOLD_EN) == 0U) {
		since = now;
		return;
	}
	id = (uint8_t)((sts >> 6) & 0xffU);
	if (id != last_id) {
		last_id = id;
		since = now;
		return;
	}
	/* Healthy doorbells move this index well inside 2 ms. A stuck
	 * index with a slot still armed means the core stopped fetching
	 * and a XferNotReady was missed. */
	if ((now - since) < 2U) {
		return;
	}
	/*
	 * The old gate also required TX FIFO 5 to read non-empty. That read
	 * clobbered the arbiter's GDBGFIFOSPACE select, and the probe it
	 * corrupts is the one deciding whether a loaded bulk IN gets
	 * EndXfer'd. A stuck trbID with a still-armed slot is enough.
	 */
	if (udc_dwc3_isoc_hwo_slot(ep, id) < 0) {
		since = now;
		return;
	}
	if (udc_dwc3_isoc_arm.yield) {
		since = now;
		return;
	}
	cool = now;
	since = now;
	udc_dwc3_isoc_restart(dev, ep,
			      FIELD_GET(UDC_DWC3_DSTS_SOFFN_MASK,
					sys_read32(base + UDC_DWC3_DSTS)),
			      false);
}

UDC_DWC3_XIP static void udc_dwc3_in_restart_tick(const struct device *const dev)
{
	static uint32_t gap_ms;
	const uint32_t now = k_uptime_get_32();

#if defined(CONFIG_UDC_DWC3_DEPCMD_MAILBOX)
	/*
	 * The init print of this lands in the boot banner, which the documented
	 * bring-up order always loses: the logger can only attach after
	 * ecpprog -S, and ecpprog invalidates an already-open fd on ttyUSB0.
	 * Repeat it once well after boot so a soak log actually shows whether
	 * VID_CMD bit0 is clear. vid=0x...0 is the fix active.
	 */
	/*
	 * DEPCMD rate by source, from CMD_SPLIT (0x74). This is the measurement
	 * the fill02 commit-ahead change needs and did not have: vidNoRspCnt is
	 * overridden in the arbiter to publish vidArmed @@ depthMin, so nothing
	 * showed the video doorbell rate.
	 *
	 * The counters are 16 bits and wrap, so they are sampled every 2 s
	 * (~19200 video commands at the Y16 rate, comfortably under 65536) and
	 * accumulated here, with one print per 20 s to keep the log readable.
	 * A sustained rate above ~32k/s would alias; nothing here goes near it.
	 */
	{
		static uint32_t cmdsplit_ms;
		static uint16_t cmdsplit_vid_prev;
		static uint16_t cmdsplit_cpu_prev;
		static uint32_t cmdsplit_vid_acc;
		static uint32_t cmdsplit_cpu_acc;
		static uint32_t cmdsplit_win_ms;
		struct udc_dwc3_ep_data *ep82;

		if ((now - cmdsplit_ms) >= 2000U) {
			const uint32_t reg =
				sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_CMD_SPLIT);
			const uint16_t vid = (uint16_t)(reg & 0xffffU);
			const uint16_t cpu = (uint16_t)(reg >> 16);

			if (cmdsplit_ms != 0U) {
				cmdsplit_vid_acc += (uint16_t)(vid - cmdsplit_vid_prev);
				cmdsplit_cpu_acc += (uint16_t)(cpu - cmdsplit_cpu_prev);
				cmdsplit_win_ms += now - cmdsplit_ms;
			}
			cmdsplit_vid_prev = vid;
			cmdsplit_cpu_prev = cpu;
			cmdsplit_ms = now;

			if (cmdsplit_win_ms >= 20000U) {
				/*
				 * Do NOT call udc_dwc3_park_snapshot() here.
				 * It reads GDBGFIFOSPACE, a select-then-read
				 * register the Soft-IP arbiter also drives, and
				 * on a steady-state path that corrupts the
				 * DEPCMD mailbox: every SRAM load then came up
				 * with "DEPCMD mailbox ERR ... result
				 * 0x00000000", DEPCFG failing on EP0 and no
				 * gadget, while the UART still printed - which
								 * looks exactly like a bad
				 * bitstream and is not one. Five loads were
				 * lost to this, including one of a bit that had
				 * worked an hour earlier. The snapshot belongs
				 * in the wedge post-mortem only.
				 */
				/*
				 * HOLD_MAX_US (0x68) is the longest single hold
				 * and HOLD_US_1S (0x6c) the total quiet time,
				 * both in CLKOP cycles at 75 MHz. These are
				 * plain read-only counters in the arbiter CSR
				 * block, not select-then-read like
				 * GDBGFIFOSPACE above, so reading them here is
				 * side-effect free. hmax tells us whether the
				 * 0x82 hold ends on the event (microseconds) or
				 * runs to the 800 us fuse; hsum/window is the
				 * hold duty cycle.
				 */
				/*
				 * acm03: evt/ret on 0x01 (ACM OUT) and 0x82
				 * (ACM IN), from the counters acm_health_dump()
				 * already keeps - no new state, which matters at
				 * 99.86 % RAM. A control command lost with the
				 * SRP layer showing rx_n=0 is either never
				 * delivered to the controller (evt01 flat),
				 * delivered but never retired to the class
				 * (evt01 moves, ret01 flat), or retired but not
				 * passed on (both move, rx_n still 0). These
				 * three separate those cases.
				 */
				/*
				 * acm06: s01/s82 were useless - on a non-control
				 * EP, start_xfer_trb() returns early while
				 * xfer_active && xferrscidx != 0, so 0x82 gets
				 * exactly one StartXfer for the whole run and
				 * later replies ride on the hardware re-fetching
				 * appended TRBs. What decides whether a reply is
				 * stranded is therefore the ring itself: a TRB
				 * left HWO with xa/idx still set means the early
				 * return skipped the re-arm and nothing fetched
				 * it - which is trb=0x811 in the wedge dumps.
				 * All three are live reads, no new state.
				 */
				ep82 = (struct udc_dwc3_ep_data *)udc_get_ep_cfg(
					udc_dwc3_health_dev, 0x82U);
				printk("dwc3: cmdrate vid=%u cpu=%u nrdy=%u skip=%u in %ums "
				       "hmax=%uus hsum=%uus e01=%u r01=%u e82=%u r82=%u "
				       "xa82=%u idx82=%u hwo82=0x%x cerr=%u phantom=%u\n",
				       cmdsplit_vid_acc, cmdsplit_cpu_acc,
				       udc_dwc3_vid_nrdy_n, 0U,
				       cmdsplit_win_ms,
				       sys_read32(0xb4008000U + 0x68U) / 75U,
				       sys_read32(0xb4008000U + 0x6cU) / 75U,
				       udc_dwc3_acm_xfer_evt[0], udc_dwc3_acm_xfer_ret[0],
				       udc_dwc3_acm_xfer_evt[1], udc_dwc3_acm_xfer_ret[1],
				       (uint32_t)(ep82 != NULL ? ep82->xfer_active : 0U),
				       ep82 != NULL ? ep82->xferrscidx : 0U,
				       ep82 != NULL ?
					       udc_dwc3_ring_data_hwo_mask(ep82) : 0U,
				       udc_dwc3_acm_cmd_err, udc_dwc3_evt_phantom_n);
				udc_dwc3_vid_nrdy_n = 0U;
				cmdsplit_vid_acc = 0U;
				cmdsplit_cpu_acc = 0U;
				cmdsplit_win_ms = 0U;
			}
		}
	}
	{
		static bool arb_shown;

		if (!arb_shown && now > 15000U) {
			arb_shown = true;
			printk("dwc3: arb(live) vid=0x%08x hold_sel=0x%08x "
			       "quiet_other=%u arm=%u to=%u\n",
			       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_VID_CMD),
			       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_HOLD_SEL),
			       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_QUIET_OTHER),
			       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_QUIET_ARM),
			       sys_read32(UDC_DWC3_MBX_BASE + UDC_DWC3_MBX_QUIET_TO));
		}
	}
#endif

	/* Video doorbells are fabric-side. A 2 ms sample is as close as the
	 * CPU can get without sitting on the DepCmd path. */
	if ((now - gap_ms) >= 2U) {
		gap_ms = now;
		udc_dwc3_gap_put(dev, (uint8_t)'T',
				 (uint8_t)sys_read32(USB_ENGINE_BASE + USB_ENGINE_VID_DB_COUNT));
	}
	udc_dwc3_open_hold_tick();
	udc_dwc3_in_restart_bulk(dev, 1);
	udc_dwc3_in_restart_bulk(dev, 0);
	udc_dwc3_wedge_tick(dev, 1);
	udc_dwc3_wedge_tick(dev, 0);
	udc_dwc3_in_restart_video(dev);
}
#endif /* CONFIG_UDC_DWC3_USB_ENGINE */

static void udc_dwc3_evt_thread(void *arg1, void *arg2, void *arg3)
{
	const struct device *const dev = arg1;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	const struct udc_dwc3_config *const cfg = dev->config;

	ARG_UNUSED(arg2);
	ARG_UNUSED(arg3);
	udc_dwc3_health_dev = dev;
	DWC3_TRACE("PARK0 fence+snap ready (TRB/PAR readback, A/B dump on 0x82 park)\n");

	while (true) {
		const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
		int ret;
		/* Which exit left the loop, and did the ISR fire between the
		 * unmask and the backstop timeout. Locals: no BSS. */
		uint8_t exit_tag = 0U;
		uint32_t isr_snap;

		/*
		 * Drain until idle *before* sleeping. The lost-wakeup was:
		 * ISR masks + k_sem_give, thread consumes that give and
		 * empties the ring, a later event is posted while still
		 * masked (no second IRQ / no second give), thread then
		 * sleeps. GEVNTCOUNT > 0, mask set, sem = 0 until the
		 * backstop. Do not take the sem while the ring is live.
		 */
		for (;;) {
		if ((k_uptime_get() - udc_dwc3_health_last_ms) >= 5000) {
			udc_dwc3_health_last_ms = k_uptime_get();
			udc_dwc3_health_print();
			udc_dwc3_rateprobe_print();
		}

		if (udc_dwc3_engine_enabled()) {
			udc_dwc3_engine_poll(dev, udc_dwc3_handle_event);
		}

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
		/* ACM/EP0 events the ISR lifted off the HW ring. */
		for (;;) {
			uint32_t stolen;
			unsigned int key = irq_lock();

			if (!iebm_swq_get(&stolen)) {
				irq_unlock(key);
				break;
			}
			irq_unlock(key);
			udc_dwc3_handle_event(dev, stolen);
		}
#endif

		do {
			bool yield_video = false;

			if (udc_dwc3_engine_evt_own()) {
				exit_tag = 1U;
				break;
			}

			for (;;) {
				/*
				 * Pop atomically: the ISR fast lane also consumes
				 * video DEPEVTs from this ring while the interrupt
				 * is unmasked (backstop wake, or after the unmask
				 * below). Ack before handling; the entry is copied.
				 */
				unsigned int key = irq_lock();
				uint32_t evt;

				uint32_t evc = sys_read32(base + UDC_DWC3_GEVNTCOUNT(0));

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
				if (evc == 0U) {
					irq_unlock(key);
					break;
				}
				/*
				 * Video DEPEVT at the head: do not ack it.
				 * Leave the ring to the ISR fast lane. Acking
				 * here without refill dropped us to ~3 fps;
				 * servicing here held irq_lock and killed ACM.
				 */
				if (iebm_fast.ep != NULL &&
				    udc_dwc3_iebm_is_video_evt(cfg->evt_buf[priv->evt_next])) {
					irq_unlock(key);
					iebm_fast.n_evt_thread++;
					yield_video = true;
					break;
				}
#endif
				evt = cfg->evt_buf[priv->evt_next];
				/*
				 * The slot contents decide what is consumed, not the
				 * count alone. Every consumed slot is stamped, so a
				 * stamp at evt_next means the controller has not
				 * written this slot.
				 *
				 * Measured on the dual IMX219 design with both streams
				 * running: about once every two minutes GEVNTCOUNT
				 * reports one event more than the controller wrote.
				 * Trusting it advanced evt_next one slot past the
				 * write pointer, and from then on every slot was read
				 * before it was filled. Bulk OUT completions were
				 * never seen again (only OUT_COMPLETION_POLL moved
				 * data), and ACM IN parked shortly after.
				 *
				 * So a count with no word is acked without advancing,
				 * and a word with no count is consumed without acking.
				 * The CPU stays the only writer of GEVNTCOUNT.
				 */
				if (!UDC_DWC3_EVT_SLOT_FILLED(evt)) {
					uint32_t spins = 0U;

					if (evc == 0U) {
						irq_unlock(key);
						break;
					}
					/* Give a write that is still in flight 200 us. */
					while (!UDC_DWC3_EVT_SLOT_FILLED(evt) && spins < 40U) {
						irq_unlock(key);
						k_busy_wait(5U);
						key = irq_lock();
						evt = cfg->evt_buf[priv->evt_next];
						spins++;
					}
					evc = sys_read32(base + UDC_DWC3_GEVNTCOUNT(0));
					if (!UDC_DWC3_EVT_SLOT_FILLED(evt)) {
						if (evc > 0U) {
							sys_write32(sizeof(uint32_t),
								    base + UDC_DWC3_GEVNTCOUNT(0));
						}
						udc_dwc3_evt_phantom_n++;
						irq_unlock(key);
						continue;
					}
				}
				cfg->evt_buf[priv->evt_next] = UDC_DWC3_EVT_SLOT_STAMP;
				if (evc > 0U) {
					sys_write32(sizeof(uint32_t), base + UDC_DWC3_GEVNTCOUNT(0));
				}
				udc_dwc3_ring_inc(&priv->evt_next, CONFIG_UDC_DWC3_EVENTS_NUM);
				udc_dwc3_evt_trace_add(evt, false);
				irq_unlock(key);

				/* Retired above; dispatching it is what the CPU
				 * cannot afford. See udc_dwc3_evt_is_video(). */
				if (udc_dwc3_evt_is_video(evt)) {
					udc_dwc3_vid_nrdy_n++;
					continue;
				}

				/* Keep EventParam (bits 31:16) for isoc XferNotReady UF. */
				udc_dwc3_handle_event(dev, evt);
				if (udc_dwc3_evt_errors.leave) {
					break;
				}
			}

			/*
			 * Allow further interrupts. Plain write (not RMW: the
			 * ISR's set_bits could interleave with a read-modify-
			 * write here), then re-check the count: an event that
			 * landed just before the unmask is picked up by the
			 * loop instead of being stranded behind a masked
			 * interrupt.
			 */
			sys_write32(CONFIG_UDC_DWC3_EVENTS_NUM * sizeof(uint32_t),
				    base + UDC_DWC3_GEVNTSIZ(0));
			if (yield_video || udc_dwc3_evt_errors.leave) {
				exit_tag = 3U;
				break;
			}
		} while (sys_read32(base + UDC_DWC3_GEVNTCOUNT(0)) > 0);

		/* Natural exit: ring empty and the unmask above has run. */
		if (exit_tag == 0U) {
			exit_tag = 4U;
		}

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
		for (;;) {
			uint32_t stolen;
			unsigned int key = irq_lock();

			if (!iebm_swq_get(&stolen)) {
				irq_unlock(key);
				break;
			}
			irq_unlock(key);
			udc_dwc3_handle_event(dev, stolen);
		}
#endif

#if defined(CONFIG_UDC_DWC3_IN_COMPLETION_POLL)
		udc_dwc3_in_completion_poll_tick(dev);
#endif
#if defined(CONFIG_UDC_DWC3_OUT_COMPLETION_POLL)
		udc_dwc3_out_completion_poll_tick(dev);
#endif
#if defined(CONFIG_UDC_DWC3_IN_PARK_RECOVER)
		udc_dwc3_in_recover_tick(dev);
#endif
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
		udc_dwc3_in_restart_tick(dev);
#endif
#if defined(CONFIG_UDC_DWC3_OUT_STALL_REFRESH)
		udc_dwc3_out_stall_refresh_tick(dev);
#endif
#if defined(CONFIG_UDC_DWC3_CDC_TRACE)
		udc_dwc3_cdc_trace_tick(dev);
#endif

			/*
			 * Sleep only when the ring is empty and the event
			 * interrupt is unmasked. Both are sampled under
			 * irq_lock. An event posted while INTMASK is set
			 * does not IRQ and does not give evt_sem. Sleeping
			 * on a count read before the unlock left that event
			 * until the backstop (the "lost wakeup" line).
			 */
			if (udc_dwc3_evt_errors.leave) {
				/*
				 * Ring may still hold events. Sleep anyway so this
				 * cooperative thread blocks. The backstop drains
				 * what remains; staying here livelocks on overflow.
				 */
				udc_dwc3_evt_errors.leave = false;
				exit_tag = 5U;
				break;
			}
			if (!udc_dwc3_engine_evt_own()) {
				unsigned int key = irq_lock();
				uint32_t cnt = sys_read32(base + UDC_DWC3_GEVNTCOUNT(0));
				bool masked = (sys_read32(base + UDC_DWC3_GEVNTSIZ(0)) &
					       UDC_DWC3_GEVNTSIZ_EVNTINTRPTMASK) != 0U;

				if (cnt == 0U && masked) {
					sys_write32(CONFIG_UDC_DWC3_EVENTS_NUM * sizeof(uint32_t),
						    base + UDC_DWC3_GEVNTSIZ(0));
					cnt = sys_read32(base + UDC_DWC3_GEVNTCOUNT(0));
					masked = false;
				}
				irq_unlock(key);
				if (cnt != 0U || masked) {
					continue;
				}
				exit_tag = 6U;
			} else {
				/* Unmask block skipped: the mask is left as it
				 * stands. Reachable only with EVT_OWN=1. */
				exit_tag = 7U;
			}
			break;
		}

		/*
		 * Backstop: sem timed out and the ring still has events.
		 * Drain on the next loop pass even when the interrupt mask
		 * is already clear. A lost wakeup in that state used to be
		 * ignored, and the controller then stopped posting.
		 */
#if defined(CONFIG_UDC_DWC3_EVENT_BACKSTOP)
		isr_snap = udc_dwc3_evt_isr_n;
		ret = k_sem_take(&priv->evt_sem,
				 udc_dwc3_evt_fast ? K_MSEC(2) : K_MSEC(100));
		if (ret == -EAGAIN && !udc_dwc3_engine_evt_own() &&
		    sys_read32(base + UDC_DWC3_GEVNTCOUNT(0)) > 0U) {
			/*
			 * exit = which loop exit ran (1,3..7 above). isr = ISR
			 * entries during the timeout: the ISR sets the mask and
			 * always gives the sem next to it, so isr=0 with the
			 * mask set means this driver did not set it.
			 */
			LOG_WRN("event ring serviced by timeout backstop "
				"(lost wakeup%s) exit=%u isr=%u evc=%u",
				(sys_read32(base + UDC_DWC3_GEVNTSIZ(0)) &
				 UDC_DWC3_GEVNTSIZ_EVNTINTRPTMASK) ? "" : ", mask clear",
				exit_tag, udc_dwc3_evt_isr_n - isr_snap,
				sys_read32(base + UDC_DWC3_GEVNTCOUNT(0)));
		}
#else
		ret = k_sem_take(&priv->evt_sem, K_FOREVER);
#endif
		ARG_UNUSED(ret);
	}
}

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
/*
 * rs17b: release the ACM/RAW IN ring park from the ISR, on the hardware
 * completion DEPEVT (XferComplete/XferInProgress on phys 5 = 0x82 or
 * phys 9 = 0x84), instead of waiting for the event thread to reach the
 * engine completion (mode 1, ~1.7 ms, 2 ms backstop jitter). By the time
 * the core posts that event the TRB has been fetched and sent, so the
 * lost-doorbell hazard the park guards is over. Every park that lasts
 * longer than the manager's input buffering costs a frame (rs16c), so
 * the shorter the park the more of them fall under that threshold.
 * Peek only: the thread still consumes the events. Knob udc_dwc3_ring_rel_isr.
 */
uint32_t udc_dwc3_ring_rel_isr = 0U; /* rs17f: OFF, same reason as ring_sync_us (DEPEVT = data fetched, not sent). */
uint32_t udc_dwc3_ring_rel_isr_n;

__attribute__((noinline, section(".text")))
static void udc_dwc3_isr_ring_rel(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t n, idx;

	if (udc_dwc3_ring_rel_isr == 0U || udc_dwc3_engine_evt_own()) {
		return;
	}
	n = sys_read32(base + UDC_DWC3_GEVNTCOUNT(0)) / sizeof(uint32_t);
	if (n > 16U) {
		n = 16U;
	}
	idx = priv->evt_next;
	while (n-- != 0U) {
		const uint32_t raw = cfg->evt_buf[idx];
		const uint32_t evt = raw & UDC_DWC3_EVT_MASK;

		if (evt == UDC_DWC3_DEPEVT_XFERCOMPLETE(5) ||
		    evt == UDC_DWC3_DEPEVT_XFERINPROGRESS(5)) {
			udc_dwc3_in_vid_rel(0x82U);
			udc_dwc3_ring_rel_isr_n++;
		} else if (evt == UDC_DWC3_DEPEVT_XFERCOMPLETE(9) ||
			   evt == UDC_DWC3_DEPEVT_XFERINPROGRESS(9)) {
			udc_dwc3_in_vid_rel(0x84U);
			udc_dwc3_ring_rel_isr_n++;
		}
		idx = (idx + 1U) % CONFIG_UDC_DWC3_EVENTS_NUM;
	}
}
#endif

__ramfunc static void udc_dwc3_irq_handler(void *const ptr)
{
	const struct device *const dev = ptr;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
	udc_dwc3_isr_ring_rel(dev);
#endif

#if !defined(CONFIG_UDC_DWC3_RTL_DOORBELL)
	/*
	 * IEBM fast lane: consume video DEPEVTs at the head of the ring here,
	 * retire + refill + UpdateXfer, and only wake the thread for the rest.
	 * Stops at the first non-video event so ordering is preserved.
	 */
	/*
	 * Guarded on EVT_OWN. This loop reads cfg->evt_buf[priv->evt_next] and
	 * acks GEVNTCOUNT itself. With EVT_OWN=1 EventDrain is doing exactly
	 * the same thing in the fabric, so without this guard both own the
	 * ring at once: every event gets acked twice, GEVNTCOUNT stops
	 * agreeing with what is actually in the ring, and the DEVT/EP0 events
	 * the fabric forwards over FWD are consumed twice or lost.
	 *
	 * That is the real mechanism behind the zephyr_closed1 stall - EP0
	 * dead, -71 then -110 every 5.12 s, console silent, no EVT_OVF. The
	 * earlier explanation (ENG_CTRL=0 taking EVT_OWN away at STREAMOFF)
	 * was wrong: "engine: ENABLE=0" appears in none of the soak logs, so
	 * udc_dwc3_engine_disable() never runs and there is no handoff edge to
	 * mishandle. The race needs no transition at all.
	 *
	 * The thread's own drain loop already breaks on this condition; the
	 * ISR fast lane did not.
	 */
	if (iebm_fast.ep != NULL && !udc_dwc3_engine_evt_own()) {
		const struct udc_dwc3_config *const cfg = dev->config;
		const uint32_t epn = (uint32_t)iebm_fast.ep->epn;
		uint32_t n = 0U;
		uint32_t stole = 0U;

		while (sys_read32(base + UDC_DWC3_GEVNTCOUNT(0)) > 0U) {
			const uint32_t evt_raw = cfg->evt_buf[priv->evt_next];
			const uint32_t evt = evt_raw & UDC_DWC3_EVT_MASK;

			if (evt != UDC_DWC3_DEPEVT_XFERINPROGRESS(epn) &&
			    evt != UDC_DWC3_DEPEVT_XFERCOMPLETE(epn) &&
			    evt != UDC_DWC3_DEPEVT_XFERNOTREADY(epn)) {
				/* Lift ACM/EP0/DEVT off the HW ring so a
				 * video flood cannot overwrite it.
				 */
				if (!iebm_swq_put(evt_raw)) {
					break;
				}
				stole++;
			} else {
				n++;
			}
			/* Keep the thread drain's slot stamp invariant. */
			cfg->evt_buf[priv->evt_next] = UDC_DWC3_EVT_SLOT_STAMP;
			sys_write32(sizeof(uint32_t), base + UDC_DWC3_GEVNTCOUNT(0));
			udc_dwc3_ring_inc(&priv->evt_next, CONFIG_UDC_DWC3_EVENTS_NUM);
			udc_dwc3_evt_trace_add(evt_raw, true);
		}
		if (n != 0U) {
			iebm_fast.isr_evts += n;
			iebm_fast.isr_calls++;
			(void)udc_dwc3_iebm_fast_service(dev);
		}
		if (stole != 0U) {
			k_sem_give(&priv->evt_sem);
		}
		if (sys_read32(base + UDC_DWC3_GEVNTCOUNT(0)) == 0U) {
			return;
		}
	}
#endif

	/*
	 * Mask event interrupts and wake the dedicated bottom-half thread.
	 * udc_setup_received() (and other UDC helpers) take the UDC mutex and
	 * must not run in ISR context. A dedicated high-priority thread is
	 * used instead of the system workqueue so large control transfers are
	 * not delayed.
	 */
	if (!udc_dwc3_engine_evt_own()) {
		sys_set_bits(base + UDC_DWC3_GEVNTSIZ(0), UDC_DWC3_GEVNTSIZ_EVNTINTRPTMASK);
	}
	udc_dwc3_evt_isr_n++;
	k_sem_give(&priv->evt_sem);
}

/*
 * UDC API
 *
 * Interface called by Zehpyr from the upper levels of abstractions.
 */

static int udc_dwc3_ep_enqueue(const struct device *const dev,
			       struct udc_ep_config *const ep_cfg,
			       struct net_buf *const buf)
{
	struct udc_dwc3_ep_data *const ep_data = CONTAINER_OF(ep_cfg, struct udc_dwc3_ep_data, cfg);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	if (udc_dwc3_ep_refuse_if_hw_owned(ep_data, "enqueue")) {
		return -EBUSY;
	}

	udc_buf_put(ep_cfg, buf);

	switch (ep_cfg->addr) {
	case USB_CONTROL_EP_IN:
	case USB_CONTROL_EP_OUT:
		udc_dwc3_next_ctrl(dev, ep_data);
		break;
	default:
		/* Process this buffer along with other waiting */
		if (sys_read32(base + UDC_DWC3_DCTL) & UDC_DWC3_DCTL_RUNSTOP) {
			LOG_DBG("submitting to EP 0x%02x", ep_cfg->addr);
			k_work_submit(&ep_data->work);
		}
	}

	return 0;
}

static int udc_dwc3_ep_dequeue(const struct device *const dev,
			       struct udc_ep_config *const ep_cfg)
{
	struct udc_dwc3_ep_data *const ep_data = CONTAINER_OF(ep_cfg, struct udc_dwc3_ep_data, cfg);

	if (udc_dwc3_engine_owns(ep_data->cfg.addr)) {
		(void)udc_dwc3_engine_cmd(ep_data->cfg.addr, USB_ENGINE_DESC_CTRL_END);
		udc_ep_cancel_queued(dev, ep_cfg);
		udc_ep_set_busy(ep_cfg, false);
		return 0;
	}

	if (ep_data->hw_owned) {
		/* Class-level teardown of a live video EP: take it back cleanly */
		udc_dwc3_hw_owned_revoke(dev, ep_data, "dequeue", true);
		udc_dwc3_hw_owned_rearm(dev, ep_data);
		udc_ep_cancel_queued(dev, ep_cfg);
		udc_ep_set_busy(ep_cfg, false);
		return 0;
	}

	/* ep_disable may already have ended the transfer (usbd_ep_disable order) */
	if (ep_data->xfer_active) {
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
	}
	udc_dwc3_ring_flush(dev, ep_data);

	udc_ep_cancel_queued(dev, ep_cfg);
	udc_ep_set_busy(ep_cfg, false);

	return 0;
}

static int udc_dwc3_ep_disable(const struct device *const dev,
			       struct udc_ep_config *const ep_cfg)
{
	struct udc_dwc3_ep_data *const ep_data = CONTAINER_OF(ep_cfg, struct udc_dwc3_ep_data, cfg);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	/* SET_CONFIGURATION(0) / reset path: the RTL loses the endpoint too */
	udc_dwc3_hw_owned_revoke(dev, ep_data, "ep-disable", true);

	/*
	 * Release the transfer resource here (Linux __dwc3_gadget_ep_disable →
	 * dwc3_stop_active_transfer) rather than relying on the caller to
	 * follow up with dequeue. uvcvideo's SET_INTERFACE(alt 0) at probe
	 * disables and re-enables 0x83, so an enable must never stack a second
	 * StartXfer on a still-live resource.
	 */
	if (ep_data->xfer_active && ep_data->xferrscidx != 0U &&
	    (sys_read32(base + UDC_DWC3_DCTL) & UDC_DWC3_DCTL_RUNSTOP) != 0U) {
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
		DWC3_TRACE("dwc3: ep_disable 0x%02x EndXfer\n", ep_data->cfg.addr);
	}
	ep_data->xfer_active = false;
	ep_data->xferrscidx = 0;
	udc_dwc3_ring_flush(dev, ep_data);

	sys_clear_bit(base + UDC_DWC3_DALEPENA, ep_data->epn);

	return 0;
}

static int udc_dwc3_ep_set_halt(const struct device *const dev,
				struct udc_ep_config *const ep_cfg)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_ep_data *ep_data = CONTAINER_OF(ep_cfg, struct udc_dwc3_ep_data, cfg);

	/* TODO: empty the buffers from the queue */

	switch (ep_data->cfg.addr) {
	case USB_CONTROL_EP_IN:
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
		/* The datasheet says to only set stall the OUT direction */
		ep_data = &cfg->ep_data_out[0];
		__fallthrough;
	case USB_CONTROL_EP_OUT:
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
		udc_dwc3_depcmd_set_stall(dev, ep_data);
		break;
	default:
		if (ep_data->hw_owned) {
			DWC3_TRACE("dwc3: ep 0x%02x set-halt ignored (keep RTL)\n",
			       ep_data->cfg.addr);
			return 0;
		}
		if (udc_dwc3_ep_refuse_if_hw_owned(ep_data, "SetHalt")) {
			return -EBUSY;
		}
		udc_dwc3_depcmd_end_xfer(dev, ep_data, UDC_DWC3_DEPCMD_HIPRI_FORCERM);
		udc_dwc3_depcmd_set_stall(dev, ep_data);
		ep_data->cfg.stat.halted = true;
	}

	return 0;
}

static int udc_dwc3_ep_clear_halt(const struct device *const dev,
				  struct udc_ep_config *const ep_cfg)
{
	struct udc_dwc3_ep_data *const ep_data = CONTAINER_OF(ep_cfg, struct udc_dwc3_ep_data, cfg);

	__ASSERT_NO_MSG(ep_data->cfg.addr != USB_CONTROL_EP_OUT);
	__ASSERT_NO_MSG(ep_data->cfg.addr != USB_CONTROL_EP_IN);

	if (ep_data->hw_owned) {
		/*
		 * Bulk video is RTL-owned. Windows ResetPipe
		 * (CLEAR_FEATURE HALT) at STREAMON and at close; Linux
		 * only does it at close. Either way, rewind SeqNum with
		 * DEPCSTALL and leave Soft-IP in charge. Revoking here
		 * is what made Windows enum-OK / stream-fail: the host
		 * SeqNum goes to 0 and then every burst is dropped.
		 */
		udc_dwc3_depcmd(dev, UDC_DWC3_DEPCMD(ep_data->epn),
				UDC_DWC3_DEPCMD_DEPCSTALL);
		DWC3_TRACE("dwc3: ep 0x%02x pipe reset: SeqNum cleared, RTL kept\n",
		       ep_data->cfg.addr);
		ep_data->cfg.stat.halted = false;
		return 0;
	}

	udc_dwc3_depcmd_clear_stall(dev, ep_data);
	ep_data->cfg.stat.halted = false;

	return 0;
}

static int udc_dwc3_set_address(const struct device *const dev, const uint8_t addr)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t reg;

	LOG_INF("Setting address to %u", addr);

	/* Configure the new address */
	reg = sys_read32(base + UDC_DWC3_DCFG);
	reg &= ~UDC_DWC3_DCFG_DEVADDR_MASK;
	reg |= FIELD_PREP(UDC_DWC3_DCFG_DEVADDR_MASK, addr);
	sys_write32(reg, base + UDC_DWC3_DCFG);

	/* Re-apply the same endpoint configuration */
	udc_dwc3_depcmd_ep_config(dev, &cfg->ep_data_in[0]);
	udc_dwc3_depcmd_ep_config(dev, &cfg->ep_data_out[0]);

	return 0;
}

static enum udc_bus_speed udc_dwc3_device_speed(const struct device *const dev)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	switch (sys_read32(base + UDC_DWC3_DSTS) & UDC_DWC3_DSTS_CONNECTSPD_MASK) {
	case UDC_DWC3_DSTS_CONNECTSPD_FS:
		return UDC_BUS_SPEED_FS;
	case UDC_DWC3_DSTS_CONNECTSPD_HS:
		return UDC_BUS_SPEED_HS;
	case UDC_DWC3_DSTS_CONNECTSPD_SS:
		return UDC_BUS_SPEED_SS;
	}

	LOG_ERR("Unknown device speed");

	return 0;
}

static int udc_dwc3_ep_enable(const struct device *const dev,
			      struct udc_ep_config *const ep_cfg);

/*
 * Re-init after udc_dwc3_disable() (bulk IN wedge). Same path as boot:
 * DCTL.CSFTRST, global/FIFO/event-buffer/DCFG setup, DEPSTARTCFG(0),
 * EP0 config. Runs under usbd_enable()'s k_sched_lock(), so the event
 * thread cannot interleave with the ring reset. The USB stack returns
 * the SETUP buffer on -ECONNRESET and enqueues it again after we return,
 * i.e. after RUN_STOP is set, like the first enable.
 */
UDC_DWC3_XIP static void udc_dwc3_core_reinit(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	printk("dwc3: REINIT DSTS=0x%08x DCTL=0x%08x evt_next=%u\n",
	       sys_read32(base + UDC_DWC3_DSTS), sys_read32(base + UDC_DWC3_DCTL),
	       priv->evt_next);

	udc_dwc3_on_soft_reset(dev);
	priv->evt_next = 0U;

	priv->ep0_setup_pending = false;
	priv->ep0_status_nrd = false;
	priv->ep0_data_inflight = false;
	priv->ep0_data_dir = 0U;
	udc_dwc3_ep0_flush_pending(dev, -ECONNRESET);

	(void)udc_dwc3_ep_enable(dev, &cfg->ep_data_out[0].cfg);
	(void)udc_dwc3_ep_enable(dev, &cfg->ep_data_in[0].cfg);

	printk("dwc3: REINIT done DSTS=0x%08x DALEPENA=0x%08x\n",
	       sys_read32(base + UDC_DWC3_DSTS), sys_read32(base + UDC_DWC3_DALEPENA));
}

static int udc_dwc3_enable(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	int ret;

	LOG_DBG("Enabling DWC3 driver");

	ret = udc_dwc3_quirk_enable(dev);
	if (ret != 0) {
		return ret;
	}

	if (priv->core_reinit) {
		priv->core_reinit = false;
		udc_dwc3_core_reinit(dev);
	}

	/* Enable the DWC3 events */
	sys_set_bits(base + UDC_DWC3_DCTL, UDC_DWC3_DCTL_RUNSTOP);
	/* Keep U1/U2 off. BOS still advertises LPM; SET_FEATURE is ACKed
	 * in software but the core must not INIT/ACCEPT U1/U2.
	 */
	udc_dwc3_disable_u1u2(dev);

	/* Enable the IRQ (for now, just schedule a first work queue job) */
	cfg->irq_enable_func();

	return 0;
}

void udc_dwc3_disable_u1u2(const struct device *const dev)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	const uint32_t mask = UDC_DWC3_DCTL_INITU1ENA | UDC_DWC3_DCTL_ACCEPTU1ENA |
			      UDC_DWC3_DCTL_INITU2ENA | UDC_DWC3_DCTL_ACCEPTU2ENA;

	sys_clear_bits(base + UDC_DWC3_DCTL, mask);
}

static int64_t udc_dwc3_video_grace_until;

void udc_dwc3_video_pipe_reset_grace(uint32_t ms)
{
	udc_dwc3_video_grace_until = k_uptime_get() + (int64_t)ms;
}

bool udc_dwc3_video_pipe_reset_pending(void)
{
	return k_uptime_get() < udc_dwc3_video_grace_until;
}

/* Stop the RTL (same as a bus reset), RUN_STOP 1->0, then poll
 * DSTS.DEVCTRLHLT as the databook asks. A wedged core may never halt;
 * that is diagnostic only, the next enable resets the core regardless. */
UDC_DWC3_XIP static void udc_dwc3_disable_quiesce(const struct device *const dev)
{
	struct udc_dwc3_data *const priv = udc_get_private(dev);
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	uint32_t spins = 0U;

	udc_dwc3_hw_owned_revoke_all(dev, "udc-disable");
	udc_dwc3_engine_disable();
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
	udc_dwc3_in_vid_rel(0x82U);
	udc_dwc3_in_vid_rel(0x84U);
#endif

	sys_clear_bits(base + UDC_DWC3_DCTL, UDC_DWC3_DCTL_RUNSTOP);

	while ((sys_read32(base + UDC_DWC3_DSTS) & UDC_DWC3_DSTS_DEVCTRLHLT) == 0U) {
		if (++spins > 200U) {
			break;
		}
		k_sleep(K_MSEC(1));
	}
	printk("dwc3: DISABLE halted=%u after %u ms DSTS=0x%08x\n",
	       (sys_read32(base + UDC_DWC3_DSTS) & UDC_DWC3_DSTS_DEVCTRLHLT) != 0U,
	       spins, sys_read32(base + UDC_DWC3_DSTS));

	priv->core_reinit = true;
}

static int udc_dwc3_disable(const struct device *const dev)
{
	LOG_DBG("Disabling DWC3 driver");

	udc_dwc3_evt_fast = false;
	udc_dwc3_disable_quiesce(dev);

	return 0;
}

/*
 * Hardware Init
 *
 * Prepare the driver and the hardware to being used.
 * This goes through register configuration and register commands.
 */

static int udc_dwc3_ep_enable(const struct device *const dev,
			      struct udc_ep_config *const ep_cfg)
{
	struct udc_dwc3_ep_data *const ep_data = (struct udc_dwc3_ep_data *)ep_cfg;
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);

	LOG_DBG("%s 0x%02x", __func__, ep_data->cfg.addr);

	/* Never re-enable over a live handoff (missed STREAMOFF / reset) */
	udc_dwc3_hw_owned_revoke(dev, ep_data, "ep-enable", false);

	memset(ep_data->trb_buf, 0, sizeof(*ep_data->trb_buf) * CONFIG_UDC_DWC3_TRB_NUM);

	/*
	 * Allocate the non-control transfer resource pool before configuring
	 * the first endpoint that needs it. DEPSTARTCFG reassigns the whole
	 * pool, so this runs once per configuration.
	 */
	if (USB_EP_GET_IDX(ep_data->cfg.addr) > 0 &&
	    !DEV_DATA(dev)->startcfg_nonctrl_done) {
		const struct udc_dwc3_config *const cfg = dev->config;

		DEV_DATA(dev)->startcfg_nonctrl_done = true;
		udc_dwc3_depcmd_start_config(dev, &cfg->ep_data_out[0], 2U);
		/* Fresh pool: every non-control endpoint must allocate again */
		for (int epn = 1; epn < cfg->num_in_eps; epn++) {
			cfg->ep_data_in[epn].xfer_rsc_allocated = false;
		}
		for (int epn = 1; epn < cfg->num_out_eps; epn++) {
			cfg->ep_data_out[epn].xfer_rsc_allocated = false;
		}
		DWC3_TRACE("dwc3: DEPSTARTCFG non-control pool (first ep=0x%02x)\n",
		       ep_data->cfg.addr);
	}

	udc_dwc3_depcmd_ep_config(dev, ep_data);

	/*
	 * One transfer resource per endpoint per DEPSTARTCFG round. A re-enable
	 * without a bus reset keeps the resource (and xferrscidx) it already has.
	 */
	if (USB_EP_GET_IDX(ep_data->cfg.addr) == 0 || !ep_data->xfer_rsc_allocated) {
		udc_dwc3_depcmd_ep_xfer_config(dev, ep_data);
		ep_data->xfer_rsc_allocated = true;
	}

	if (USB_EP_GET_IDX(ep_data->cfg.addr) > 0) {
		udc_dwc3_trb_norm_init(dev, ep_data);
		if (ep_data->xfer_active) {
			DWC3_TRACE("dwc3: ep_enable 0x%02x StartXfer xferrscidx=0x%x\n",
			       ep_data->cfg.addr, ep_data->xferrscidx);
		}
	}

	/*
	 * lattice_usb23_isoc_arm() is exported for the class stack but nothing
	 * in the west tree ever calls it, so udc_dwc3_isoc_arm stayed all-zero
	 * and every consumer bailed on its own guard: isoc_restart on
	 * softip == 0 (silently - which is why five soaks logged zero
	 * "isoc restart" lines), on_isoc_xfer_not_ready on ep_addr != 0x85,
	 * in_restart_video through isoc_restart, isoc_yield_begin on
	 * softip_base == 0 (y=0/1591/0/0 at the iteration-45 wedge: 1591
	 * rejections at the first gate, rej_hwo never even reached), and
	 * udc_dwc3_isoc_arm_hold() on base == 0 - so armHold, the whole reason
	 * chn82arm exists, has never been written by firmware.
	 *
	 * Publish the endpoint and the Soft-IP base here so those paths become
	 * reachable. pending stays false on purpose: lattice_usb23_isoc_arm()
	 * also drops Soft-IP ENABLE, re-rings the doorbell and waits up to
	 * 110 ms for HWO, and the first STREAMON bring-up must stay unchanged.
	 */
	if (USB_EP_DIR_IS_IN(ep_data->cfg.addr) &&
	    (ep_data->cfg.attributes & USB_EP_TRANSFER_TYPE_MASK) == USB_EP_TYPE_ISO &&
	    (CONFIG_UDC_DWC3_HW_IN_EP_MASK &
	     BIT(USB_EP_GET_IDX(ep_data->cfg.addr))) != 0U) {
#if defined(CONFIG_UDC_DWC3_USB_ENGINE)
		/* UDC_DWC3_IN_HOLD_BASE is only declared on the engine path. */
		udc_dwc3_isoc_arm.softip_base = UDC_DWC3_IN_HOLD_BASE;
#endif
		udc_dwc3_isoc_arm.ep_addr = ep_data->cfg.addr;
		printk("dwc3: isoc arm ep=0x%02x softip=0x%08x pending=%u yield_en=%u\n",
		       ep_data->cfg.addr, (uint32_t)udc_dwc3_isoc_arm.softip_base,
		       udc_dwc3_isoc_arm.pending ? 1U : 0U, udc_dwc3_isoc_yield_en);
	}

	/* Starting from here, the endpoint can be used */
	sys_set_bits(base + UDC_DWC3_DALEPENA, UDC_DWC3_DALEPENA_USBACTEP(ep_data->epn));

	/* Walk through the list of buffer to enqueue we might have blocked */
	if (USB_EP_GET_IDX(ep_data->cfg.addr) > 0) {
		k_work_submit(&ep_data->work);
	}

	return 0;
}

/*
 * Prepare and configure most of the parts, if the controller has a way
 * of detecting VBUS activity it should be enabled here.
 * Only udc_dwc3_enable() makes device visible to the host.
 */
static int udc_dwc3_init(const struct device *const dev)
{
	const mm_reg_t base = DEVICE_MMIO_NAMED_GET(dev, base);
	int ret;

	LOG_DBG("Initializing the DWC3 core");

	ret = udc_dwc3_quirk_init(dev);
	if (ret != 0) {
		return ret;
	}

	printk("dwc3: pre-reset GCTL=0x%08x GUSB3PIPECTL=0x%08x GUSB2PHYCFG=0x%08x GHWPARAMS7=0x%08x\n",
	       sys_read32(base + UDC_DWC3_GCTL), sys_read32(base + UDC_DWC3_GUSB3PIPECTL),
	       sys_read32(base + UDC_DWC3_GUSB2PHYCFG), sys_read32(base + UDC_DWC3_GHWPARAMS7));

#if CONFIG_UDC_DWC3_SKIP_GCTL_SOFTRESET
	/*
	 * TinyCLUNX Lattice USB23: GCTL.CORESOFTRESET / PHYSOFTRST make
	 * GHWPARAMS7 read 0 and SuperSpeed enum dies. Skip both;
	 * udc_dwc3_on_soft_reset() still does DCTL.CSFTRST.
	 */
	printk("dwc3: skip GCTL/PHY softrst (GHWPARAMS7=0x%08x GCTL=0x%08x)\n",
	       sys_read32(base + UDC_DWC3_GHWPARAMS7),
	       sys_read32(base + UDC_DWC3_GCTL));
#else
	/*
	 * Documented Synopsys sequence — required on FLIR UAB hybrid_cmdact.
	 *
	 * Soon after power-on the core can come out of this reset dead:
	 * GHWPARAMS7 reads 0, register writes do not stick, every DEPCMD
	 * returns 0 and the host gets no answer to SET_ADDRESS (-71). The
	 * register read back correctly before the reset, so check it after and
	 * repeat the reset until it does again.
	 */
	{
		const uint32_t hwp7 = sys_read32(base + UDC_DWC3_GHWPARAMS7);
		uint32_t tries = 0U;

		do {
			sys_set_bits(base + UDC_DWC3_GCTL, UDC_DWC3_GCTL_CORESOFTRESET);
			sys_set_bits(base + UDC_DWC3_GUSB3PIPECTL,
				     UDC_DWC3_GUSB3PIPECTL_PHYSOFTRST);
			sys_set_bits(base + UDC_DWC3_GUSB2PHYCFG,
				     UDC_DWC3_GUSB2PHYCFG_PHYSOFTRST);
			k_sleep(K_USEC(100));
			sys_clear_bits(base + UDC_DWC3_GUSB3PIPECTL,
				       UDC_DWC3_GUSB3PIPECTL_PHYSOFTRST);
			sys_clear_bits(base + UDC_DWC3_GUSB2PHYCFG,
				       UDC_DWC3_GUSB2PHYCFG_PHYSOFTRST);
			sys_clear_bits(base + UDC_DWC3_GCTL, UDC_DWC3_GCTL_CORESOFTRESET);
			tries++;
			if (hwp7 == 0U ||
			    sys_read32(base + UDC_DWC3_GHWPARAMS7) == hwp7) {
				break;
			}
			k_sleep(K_MSEC(100));
		} while (sys_read32(base + UDC_DWC3_GHWPARAMS7) != hwp7 && tries < 100U);
		printk("dwc3: GCTL/PHY softrst done GCTL=0x%08x GHWPARAMS7=0x%08x tries=%u t=%ums\n",
		       sys_read32(base + UDC_DWC3_GCTL),
		       sys_read32(base + UDC_DWC3_GHWPARAMS7), tries, k_uptime_get_32());
	}
#endif

	/* The USB core was reset, configure it as documented */
	udc_dwc3_on_soft_reset(dev);
	/* Configure the control OUT endpoint */
	ret = udc_ep_enable_internal(dev, USB_CONTROL_EP_OUT, USB_EP_TYPE_CONTROL, 512, 0);
	if (ret != 0) {
		LOG_ERR("could not enable control OUT ep");
		return ret;
	}
	LOG_DBG("Here %d", __LINE__);
	/* Configure the control IN endpoint */
	ret = udc_ep_enable_internal(dev, USB_CONTROL_EP_IN, USB_EP_TYPE_CONTROL, 512, 0);
	if (ret != 0) {
		LOG_ERR("could not enable control IN ep");
		return ret;
	}

	LOG_INF("Event buffer is %u bytes", sys_read32(base + UDC_DWC3_GEVNTSIZ(0)));

	return 0;
}

static const struct udc_api udc_dwc3_api = {
	.lock = udc_dwc3_lock,
	.unlock = udc_dwc3_unlock,
	.device_speed = udc_dwc3_device_speed,
	.init = udc_dwc3_init,
	.enable = udc_dwc3_enable,
	.disable = udc_dwc3_disable,
	.shutdown = udc_dwc3_shutdown,
	.set_address = udc_dwc3_set_address,
	.ep_enable = udc_dwc3_ep_enable,
	.ep_disable = udc_dwc3_ep_disable,
	.ep_set_halt = udc_dwc3_ep_set_halt,
	.ep_clear_halt = udc_dwc3_ep_clear_halt,
	.ep_enqueue = udc_dwc3_ep_enqueue,
	.ep_dequeue = udc_dwc3_ep_dequeue,
};

static void udc_dwc3_ep_worker(struct k_work *const work)
{
	struct udc_dwc3_ep_data *const ep_data = CONTAINER_OF(work, struct udc_dwc3_ep_data, work);
	const struct device *const dev = ep_data->dev;
	struct net_buf *buf;
	int ret;

	LOG_DBG("checking for pending transfers for EP 0x%02x", ep_data->cfg.addr);

	if (ep_data->cfg.stat.halted) {
		if (ep_data->cfg.addr == 0x85) {
			DWC3_TRACE("dwc3: 0x85 worker skip halted\n");
		}
		LOG_DBG("endpoint is halted, not processing buffers");
		return;
	}

	while ((buf = udc_buf_peek(&ep_data->cfg)) != NULL) {
		LOG_INF("Processing buffer %p from queue", (void *)buf);

		ret = udc_dwc3_trb_bulk(dev, ep_data, buf);
		if (ret != 0) {
			LOG_DBG("abort: No more room for buffer");
			break;
		}

		LOG_DBG("success: Buffer enqueued");

		udc_buf_get(&ep_data->cfg);
	}
}

/*
 * Initialize the controller and endpoints capabilities,
 * register endpoint structures, no hardware I/O yet.
 */
static int udc_dwc3_driver_preinit(const struct device *const dev)
{
	const struct udc_dwc3_config *const cfg = dev->config;
	struct udc_data *const data = dev->data;
	struct udc_dwc3_ep_data *ep_data;
	uint16_t mps = 0;
	int ret;

	ret = udc_dwc3_quirk_preinit(dev);
	if (ret != 0) {
		return ret;
	}

	DEVICE_MMIO_NAMED_MAP(dev, base, K_MEM_CACHE_NONE);

	k_mutex_init(&data->mutex);
	k_sem_init(&DEV_DATA(dev)->evt_sem, 0, K_SEM_MAX_LIMIT);
	k_thread_create(&DEV_DATA(dev)->evt_thread, DEV_DATA(dev)->evt_stack,
			CONFIG_UDC_DWC3_THREAD_STACK_SIZE,
			udc_dwc3_evt_thread, (void *)dev, NULL, NULL,
			K_PRIO_COOP(CONFIG_UDC_DWC3_THREAD_PRIORITY), 0, K_NO_WAIT);
	k_thread_name_set(&DEV_DATA(dev)->evt_thread, "udc_dwc3");

	data->caps.rwup = false;
	data->caps.addr_before_status = true;

	switch (cfg->maximum_speed_idx) {
	case UDC_DWC3_SPEED_IDX_SUPER_SPEED:
		LOG_DBG("UDC_DWC3_SPEED_IDX_SUPER_SPEED");
		data->caps.mps0 = UDC_MPS0_512;
		data->caps.hs = true;
		data->caps.ss = true;
		mps = 1024;
		break;
	case UDC_DWC3_SPEED_IDX_HIGH_SPEED:
		LOG_DBG("UDC_DWC3_SPEED_IDX_HIGH_SPEED");
		data->caps.mps0 = UDC_MPS0_64;
		data->caps.hs = true;
		mps = 1024;
		break;
	case UDC_DWC3_SPEED_IDX_FULL_SPEED:
		LOG_DBG("UDC_DWC3_SPEED_IDX_FULL_SPEED");
		data->caps.mps0 = UDC_MPS0_64;
		mps = 64;
		break;
	default:
		LOG_ERR("Speed %d not supported", cfg->maximum_speed_idx);
		return -ENOTSUP;
	}

	/* Control IN endpoint */

	ep_data = &cfg->ep_data_in[0];
	ep_data->dev = dev;
	ep_data->cfg.addr = USB_CONTROL_EP_IN;
	ep_data->cfg.caps.in = 1;
	ep_data->cfg.caps.control = 1;
	ep_data->cfg.caps.mps = mps;
	ep_data->trb_buf = cfg->trb_buf_in[0];
	ep_data->epn = 1;

	ret = udc_register_ep(dev, &ep_data->cfg);
	if (ret != 0) {
		LOG_ERR("Failed to register endpoint");
		return ret;
	}

	/* Control OUT endpoint */

	ep_data = &cfg->ep_data_out[0];
	ep_data->dev = dev;
	ep_data->cfg.addr = USB_CONTROL_EP_OUT;
	ep_data->cfg.caps.out = 1;
	ep_data->cfg.caps.control = 1;
	ep_data->cfg.caps.mps = mps;
	ep_data->trb_buf = cfg->trb_buf_out[0];
	ep_data->epn = 0;

	ret = udc_register_ep(dev, &ep_data->cfg);
	if (ret != 0) {
		LOG_ERR("Failed to register endpoint");
		return ret;
	}

	/* Normal IN endpoints */
	for (int i = 1; i < cfg->num_in_eps; i++) {
		LOG_DBG("Preinit endpoint 0x%02x", USB_EP_DIR_IN | i);

		ep_data = &cfg->ep_data_in[i];
		k_work_init(&ep_data->work, udc_dwc3_ep_worker);

		ep_data->dev = dev;
		ep_data->cfg.addr = USB_EP_DIR_IN | i;
		ep_data->cfg.caps.in = true;
		ep_data->cfg.caps.bulk = true;
		ep_data->cfg.caps.interrupt = true;
		ep_data->cfg.caps.iso = true;
		ep_data->cfg.caps.mps = mps;
		ep_data->trb_buf = cfg->trb_buf_in[i];
		ep_data->epn = (i << 1) | 1;

		ret = udc_register_ep(dev, &ep_data->cfg);
		if (ret != 0) {
			LOG_ERR("Failed to register endpoint");
			return ret;
		}
	}

	/* Normal OUT endpoints */
	for (int i = 1; i < cfg->num_out_eps; i++) {
		LOG_DBG("Preinit endpoint 0x%02x", USB_EP_DIR_OUT | i);

		ep_data = &cfg->ep_data_out[i];
		k_work_init(&ep_data->work, udc_dwc3_ep_worker);

		ep_data->dev = dev;
		ep_data->cfg.addr = USB_EP_DIR_OUT | i;
		ep_data->cfg.caps.out = true;
		ep_data->cfg.caps.bulk = true;
		ep_data->cfg.caps.interrupt = true;
		ep_data->cfg.caps.iso = true;
		ep_data->cfg.caps.mps = mps;
		ep_data->trb_buf = cfg->trb_buf_out[i];
		ep_data->epn = (i << 1) | 0;

		ret = udc_register_ep(dev, &ep_data->cfg);
		if (ret != 0) {
			LOG_ERR("Failed to register endpoint");
			return ret;
		}
	}

	return 0;
}

#define UDC_DWC3_DEVICE_DEFINE(n)						\
	UDC_DWC3_QUIRK_DEFINE(n);						\
										\
	static void udc_dwc3_irq_enable_func_##n(void)				\
	{									\
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority),		\
			    udc_dwc3_irq_handler, DEVICE_DT_INST_GET(n), 0);	\
		irq_enable(DT_INST_IRQN(n));					\
	}									\
										\
	static void udc_dwc3_irq_disable_func_##n(void)				\
	{									\
		irq_disable(DT_INST_IRQN(n));					\
	}									\
										\
	static __nocache uint32_t udc_dwc3_dma_evt_buf_##n			\
		[CONFIG_UDC_DWC3_EVENTS_NUM]					\
		__aligned(16);							\
										\
	static __nocache struct udc_dwc3_trb udc_dwc3_dma_trb_i##n		\
		[DT_INST_PROP(n, num_in_endpoints)][CONFIG_UDC_DWC3_TRB_NUM]	\
		__aligned(16);							\
										\
	static __nocache struct udc_dwc3_trb udc_dwc3_dma_trb_o##n		\
		[DT_INST_PROP(n, num_out_endpoints)][CONFIG_UDC_DWC3_TRB_NUM]	\
		__aligned(16);							\
										\
	static struct udc_dwc3_ep_data udc_dwc3_ep_data_i##n			\
		[DT_INST_PROP(n, num_in_endpoints)];				\
										\
	static struct udc_dwc3_ep_data udc_dwc3_ep_data_o##n			\
		[DT_INST_PROP(n, num_out_endpoints)];				\
										\
	static const struct udc_dwc3_config udc_dwc3_config_##n = {		\
		DEVICE_MMIO_NAMED_ROM_INIT_BY_NAME(base, DT_DRV_INST(n)),	\
		.quirk_data = &udc_dwc3_quirk_data_##n,				\
		.quirk_config = &udc_dwc3_quirk_config_##n,			\
		.num_in_eps = DT_INST_PROP(n, num_in_endpoints),		\
		.num_out_eps = DT_INST_PROP(n, num_out_endpoints),		\
		.ep_data_in  = udc_dwc3_ep_data_i##n,				\
		.ep_data_out = udc_dwc3_ep_data_o##n,				\
		.trb_buf_in = udc_dwc3_dma_trb_i##n,				\
		.trb_buf_out = udc_dwc3_dma_trb_o##n,				\
		.evt_buf = udc_dwc3_dma_evt_buf_##n,				\
		.maximum_speed_idx = DT_ENUM_IDX(DT_DRV_INST(n), maximum_speed),\
		.irq_enable_func = udc_dwc3_irq_enable_func_##n,		\
		.irq_disable_func = udc_dwc3_irq_disable_func_##n,		\
	};									\
										\
	K_THREAD_STACK_DEFINE(udc_dwc3_evt_stack_##n,				\
			      CONFIG_UDC_DWC3_THREAD_STACK_SIZE);		\
										\
	static struct udc_dwc3_data udc_dwc3_priv_##n = {			\
		.dev = DEVICE_DT_INST_GET(n),					\
		.evt_stack = udc_dwc3_evt_stack_##n,				\
	};									\
										\
	static struct udc_data udc_data_##n = {					\
		.mutex = Z_MUTEX_INITIALIZER(udc_data_##n.mutex),		\
		.priv = &udc_dwc3_priv_##n,					\
	};									\
										\
	DEVICE_DT_INST_DEFINE(n, udc_dwc3_driver_preinit, NULL, &udc_data_##n,	\
			      &udc_dwc3_config_##n, POST_KERNEL,		\
			      CONFIG_KERNEL_INIT_PRIORITY_DEVICE,		\
			      &udc_dwc3_api);

DT_INST_FOREACH_STATUS_OKAY(UDC_DWC3_DEVICE_DEFINE)
