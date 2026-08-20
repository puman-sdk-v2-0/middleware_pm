#ifndef __GMAX2424_CMOS_EX_H_
#define __GMAX2424_CMOS_EX_H_

#ifdef __cplusplus
#if __cplusplus
extern "C" {
#endif
#endif

#ifdef ARCH_CV182X
#include <linux/cvi_vip_cif.h>
#include <linux/cvi_vip_snsr.h>
#include "cvi_type.h"
#else
#include <cvi_comm_cif.h>

#include <cvi_type.h>
#endif
#include "cvi_sns_ctrl.h"


enum gmax2424_linear_regs_e {
	LINEAR_EXP_0_ADDR,	/* 0x3090 EXP_COARSE_CTRL LSB (bits 7:0), unit TLINE */
	LINEAR_EXP_1_ADDR,	/* 0x3091 EXP_COARSE_CTRL mid (bits 15:8) */
	LINEAR_EXP_2_ADDR,	/* 0x3092 EXP_COARSE_CTRL MSB (bits 17:16, 2bit) */
	LINEAR_EXP_FINE_ADDR,	/* 0x3093 EXP_FINE_CTRL bits[7:0], unit TSLOT_LINE (default 0, fine adjustment) */
	LINEAR_AGAIN_ADDR,	/* 0x5201 ANA_COARSE_GAIN bits[5:0] */
	LINEAR_AFINE_ADDR,	/* 0x5011 ANA_FINE_GAIN bits[5:0] */
	LINEAR_VMAX_0_ADDR,	/* 0x3060 VMAX LSB */
	LINEAR_VMAX_1_ADDR,	/* 0x3061 VMAX mid */
	LINEAR_VMAX_2_ADDR,	/* 0x3062 VMAX MSB 2bit */
	LINEAR_TBL_ODD_1_LOW_ADDR,	/* 0x3408 TBL_ODD_1 LSB (15-bit, dark offset) */
	LINEAR_TBL_ODD_1_HIGH_ADDR,	/* 0x3409 TBL_ODD_1 high 7bit */
	LINEAR_TBL_EVEN_1_LOW_ADDR,	/* 0x3808 TBL_EVEN_1 LSB */
	LINEAR_TBL_EVEN_1_HIGH_ADDR,	/* 0x3809 TBL_EVEN_1 high 7bit */
	LINEAR_LD_EN_ADDR,	/* 0x501F ADC bandwidth: sub-LVDS only, MIPI unused -> default 0x15 */
	LINEAR_DGAIN_ODD_LOW_ADDR,	/* 0x3403 DIG_GAIN1_ODD LSB (bits 7:0) */
	LINEAR_DGAIN_ODD_HIGH_ADDR,	/* 0x3404 DIG_GAIN1_ODD bit 8 */
	LINEAR_DGAIN_EVEN_LOW_ADDR,	/* 0x3803 DIG_GAIN1_EVEN LSB (bits 7:0) */
	LINEAR_DGAIN_EVEN_HIGH_ADDR,	/* 0x3804 DIG_GAIN1_EVEN bit 8 */
	LINEAR_4DB_ODD_ADDR,	/* 0x3430 4dB boundary odd column (Table 45): 0x01@<=4dB, 0x00@>4dB */
	LINEAR_4DB_EVEN_ADDR,	/* 0x3830 4dB boundary even column (Table 45): 0x01@<=4dB, 0x00@>4dB */
	LINEAR_4DB_4800_ADDR,	/* 0x4800 indirect access config (Table 45): 0x21 both columns */
	LINEAR_4DB_4801_ADDR,	/* 0x4801 indirect access config (Table 45): 0x0B both columns */
	/* 4dB boundary indirect write sequence (Datasheet V0.3.3 Table 45):
	 * 24 writes × (0x4812 bank, 0x4811 subaddr, 0x4810 value) = 72 entries.
	 * Access: LINEAR_4DB_SEQ_BASE + 3*i + {0=bank, 1=sub, 2=val}, i=0..23.
	 * LE (<=4dB) uses all 24 writes; GT (>4dB) uses 22, last 2 filled with
	 * GT[21] repeat so bUpdate stays FALSE in steady-state (>4dB). */
	LINEAR_4DB_SEQ_BASE,
	LINEAR_REGS_NUM = LINEAR_4DB_SEQ_BASE + 72,   /* =94, 恢复后生效 */
};
#define GMAX2424_FULL_LINES_MAX   50000
#define GMAX2424_EXPACCURACY      1


typedef enum _GMAX2424_MODE_E {
	GMAX2424_MODE_6144P18 = 0,
	GMAX2424_MODE_NUM
} GMAX2424_MODE_E;

typedef struct _GMAX2424_MODE_S {
	ISP_WDR_SIZE_S astImg[2];
	CVI_FLOAT f32MaxFps;
	CVI_FLOAT f32MinFps;
	CVI_U32 u32HtsDef;
	CVI_U32 u32VtsDef;
	SNS_ATTR_LARGE_S stExp[2];
	SNS_ATTR_LARGE_S stAgain[2];
	SNS_ATTR_LARGE_S stDgain[2];
	char name[64];
} GMAX2424_MODE_S;

/****************************************************************************
 * external variables and functions                                         *
 ****************************************************************************/

extern ISP_SNS_STATE_S *g_pastGMAX2424[VI_MAX_PIPE_NUM];
extern ISP_SNS_COMMBUS_U g_aunGMAX2424_BusInfo[];
extern ISP_SNS_COMMADDR_U g_aunGmax2424_AddrInfo[];
extern CVI_U16 g_au16GMAX2424_GainMode[];
extern CVI_U16 g_au16GMAX2424_L2SMode[];
extern CVI_U8 gmax2424_i2c_addr;
extern const CVI_U32 gmax2424_addr_byte;
extern const CVI_U32 gmax2424_data_byte;
extern void gmax2424_init(VI_PIPE ViPipe);
extern void gmax2424_exit(VI_PIPE ViPipe);
extern int gmax2424_i2c_exit(VI_PIPE ViPipe);
extern void gmax2424_standby(VI_PIPE ViPipe);
extern void gmax2424_restart(VI_PIPE ViPipe);
extern int  gmax2424_write_register(VI_PIPE ViPipe, int addr, int data);
extern int  gmax2424_read_register(VI_PIPE ViPipe, int addr);
extern void gmax2424_mirror_flip(VI_PIPE ViPipe, ISP_SNS_MIRRORFLIP_TYPE_E eSnsMirrorFlip);
extern int  gmax2424_probe(VI_PIPE ViPipe);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* End of #ifdef __cplusplus */


#endif /* __GMAX2424_CMOS_EX_H_ */
