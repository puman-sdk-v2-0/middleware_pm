#ifndef __SC285_CMOS_EX_H_
#define __SC285_CMOS_EX_H_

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

/* Linear-mode per-frame register slots (filled by cmos_get_sns_regs_info) */
enum sc285_linear_regs_e {
	LINEAR_SHS1_0_ADDR,
	LINEAR_SHS1_1_ADDR,
	LINEAR_SHS1_2_ADDR,
	LINEAR_AGAIN_0_ADDR,
	LINEAR_AGAIN_1_ADDR,
	LINEAR_DGAIN_0_ADDR,
	LINEAR_DGAIN_1_ADDR,
	LINEAR_VMAX_0_ADDR,
	LINEAR_VMAX_1_ADDR,
	LINEAR_REGS_NUM
};

typedef enum _SC285_MODE_E {
	SC285_MODE_1080P30 = 0,
	SC285_MODE_NUM
} SC285_MODE_E;

typedef struct _SC285_MODE_S {
	ISP_WDR_SIZE_S astImg[2];
	CVI_FLOAT f32MaxFps;
	CVI_FLOAT f32MinFps;
	CVI_U32 u32HtsDef;
	CVI_U32 u32VtsDef;
	/* 32-bit variant: max analog gain is 170.1x (174182), does not fit u16 */
	SNS_ATTR_LARGE_S stExp[2];
	SNS_ATTR_LARGE_S stAgain[2];
	SNS_ATTR_LARGE_S stDgain[2];
	char name[64];
} SC285_MODE_S;

/****************************************************************************
 * external variables and functions                                         *
 ****************************************************************************/

extern ISP_SNS_STATE_S *g_pastSC285[VI_MAX_PIPE_NUM];
extern ISP_SNS_COMMBUS_U g_aunSC285_BusInfo[];
extern ISP_SNS_COMMADDR_U g_aunSC285_AddrInfo[];
extern CVI_U16 g_au16SC285_GainMode[];
extern CVI_U16 g_au16SC285_L2SMode[];
extern const CVI_U8 sc285_i2c_addr;
extern const CVI_U32 sc285_addr_byte;
extern const CVI_U32 sc285_data_byte;
extern void sc285_init(VI_PIPE ViPipe);
extern void sc285_exit(VI_PIPE ViPipe);
extern int  sc285_i2c_exit(VI_PIPE ViPipe);
extern void sc285_standby(VI_PIPE ViPipe);
extern void sc285_restart(VI_PIPE ViPipe);
extern int  sc285_write_register(VI_PIPE ViPipe, int addr, int data);
extern int  sc285_read_register(VI_PIPE ViPipe, int addr);
extern void sc285_mirror_flip(VI_PIPE ViPipe, ISP_SNS_MIRRORFLIP_TYPE_E eSnsMirrorFlip);
extern int  sc285_probe(VI_PIPE ViPipe);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* End of #ifdef __cplusplus */

#endif /* __SC285_CMOS_EX_H_ */
