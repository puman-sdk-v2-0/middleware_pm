#ifndef __SC535HGS_CMOS_EX_H_
#define __SC535HGS_CMOS_EX_H_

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


enum sc535hgs_linear_regs_e {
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

typedef enum _SC535HGS_MODE_E {
	SC535HGS_MODE_5M_60FPS_4L_MASTER = 0,
	SC535HGS_MODE_5M_60FPS_4L_SLAVE,
	SC535HGS_MODE_LINEAR_NUM,
	SC535HGS_MODE_NUM
} SC535HGS_MODE_E;

typedef struct _SC535HGS_STATE_S {
	CVI_U32		u32Sexp_MAX;
} SC535HGS_STATE_S;

typedef struct _SC535HGS_MODE_S {
	ISP_WDR_SIZE_S astImg[2];
	CVI_FLOAT f32MaxFps;
	CVI_FLOAT f32MinFps;
	CVI_U32 u32HtsDef;
	CVI_U32 u32VtsDef;
	SNS_ATTR_S stExp[2];
	SNS_ATTR_LARGE_S stAgain[2];
	SNS_ATTR_LARGE_S stDgain[2];
	char name[64];
} SC535HGS_MODE_S;

/****************************************************************************
 * external variables and functions                                         *
 ****************************************************************************/

extern ISP_SNS_STATE_S *g_pastSC535HGS[VI_MAX_PIPE_NUM];
extern ISP_SNS_COMMBUS_U g_aunSC535HGS_BusInfo[];
extern ISP_SNS_COMMADDR_U g_aunSC535HGS_AddrInfo[];
extern CVI_U16 g_au16SC535HGS_GainMode[];
extern const CVI_U8 sc535hgs_i2c_addr;
extern const CVI_U32 sc535hgs_addr_byte;
extern const CVI_U32 sc535hgs_data_byte;
extern void sc535hgs_init(VI_PIPE ViPipe);
extern void sc535hgs_exit(VI_PIPE ViPipe);
extern int  sc535hgs_i2c_exit(VI_PIPE ViPipe);
extern void sc535hgs_standby(VI_PIPE ViPipe);
extern void sc535hgs_restart(VI_PIPE ViPipe);
extern int  sc535hgs_write_register(VI_PIPE ViPipe, int addr, int data);
extern int  sc535hgs_read_register(VI_PIPE ViPipe, int addr);
extern void sc535hgs_mirror_flip(VI_PIPE ViPipe, ISP_SNS_MIRRORFLIP_TYPE_E eSnsMirrorFlip);
extern int  sc535hgs_probe(VI_PIPE ViPipe);

#ifdef __cplusplus
#if __cplusplus
}
#endif
#endif /* End of #ifdef __cplusplus */


#endif /* __SC535HGS_CMOS_EX_H_ */
