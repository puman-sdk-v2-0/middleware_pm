#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>
#include <syslog.h>
#include <errno.h>
#ifdef ARCH_CV182X
#include "cvi_type.h"
#include "cvi_comm_video.h"
#include <linux/cvi_vip_snsr.h>
#else
#include <cvi_type.h>
#include <cvi_comm_video.h>

#endif
#include "cvi_debug.h"
#include "cvi_comm_sns.h"
#include "cvi_sns_ctrl.h"
#include "cvi_ae_comm.h"
#include "cvi_awb_comm.h"
#include "cvi_ae.h"
#include "cvi_awb.h"
#include "cvi_isp.h"

#include "sc535hgs_cmos_ex.h"
#include "sc535hgs_cmos_param.h"

#define DIV_0_TO_1(a)   ((0 == (a)) ? 1 : (a))
#define DIV_0_TO_1_FLOAT(a) ((((a) < 1E-10) && ((a) > -1E-10)) ? 1 : (a))
#define SC535HGS_ID 535
#define SENSOR_SC535HGS_WIDTH 2448
#define SENSOR_SC535HGS_HEIGHT 2048
#define SC535HGS_I2C_ADDR 0x30
#define SC535HGS_I2C_ADDR_IS_VALID(addr)	((addr) == SC535HGS_I2C_ADDR)
/****************************************************************************
 * global variables                                                            *
 ****************************************************************************/

ISP_SNS_STATE_S *g_pastSC535HGS[VI_MAX_PIPE_NUM] = {CVI_NULL};
SNS_COMBO_DEV_ATTR_S* g_pastSC535HGSComboDevArray[VI_MAX_PIPE_NUM] = {CVI_NULL};

#define SC535HGS_SENSOR_GET_CTX(dev, pstCtx)   (pstCtx = g_pastSC535HGS[dev])
#define SC535HGS_SENSOR_SET_CTX(dev, pstCtx)   (g_pastSC535HGS[dev] = pstCtx)
#define SC535HGS_SENSOR_RESET_CTX(dev)         (g_pastSC535HGS[dev] = CVI_NULL)
#define SC535HGS_SENSOR_GET_COMBO(dev, pstCtx)   (pstCtx = g_pastSC535HGSComboDevArray[dev])
#define SC535HGS_SENSOR_SET_COMBO(dev, pstCtx)   (g_pastSC535HGSComboDevArray[dev] = pstCtx)

ISP_SNS_COMMBUS_U g_aunSC535HGS_BusInfo[VI_MAX_PIPE_NUM] = {
	[0] = { .s8I2cDev = 0},
	[1 ... VI_MAX_PIPE_NUM - 1] = { .s8I2cDev = -1}
};
ISP_SNS_COMMADDR_U g_aunSC535HGS_AddrInfo[VI_MAX_PIPE_NUM] = {
	[0] = { .s8I2cAddr = 0},
	[1 ... VI_MAX_PIPE_NUM - 1] = { .s8I2cAddr = -1}
};

CVI_U16 g_au16SC535HGS_GainMode[VI_MAX_PIPE_NUM] = {0};

SC535HGS_STATE_S g_astSC535HGS_State[VI_MAX_PIPE_NUM] = {{0} };

/****************************************************************************
 * local variables and functions                                                           *
 ****************************************************************************/
static CVI_U32 g_au32InitExposure[VI_MAX_PIPE_NUM]  = {0};
static CVI_U32 g_au32LinesPer500ms[VI_MAX_PIPE_NUM] = {0};
static CVI_U16 g_au16InitWBGain[VI_MAX_PIPE_NUM][3] = {{0} };
static CVI_U16 g_au16SampleRgain[VI_MAX_PIPE_NUM] = {0};
static CVI_U16 g_au16SampleBgain[VI_MAX_PIPE_NUM] = {0};
static CVI_S32 cmos_get_wdr_size(VI_PIPE ViPipe, ISP_SNS_ISP_INFO_S *pstIspCfg);

/*****SC535HGS Lines Range*****/
#define SC535HGS_FULL_LINES_MAX          (0x7F00)

/*****SC535HGS Register Address*****/
/* SC535HGS V1.1 PDF §2.6.1 (寄存器分配与 sc233hgs 一致):
 *   SHS1 = 0x3e00/01/02[7:4]
 *   ANA Coarse = 0x3e08, ANA Fine = 0x3e09  (1/32 step, base 0x20 = 1.0x)
 *   DIG Coarse = 0x3e06, DIG Fine = 0x3e07  (1/128 step, base 0x80 = 1.0x)
 *   VMAX = 0x320e/0x320f
 *   Stream ctrl = 0x2100 (NOT 0x0100 like sc233hgs)
 */
#define SC535HGS_SHS1_0_ADDR		0x3E00
#define SC535HGS_SHS1_1_ADDR		0x3E01
#define SC535HGS_SHS1_2_ADDR		0x3E02

/* SC535HGS: ANA occupies 0x3e08/09 (same as sc233hgs) */
#define SC535HGS_AGAIN1_ADDR		0x3E08
#define SC535HGS_AGAIN2_ADDR		0x3E09
/* SC535HGS: DIG occupies 0x3e06/07 (same as sc233hgs) */
#define SC535HGS_DGAIN1_ADDR		0x3E06
#define SC535HGS_DGAIN2_ADDR		0x3E07

#define SC535HGS_VMAX_ADDR			0x320E
#define SC535HGS_TABLE_END			0xFFFF

#define SC535HGS_RES_IS_5M(w, h)      ((w) <= 2448 && (h) <= 2048)
#define SC535HGS_FPS_IS_60(fps)       ((fps) <=  60)

static CVI_S32 cmos_get_ae_default(VI_PIPE ViPipe, AE_SENSOR_DEFAULT_S *pstAeSnsDft)
{
	const SC535HGS_MODE_S *pstMode;
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;

	CMOS_CHECK_POINTER(pstAeSnsDft);
	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);

	pstMode = &g_astSC535HGS_mode[pstSnsState->u8ImgMode];

	pstAeSnsDft->u32FullLinesStd = pstSnsState->u32FLStd;
	pstAeSnsDft->u32FlickerFreq = 50 * 256;
	pstAeSnsDft->u32FullLinesMax = SC535HGS_FULL_LINES_MAX;
	pstAeSnsDft->u32HmaxTimes = (1000000) / (pstSnsState->u32FLStd *
		g_astSC535HGS_mode[pstSnsState->u8ImgMode].f32MaxFps);

	pstAeSnsDft->stIntTimeAccu.enAccuType = AE_ACCURACY_LINEAR;
	pstAeSnsDft->stIntTimeAccu.f32Accuracy = 1;
	pstAeSnsDft->stIntTimeAccu.f32Offset = 0;

	pstAeSnsDft->stAgainAccu.enAccuType = AE_ACCURACY_LINEAR;
	pstAeSnsDft->stAgainAccu.f32Accuracy = 1;

	pstAeSnsDft->stDgainAccu.enAccuType = AE_ACCURACY_LINEAR;
	pstAeSnsDft->stDgainAccu.f32Accuracy = 1;

	pstAeSnsDft->u32ISPDgainShift = 8;
	pstAeSnsDft->u32MinISPDgainTarget = 1 << pstAeSnsDft->u32ISPDgainShift;
	pstAeSnsDft->u32MaxISPDgainTarget = 2 << pstAeSnsDft->u32ISPDgainShift;

	if (g_au32LinesPer500ms[ViPipe] == 0)
		pstAeSnsDft->u32LinesPer500ms = pstSnsState->u32FLStd *
			g_astSC535HGS_mode[pstSnsState->u8ImgMode].f32MaxFps / 2;
	else
		pstAeSnsDft->u32LinesPer500ms = g_au32LinesPer500ms[ViPipe];
	pstAeSnsDft->u32SnsStableFrame = 0;

	/* linear mode only — no WDR */
	pstAeSnsDft->f32Fps = g_astSC535HGS_mode[pstSnsState->u8ImgMode].f32MaxFps;
	pstAeSnsDft->f32MinFps = g_astSC535HGS_mode[pstSnsState->u8ImgMode].f32MinFps;
	pstAeSnsDft->au8HistThresh[0] = 0xd;
	pstAeSnsDft->au8HistThresh[1] = 0x28;
	pstAeSnsDft->au8HistThresh[2] = 0x60;
	pstAeSnsDft->au8HistThresh[3] = 0x80;

	pstAeSnsDft->u32MaxAgain = pstMode->stAgain[0].u32Max;
	pstAeSnsDft->u32MinAgain = pstMode->stAgain[0].u32Min;
	pstAeSnsDft->u32MaxAgainTarget = pstAeSnsDft->u32MaxAgain;
	pstAeSnsDft->u32MinAgainTarget = pstAeSnsDft->u32MinAgain;

	pstAeSnsDft->u32MaxDgain = pstMode->stDgain[0].u32Max;
	pstAeSnsDft->u32MinDgain = pstMode->stDgain[0].u32Min;
	pstAeSnsDft->u32MaxDgainTarget = pstAeSnsDft->u32MaxDgain;
	pstAeSnsDft->u32MinDgainTarget = pstAeSnsDft->u32MinDgain;

	pstAeSnsDft->u8AeCompensation = 40;
	pstAeSnsDft->u32InitAESpeed = 64;
	pstAeSnsDft->u32InitAETolerance = 5;
	pstAeSnsDft->u32AEResponseFrame = 4;
	pstAeSnsDft->enAeExpMode = AE_EXP_HIGHLIGHT_PRIOR;
	pstAeSnsDft->u32InitExposure = g_au32InitExposure[ViPipe] ? g_au32InitExposure[ViPipe] : 76151;

	/* SC535HGS: max exposure = VTS - 10 (per cmos_param.h stExp.u16Max = 2090 = 2100-10) */
	pstAeSnsDft->u32MaxIntTime = pstSnsState->u32FLStd - 10;
	pstAeSnsDft->u32MinIntTime = 1;
	pstAeSnsDft->u32MaxIntTimeTarget = pstAeSnsDft->u32MaxIntTime;
	pstAeSnsDft->u32MinIntTimeTarget = pstAeSnsDft->u32MinIntTime;

	return CVI_SUCCESS;
}

/* the function of sensor set fps */
static CVI_S32 cmos_fps_set(VI_PIPE ViPipe, CVI_FLOAT f32Fps, AE_SENSOR_DEFAULT_S *pstAeSnsDft)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;
	CVI_U32 u32VMAX;
	CVI_FLOAT f32MaxFps = 0;
	CVI_FLOAT f32MinFps = 0;
	CVI_U32 u32Vts = 0;
	ISP_SNS_REGS_INFO_S *pstSnsRegsInfo = CVI_NULL;

	CMOS_CHECK_POINTER(pstAeSnsDft);
	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);

	u32Vts = g_astSC535HGS_mode[pstSnsState->u8ImgMode].u32VtsDef;
	pstSnsRegsInfo = &pstSnsState->astSyncInfo[0].snsCfg;
	f32MaxFps = g_astSC535HGS_mode[pstSnsState->u8ImgMode].f32MaxFps;
	f32MinFps = g_astSC535HGS_mode[pstSnsState->u8ImgMode].f32MinFps;

	switch (pstSnsState->u8ImgMode) {
	case SC535HGS_MODE_5M_60FPS_4L_MASTER:
	case SC535HGS_MODE_5M_60FPS_4L_SLAVE:
		if ((f32Fps <= f32MaxFps) && (f32Fps >= f32MinFps)) {
			u32VMAX = u32Vts * f32MaxFps / DIV_0_TO_1_FLOAT(f32Fps);
		} else {
			CVI_TRACE_SNS(CVI_DBG_ERR, "Not support Fps: %f\n", f32Fps);
			return CVI_FAILURE;
		}
		u32VMAX = (u32VMAX > SC535HGS_FULL_LINES_MAX) ? SC535HGS_FULL_LINES_MAX : u32VMAX;
		break;
	default:
		CVI_TRACE_SNS(CVI_DBG_ERR, "Not support sensor mode: %d\n", pstSnsState->u8ImgMode);
		return CVI_FAILURE;
	}

	pstSnsState->u32FLStd = u32VMAX;

	/* linear only */
	pstSnsRegsInfo->astI2cData[LINEAR_VMAX_0_ADDR].u32Data = ((u32VMAX & 0xFF00) >> 8);
	pstSnsRegsInfo->astI2cData[LINEAR_VMAX_1_ADDR].u32Data = (u32VMAX & 0xFF);

	pstAeSnsDft->f32Fps = f32Fps;
	pstAeSnsDft->u32LinesPer500ms = pstSnsState->u32FLStd * f32Fps / 2;
	pstAeSnsDft->u32FullLinesStd = pstSnsState->u32FLStd;
	pstAeSnsDft->u32MaxIntTime = pstSnsState->u32FLStd - 10;
	pstSnsState->au32FL[0] = pstSnsState->u32FLStd;
	pstAeSnsDft->u32FullLines = pstSnsState->au32FL[0];
	pstAeSnsDft->u32HmaxTimes = (1000000) / (pstSnsState->u32FLStd * DIV_0_TO_1_FLOAT(f32Fps));

	return CVI_SUCCESS;
}

/* while isp notify ae to update sensor regs, ae call these funcs. */
static CVI_S32 cmos_inttime_update(VI_PIPE ViPipe, CVI_U32 *u32IntTime)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;
	ISP_SNS_REGS_INFO_S *pstSnsRegsInfo = CVI_NULL;

	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);
	CMOS_CHECK_POINTER(u32IntTime);
	pstSnsRegsInfo = &pstSnsState->astSyncInfo[0].snsCfg;

	/* linear mode only (no WDR) */
	{
		CVI_U32 u32TmpIntTime = u32IntTime[0];
		/* linear exposure reg range:
		 * min : 1
		 * max : vts - 10
		 * step : 1
		 */
		u32TmpIntTime = (u32TmpIntTime > (pstSnsState->au32FL[0] - 10)) ?
				(pstSnsState->au32FL[0] - 10) : u32TmpIntTime;
		if (!u32TmpIntTime)
			u32TmpIntTime = 1;

		pstSnsRegsInfo->astI2cData[LINEAR_SHS1_0_ADDR].u32Data = ((u32TmpIntTime >> 12) & 0xFF);
		pstSnsRegsInfo->astI2cData[LINEAR_SHS1_1_ADDR].u32Data = ((u32TmpIntTime & 0x0FF0) >> 4);
		pstSnsRegsInfo->astI2cData[LINEAR_SHS1_2_ADDR].u32Data = (u32TmpIntTime & 0xF) << 4;
	}

	return CVI_SUCCESS;
}

struct gain_tbl_info_s {
	CVI_U32	gainMax;
	CVI_U32	gainMin;
	CVI_U32	idxBase;
	CVI_U8	regGain;
	CVI_U8	regGainFineBase;
	CVI_U8	regGainFineStep;
	CVI_U32	step;			/* Q10 step per fine value (gainMin/32 for ANA, gainMin/128 for DIG) */
};

/* ANA gain table — PDF V1.1 §2.6.1 表 2-9 (6 段, regGain=0x00/0x01/0x80/0x81/0x83/0x87)
 *   ANA Coarse = 0x3e08, ANA Fine = 0x3e09
 *   fine 0x20~0x3F (32 values per segment), base 0x20 = 1.0×
 *   EXCEPTION: seg1 (0x01) 只用 fine 0x20~0x31 (18 值, max 3.063×), PDF 表 2-9 实测
 *   Step is RELATIVE 1/32 of segment start gain (FAE Q2): step = gainMin/32 (Q10)
 *     seg0 start 1.0×   step 32  Q10  (fine 0x20~0x3F, 32 值)
 *     seg1 start 2.0×   step 64  Q10  (fine 0x20~0x31, 18 值)
 *     seg2 start 3.1×   step 99  Q10  (fine 0x20~0x3F, 32 值)
 *     seg3 start 6.2×   step 198 Q10  (fine 0x20~0x3F, 32 值)
 *     seg4 start 12.4×  step 397 Q10  (fine 0x20~0x3F, 32 值)
 *     seg5 start 24.8×  step 793 Q10  (fine 0x20~0x3F, 32 值)
 *   gainMin/gainMax = Q10 of PDF 表 2-9 段边界.
 */
static struct gain_tbl_info_s AgainInfo[6] = {
	{
		.gainMin = 1024,		/* 1.000× = 0x00/0x20 */
		.gainMax = 2016,		/* 1.969× = 0x00/0x3F */
		.idxBase = 0,
		.regGain = 0x00,
		.regGainFineBase = 0x20,
		.regGainFineStep = 1,
		.step = 32,			/* 1024/32 */
	},
	{
		.gainMin = 2048,		/* 2.000× = 0x01/0x20 */
		.gainMax = 3137,		/* 3.063× = 0x01/0x31 (PDF 表 2-9: seg1 只用 fine 0x20~0x31, 18 值) */
		.idxBase = 32,
		.regGain = 0x01,
		.regGainFineBase = 0x20,
		.regGainFineStep = 1,
		.step = 64,			/* 2048/32 */
	},
	{
		.gainMin = 3174,		/* 3.100× = 0x80/0x20 */
		.gainMax = 6249,		/* 6.103× = 0x80/0x3F */
		.idxBase = 50,
		.regGain = 0x80,
		.regGainFineBase = 0x20,
		.regGainFineStep = 1,
		.step = 99,			/* 3174/32 ≈ 99 */
	},
	{
		.gainMin = 6349,		/* 6.200× = 0x81/0x20 */
		.gainMax = 12499,		/* 12.206× = 0x81/0x3F */
		.idxBase = 82,
		.regGain = 0x81,
		.regGainFineBase = 0x20,
		.regGainFineStep = 1,
		.step = 198,		/* 6349/32 ≈ 198 */
	},
	{
		.gainMin = 12698,		/* 12.400× = 0x83/0x20 */
		.gainMax = 24995,		/* 24.413× = 0x83/0x3F */
		.idxBase = 114,
		.regGain = 0x83,
		.regGainFineBase = 0x20,
		.regGainFineStep = 1,
		.step = 396,		/* 12698/32 ≈ 396 */
	},
	{
		.gainMin = 25395,		/* 24.800× = 0x87/0x20 */
		.gainMax = 50014,		/* 48.825× = 0x87/0x3F (PDF 表 2-9 末行) */
		.idxBase = 146,
		.regGain = 0x87,
		.regGainFineBase = 0x20,
		.regGainFineStep = 1,
		.step = 793,		/* 25395/32 ≈ 793 */
	},
};

/* DIG gain table — PDF V1.1 §2.6.1 表 2-10 (5 段, regGain=0x00/0x01/0x03/0x07/0x0F)
 *   DIG Coarse = 0x3e06, DIG Fine = 0x3e07
 *   fine 0x80~0xFF (128 values per segment), base 0x80 = 1.0× (FAE Q2)
 *   Segment boundaries from PDF 表 2-10 anchor rows (gain values, Q10 = gain×1024):
 *     seg0 1.000× (0x00/0x80) ~ 1.992× (0x00/0xFF)    gainMin=1024  gainMax=2040
 *     seg1 2.000× (0x01/0x80) ~ 3.984× (0x01/0xFF)    gainMin=2048  gainMax=4080
 *     seg2 4.000× (0x03/0x80) ~ 7.984× (0x03/0xFF)    gainMin=4096  gainMax=8176
 *     seg3 8.016× (0x07/0x80) ~ 15.953×(0x07/0xFF)    gainMin=8200  gainMax=16336
 *     seg4 16.016×(0x0F/0x80) ~ 31.891×(0x0F/0xFF)    gainMin=16400 gainMax=32673
 *   Step is RELATIVE 1/128 of segment start gain (FAE Q2): step = gainMin/128 (Q10)
 *     seg0 step 8   seg1 step 16  seg2 step 32  seg3 step 64  seg4 step 128
 *   全段 fine 0x80~0xFF (128 值) 全用. gainMax=32673 (Q10 of 31.891×, PDF 表 2-10 末行).
 */
static struct gain_tbl_info_s DgainInfo[5] = {
	{
		.gainMin = 1024,		/* 1.000× = 0x00/0x80 */
		.gainMax = 2040,		/* 1.992× = 0x00/0xFF */
		.idxBase = 0,
		.regGain = 0x00,
		.regGainFineBase = 0x80,
		.regGainFineStep = 1,
		.step = 8,			/* 1024/128 */
	},
	{
		.gainMin = 2048,		/* 2.000× = 0x01/0x80 */
		.gainMax = 4080,		/* 3.984× = 0x01/0xFF */
		.idxBase = 128,
		.regGain = 0x01,
		.regGainFineBase = 0x80,
		.regGainFineStep = 1,
		.step = 16,			/* 2048/128 */
	},
	{
		.gainMin = 4096,		/* 4.000× = 0x03/0x80 */
		.gainMax = 8176,		/* 7.984× = 0x03/0xFF */
		.idxBase = 256,
		.regGain = 0x03,
		.regGainFineBase = 0x80,
		.regGainFineStep = 1,
		.step = 32,			/* 4096/128 */
	},
	{
		.gainMin = 8200,		/* 8.016× = 0x07/0x80 (Q10 近似, PDF 表 2-10 实际值 8.016×) */
		.gainMax = 16336,		/* 15.953× = 0x07/0xFF */
		.idxBase = 384,
		.regGain = 0x07,
		.regGainFineBase = 0x80,
		.regGainFineStep = 1,
		.step = 64,			/* 8200/128 ≈ 64 */
	},
	{
		.gainMin = 16400,		/* 16.016× = 0x0F/0x80 (Q10 近似) */
		.gainMax = 32673,		/* 31.891× = 0x0F/0xFF (PDF 表 2-10 末行) */
		.idxBase = 512,
		.regGain = 0x0F,
		.regGainFineBase = 0x80,
		.regGainFineStep = 1,
		.step = 128,		/* 16400/128 ≈ 128 */
	},
};

static CVI_S32 cmos_again_calc_table(VI_PIPE ViPipe, CVI_U32 *pu32AgainLin, CVI_U32 *pu32AgainDb)
{
	int i, size = sizeof(AgainInfo)/sizeof(struct gain_tbl_info_s);
	struct gain_tbl_info_s *gainInfo = &AgainInfo[size - 1];

	(void) ViPipe;

	CMOS_CHECK_POINTER(pu32AgainLin);
	CMOS_CHECK_POINTER(pu32AgainDb);

	if (*pu32AgainLin < 1024)
		*pu32AgainLin = 1024;

	if (*pu32AgainLin >= gainInfo->gainMax) {
		*pu32AgainDb = gainInfo->idxBase + ((gainInfo->gainMax - gainInfo->gainMin) / gainInfo->step);
		*pu32AgainLin = gainInfo->gainMax;
		return CVI_SUCCESS;
	}

	for (i = size - 1; i >= 0 ; i--) {
		gainInfo = &AgainInfo[i];
		if (*pu32AgainLin >= gainInfo->gainMin) {
			*pu32AgainDb = gainInfo->idxBase +
				((*pu32AgainLin - gainInfo->gainMin) / gainInfo->step);
			*pu32AgainLin = ((*pu32AgainDb - gainInfo->idxBase) * gainInfo->step) +
				gainInfo->gainMin;
			break;
		}
	}
	return CVI_SUCCESS;
}

static CVI_S32 cmos_dgain_calc_table(VI_PIPE ViPipe, CVI_U32 *pu32DgainLin, CVI_U32 *pu32DgainDb)
{
	int i, size = sizeof(DgainInfo)/sizeof(struct gain_tbl_info_s);
	struct gain_tbl_info_s *gainInfo = &DgainInfo[size - 1];

	(void) ViPipe;

	CMOS_CHECK_POINTER(pu32DgainLin);
	CMOS_CHECK_POINTER(pu32DgainDb);

	if (*pu32DgainLin < 1024)
		*pu32DgainLin = 1024;

	if (*pu32DgainLin >= gainInfo->gainMax) {
		*pu32DgainDb = gainInfo->idxBase + ((gainInfo->gainMax - gainInfo->gainMin) / gainInfo->step);
		*pu32DgainLin = gainInfo->gainMax;
		return CVI_SUCCESS;
	}

	for (i = size - 1; i >= 0; i--) {
		gainInfo = &DgainInfo[i];
		if (*pu32DgainLin >= gainInfo->gainMin) {
			*pu32DgainDb = gainInfo->idxBase +
				((*pu32DgainLin - gainInfo->gainMin) / gainInfo->step);
			*pu32DgainLin = ((*pu32DgainDb - gainInfo->idxBase) * gainInfo->step) +
				gainInfo->gainMin;
			break;
		}
	}

	return CVI_SUCCESS;
}

/* cmos_gains_update — pu32Again[0]/pu32Dgain[0] are the *Db* (register-domain) values
 * produced by cmos_again_calc_table / cmos_dgain_calc_table (Q10 → segment idx).
 * Linear mode only — SC535HGS has no WDR mode.
 *
 * Register allocation (PDF V1.1 §2.6.1, matches sc233hgs):
 *   LINEAR_AGAIN_0/1 → 0x3e08/0x3e09   (ANA Coarse/Fine, 1/32 step, base 0x20)
 *   LINEAR_DGAIN_0/1 → 0x3e06/0x3e07   (DIG Coarse/Fine, 1/128 step, base 0x80)
 */
static CVI_S32 cmos_gains_update(VI_PIPE ViPipe, CVI_U32 *pu32Again, CVI_U32 *pu32Dgain)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;
	ISP_SNS_REGS_INFO_S *pstSnsRegsInfo = CVI_NULL;
	CVI_U32 u32Again;
	CVI_U32 u32Dgain;
	struct gain_tbl_info_s *info;
	int i, tbl_num;

	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);
	CMOS_CHECK_POINTER(pu32Again);
	CMOS_CHECK_POINTER(pu32Dgain);
	pstSnsRegsInfo = &pstSnsState->astSyncInfo[0].snsCfg;

	u32Again = pu32Again[0];
	u32Dgain = pu32Dgain[0];

	/* linear mode only — no WDR branch */

	/* find ANA register setting. */
	tbl_num = sizeof(AgainInfo)/sizeof(struct gain_tbl_info_s);
	for (i = tbl_num - 1; i >= 0; i--) {
		info = &AgainInfo[i];
		if (u32Again >= info->idxBase)
			break;
	}

	pstSnsRegsInfo->astI2cData[LINEAR_AGAIN_0_ADDR].u32Data = (info->regGain & 0xFF);
	u32Again = info->regGainFineBase + (u32Again - info->idxBase) * info->regGainFineStep;
	pstSnsRegsInfo->astI2cData[LINEAR_AGAIN_1_ADDR].u32Data = (u32Again & 0xFF);

	/* find DIG register setting. */
	tbl_num = sizeof(DgainInfo)/sizeof(struct gain_tbl_info_s);
	for (i = tbl_num - 1; i >= 0; i--) {
		info = &DgainInfo[i];
		if (u32Dgain >= info->idxBase)
			break;
	}

	pstSnsRegsInfo->astI2cData[LINEAR_DGAIN_0_ADDR].u32Data = (info->regGain & 0xFF);
	u32Dgain = info->regGainFineBase + (u32Dgain - info->idxBase) * info->regGainFineStep;
	pstSnsRegsInfo->astI2cData[LINEAR_DGAIN_1_ADDR].u32Data = (u32Dgain & 0xFF);

	return CVI_SUCCESS;
}

static CVI_S32 cmos_get_inttime_max(VI_PIPE ViPipe, CVI_U16 u16ManRatioEnable, CVI_U32 *au32Ratio,
		CVI_U32 *au32IntTimeMax, CVI_U32 *au32IntTimeMin, CVI_U32 *pu32LFMaxIntTime)
{
	(void) u16ManRatioEnable;
	(void) ViPipe;
	(void) au32Ratio;
	(void) au32IntTimeMax;
	(void) au32IntTimeMin;
	(void) pu32LFMaxIntTime;

	/* linear-only sensor — no WDR inttime-max calculation needed */
	return CVI_SUCCESS;
}

static CVI_S32 cmos_init_ae_exp_function(AE_SENSOR_EXP_FUNC_S *pstExpFuncs)
{
	CMOS_CHECK_POINTER(pstExpFuncs);

	memset(pstExpFuncs, 0, sizeof(AE_SENSOR_EXP_FUNC_S));

	pstExpFuncs->pfn_cmos_get_ae_default    = cmos_get_ae_default;
	pstExpFuncs->pfn_cmos_fps_set           = cmos_fps_set;
	pstExpFuncs->pfn_cmos_inttime_update    = cmos_inttime_update;
	pstExpFuncs->pfn_cmos_gains_update      = cmos_gains_update;
	pstExpFuncs->pfn_cmos_again_calc_table  = cmos_again_calc_table;
	pstExpFuncs->pfn_cmos_dgain_calc_table  = cmos_dgain_calc_table;
	pstExpFuncs->pfn_cmos_get_inttime_max   = cmos_get_inttime_max;

	return CVI_SUCCESS;
}

static CVI_S32 cmos_get_awb_default(VI_PIPE ViPipe, AWB_SENSOR_DEFAULT_S *pstAwbSnsDft)
{
	(void) ViPipe;

	CMOS_CHECK_POINTER(pstAwbSnsDft);

	memset(pstAwbSnsDft, 0, sizeof(AWB_SENSOR_DEFAULT_S));

	pstAwbSnsDft->u16InitGgain = 1024;
	pstAwbSnsDft->u8AWBRunInterval = 1;

	return CVI_SUCCESS;
}

static CVI_S32 cmos_init_awb_exp_function(AWB_SENSOR_EXP_FUNC_S *pstExpFuncs)
{
	CMOS_CHECK_POINTER(pstExpFuncs);

	memset(pstExpFuncs, 0, sizeof(AWB_SENSOR_EXP_FUNC_S));

	pstExpFuncs->pfn_cmos_get_awb_default = cmos_get_awb_default;

	return CVI_SUCCESS;
}

static CVI_S32 cmos_get_isp_default(VI_PIPE ViPipe, ISP_CMOS_DEFAULT_S *pstDef)
{
	(void) ViPipe;

	memset(pstDef, 0, sizeof(ISP_CMOS_DEFAULT_S));

	memcpy(pstDef->stNoiseCalibration.CalibrationCoef,
		&g_stIspNoiseCalibratio, sizeof(ISP_CMOS_NOISE_CALIBRATION_S));
	return CVI_SUCCESS;
}

static CVI_S32 cmos_get_blc_default(VI_PIPE ViPipe, ISP_CMOS_BLACK_LEVEL_S *pstBlc)
{
	(void) ViPipe;

	CMOS_CHECK_POINTER(pstBlc);

	memset(pstBlc, 0, sizeof(ISP_CMOS_BLACK_LEVEL_S));

	memcpy(pstBlc,
		&g_stIspBlcCalibratio, sizeof(ISP_CMOS_BLACK_LEVEL_S));
	return CVI_SUCCESS;
}

static CVI_S32 cmos_get_wdr_size(VI_PIPE ViPipe, ISP_SNS_ISP_INFO_S *pstIspCfg)
{
	const SC535HGS_MODE_S *pstMode = CVI_NULL;
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;

	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);
	pstMode = &g_astSC535HGS_mode[pstSnsState->u8ImgMode];

	/* linear-only — always 1 frame */
	pstIspCfg->frm_num = 1;
	memcpy(&pstIspCfg->img_size[0], &pstMode->astImg[0], sizeof(ISP_WDR_SIZE_S));

	return CVI_SUCCESS;
}

static CVI_S32 cmos_set_wdr_mode(VI_PIPE ViPipe, CVI_U8 u8Mode)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;

	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);

	pstSnsState->bSyncInit = CVI_FALSE;

	switch (u8Mode) {
	case WDR_MODE_NONE:
		pstSnsState->enWDRMode = WDR_MODE_NONE;
		pstSnsState->u32FLStd = g_astSC535HGS_mode[pstSnsState->u8ImgMode].u32VtsDef;
		syslog(LOG_INFO, "linear mode\n");
		break;
	default:
		CVI_TRACE_SNS(CVI_DBG_ERR, "NOT support this mode!\n");
		return CVI_FAILURE;
	}

	pstSnsState->au32FL[0] = pstSnsState->u32FLStd;
	pstSnsState->au32FL[1] = pstSnsState->au32FL[0];
	memset(pstSnsState->au32WDRIntTime, 0, sizeof(pstSnsState->au32WDRIntTime));

	return CVI_SUCCESS;
}

static CVI_U32 sensor_cmp_wdr_size(ISP_SNS_ISP_INFO_S *pstWdr1, ISP_SNS_ISP_INFO_S *pstWdr2)
{
	CVI_U32 i;

	if (pstWdr1->frm_num != pstWdr2->frm_num)
		goto _mismatch;
	for (i = 0; i < 2; i++) {
		if (pstWdr1->img_size[i].stSnsSize.u32Width != pstWdr2->img_size[i].stSnsSize.u32Width)
			goto _mismatch;
		if (pstWdr1->img_size[i].stSnsSize.u32Height != pstWdr2->img_size[i].stSnsSize.u32Height)
			goto _mismatch;
		if (pstWdr1->img_size[i].stWndRect.s32X != pstWdr2->img_size[i].stWndRect.s32X)
			goto _mismatch;
		if (pstWdr1->img_size[i].stWndRect.s32Y != pstWdr2->img_size[i].stWndRect.s32Y)
			goto _mismatch;
		if (pstWdr1->img_size[i].stWndRect.u32Width != pstWdr2->img_size[i].stWndRect.u32Width)
			goto _mismatch;
		if (pstWdr1->img_size[i].stWndRect.u32Height != pstWdr2->img_size[i].stWndRect.u32Height)
			goto _mismatch;
	}

	return 0;
_mismatch:
	return 1;
}

static CVI_U32 sensor_cmp_cif_wdr(ISP_SNS_CIF_INFO_S *pstWdr1, ISP_SNS_CIF_INFO_S *pstWdr2)
{
	if (pstWdr1->wdr_manual.l2s_distance != pstWdr2->wdr_manual.l2s_distance)
		goto _mismatch;
	if (pstWdr1->wdr_manual.lsef_length != pstWdr2->wdr_manual.lsef_length)
		goto _mismatch;

	return 0;
_mismatch:
	return 1;
}

static CVI_S32 cmos_get_sns_regs_info(VI_PIPE ViPipe, ISP_SNS_SYNC_INFO_S *pstSnsSyncInfo)
{
	CVI_U32 i;
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;
	ISP_SNS_REGS_INFO_S *pstSnsRegsInfo = CVI_NULL;
	ISP_SNS_SYNC_INFO_S *pstCfg0 = CVI_NULL;
	ISP_SNS_SYNC_INFO_S *pstCfg1 = CVI_NULL;
	ISP_I2C_DATA_S *pstI2c_data = CVI_NULL;

	CMOS_CHECK_POINTER(pstSnsSyncInfo);
	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);
	pstSnsRegsInfo = &pstSnsSyncInfo->snsCfg;
	pstCfg0 = &pstSnsState->astSyncInfo[0];
	pstCfg1 = &pstSnsState->astSyncInfo[1];
	pstI2c_data = pstCfg0->snsCfg.astI2cData;

	if ((pstSnsState->bSyncInit == CVI_FALSE) || (pstSnsRegsInfo->bConfig == CVI_FALSE)) {
		pstCfg0->snsCfg.enSnsType = SNS_I2C_TYPE;
		pstCfg0->snsCfg.unComBus.s8I2cDev = g_aunSC535HGS_BusInfo[ViPipe].s8I2cDev;
		pstCfg0->snsCfg.u8Cfg2ValidDelayMax = 0;
		pstCfg0->snsCfg.use_snsr_sram = CVI_TRUE;
		/* linear only */
		pstCfg0->snsCfg.u32RegNum = LINEAR_REGS_NUM;

		for (i = 0; i < pstCfg0->snsCfg.u32RegNum; i++) {
			pstI2c_data[i].bUpdate = CVI_TRUE;
			pstI2c_data[i].u8DevAddr = g_aunSC535HGS_AddrInfo[ViPipe].s8I2cAddr;
			pstI2c_data[i].u32AddrByteNum = sc535hgs_addr_byte;
			pstI2c_data[i].u32DataByteNum = sc535hgs_data_byte;
		}

		/* Linear Mode Regs — register allocation matches sc233hgs (PDF V1.1 §2.6.1):
		 *   ANA  = 0x3e08/0x3e09   (Coarse/Fine)
		 *   DIG  = 0x3e06/0x3e07   (Coarse/Fine)
		 */
		pstI2c_data[LINEAR_SHS1_0_ADDR].u32RegAddr = SC535HGS_SHS1_0_ADDR;
		pstI2c_data[LINEAR_SHS1_1_ADDR].u32RegAddr = SC535HGS_SHS1_1_ADDR;
		pstI2c_data[LINEAR_SHS1_2_ADDR].u32RegAddr = SC535HGS_SHS1_2_ADDR;
		pstI2c_data[LINEAR_AGAIN_0_ADDR].u32RegAddr = SC535HGS_AGAIN1_ADDR;	/* 0x3e08 */
		pstI2c_data[LINEAR_AGAIN_1_ADDR].u32RegAddr = SC535HGS_AGAIN1_ADDR + 1;	/* 0x3e09 */
		pstI2c_data[LINEAR_DGAIN_0_ADDR].u32RegAddr = SC535HGS_DGAIN1_ADDR;	/* 0x3e06 */
		pstI2c_data[LINEAR_DGAIN_1_ADDR].u32RegAddr = SC535HGS_DGAIN1_ADDR + 1;	/* 0x3e07 */
		pstI2c_data[LINEAR_VMAX_0_ADDR].u32RegAddr = SC535HGS_VMAX_ADDR;		/* 0x320e */
		pstI2c_data[LINEAR_VMAX_1_ADDR].u32RegAddr = SC535HGS_VMAX_ADDR + 1;	/* 0x320f */

		pstSnsState->bSyncInit = CVI_TRUE;
		pstCfg0->snsCfg.need_update = CVI_TRUE;
		/* recalcualte WDR size */
		cmos_get_wdr_size(ViPipe, &pstCfg0->ispCfg);
		pstCfg0->ispCfg.need_update = CVI_TRUE;
	} else {
		pstCfg0->snsCfg.need_update = CVI_FALSE;
		for (i = 0; i < pstCfg0->snsCfg.u32RegNum; i++) {
			if (pstCfg0->snsCfg.astI2cData[i].u32Data == pstCfg1->snsCfg.astI2cData[i].u32Data) {
				pstCfg0->snsCfg.astI2cData[i].bUpdate = CVI_FALSE;
			} else {
				pstCfg0->snsCfg.astI2cData[i].bUpdate = CVI_TRUE;
				pstCfg0->snsCfg.need_update = CVI_TRUE;
			}
		}
		/* check update isp crop or not */
		pstCfg0->ispCfg.need_update = (sensor_cmp_wdr_size(&pstCfg0->ispCfg, &pstCfg1->ispCfg) ?
				CVI_TRUE : CVI_FALSE);

		/* check update cif wdr manual or not */
		pstCfg0->cifCfg.need_update = (sensor_cmp_cif_wdr(&pstCfg0->cifCfg, &pstCfg1->cifCfg) ?
				CVI_TRUE : CVI_FALSE);
	}

	pstSnsRegsInfo->bConfig = CVI_FALSE;
	memcpy(pstSnsSyncInfo, &pstSnsState->astSyncInfo[0], sizeof(ISP_SNS_SYNC_INFO_S));
	memcpy(&pstSnsState->astSyncInfo[1], &pstSnsState->astSyncInfo[0], sizeof(ISP_SNS_SYNC_INFO_S));
	pstSnsState->au32FL[1] = pstSnsState->au32FL[0];

	return CVI_SUCCESS;
}

static CVI_S32 cmos_set_image_mode(VI_PIPE ViPipe, ISP_CMOS_SENSOR_IMAGE_MODE_S *pstSensorImageMode)
{
	CVI_U8 u8SensorImageMode = 0;
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;

	CMOS_CHECK_POINTER(pstSensorImageMode);
	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);

	u8SensorImageMode = pstSnsState->u8ImgMode;
	pstSnsState->bSyncInit = CVI_FALSE;

	if (pstSensorImageMode->f32Fps <= 60) {
		if (pstSnsState->enWDRMode == WDR_MODE_NONE) {
			if (SC535HGS_RES_IS_5M(pstSensorImageMode->u16Width, pstSensorImageMode->u16Height) &&
					SC535HGS_FPS_IS_60(pstSensorImageMode->f32Fps)) {
				if (pstSensorImageMode->u8LaneNum == 4) {
					if (pstSensorImageMode->u8EnableMaster == 1)
						u8SensorImageMode = SC535HGS_MODE_5M_60FPS_4L_MASTER;
					else if (pstSensorImageMode->u8EnableMaster == 0)
						u8SensorImageMode = SC535HGS_MODE_5M_60FPS_4L_SLAVE;
					else {
						CVI_TRACE_SNS(CVI_DBG_ERR, "Not suppor this mode!\n");
						return CVI_FAILURE;
					}
				} else {
					CVI_TRACE_SNS(CVI_DBG_ERR, "Not suppor this lane num!\n");
					return CVI_FAILURE;
				}
			} else {
				CVI_TRACE_SNS(CVI_DBG_ERR, "Not support! Width:%d, Height:%d, Fps:%f, WDRMode:%d\n",
						pstSensorImageMode->u16Width,
						pstSensorImageMode->u16Height,
						pstSensorImageMode->f32Fps,
						pstSnsState->enWDRMode);
				return CVI_FAILURE;
			}
		} else {
			CVI_TRACE_SNS(CVI_DBG_ERR, "Not suppor this WDR mode!\n");
			return CVI_FAILURE;
		}
	} else {
		CVI_TRACE_SNS(CVI_DBG_ERR, "Not suppor this FPS!\n");
		return CVI_FAILURE;
	}

	if ((pstSnsState->bInit == CVI_TRUE) && (u8SensorImageMode == pstSnsState->u8ImgMode)) {
		/* Don't need to switch SensorImageMode */
		return CVI_FAILURE;
	}

	pstSnsState->u8ImgMode = u8SensorImageMode;

	return CVI_SUCCESS;
}

static CVI_VOID sensor_global_init(VI_PIPE ViPipe)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;
	const SC535HGS_MODE_S *pstMode = CVI_NULL;

	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER_VOID(pstSnsState);

	pstSnsState->bInit = CVI_FALSE;
	pstSnsState->bSyncInit = CVI_FALSE;
	pstSnsState->u8ImgMode = SC535HGS_MODE_5M_60FPS_4L_MASTER;
	pstSnsState->enWDRMode = WDR_MODE_NONE;
	pstMode = &g_astSC535HGS_mode[pstSnsState->u8ImgMode];
	pstSnsState->u32FLStd  = pstMode->u32VtsDef;
	pstSnsState->au32FL[0] = pstMode->u32VtsDef;
	pstSnsState->au32FL[1] = pstMode->u32VtsDef;

	memset(&pstSnsState->astSyncInfo[0], 0, sizeof(ISP_SNS_SYNC_INFO_S));
	memset(&pstSnsState->astSyncInfo[1], 0, sizeof(ISP_SNS_SYNC_INFO_S));
}

static CVI_S32 sensor_rx_attr(VI_PIPE ViPipe, SNS_COMBO_DEV_ATTR_S *pstRxAttr)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;
	SNS_COMBO_DEV_ATTR_S *pstRxAttrSrc = CVI_NULL;

	SC535HGS_SENSOR_GET_CTX(ViPipe, pstSnsState);
	SC535HGS_SENSOR_GET_COMBO(ViPipe,pstRxAttrSrc);

	CMOS_CHECK_POINTER(pstSnsState);
	CMOS_CHECK_POINTER(pstRxAttr);
	CMOS_CHECK_POINTER(pstRxAttrSrc);

	memcpy(pstRxAttr, pstRxAttrSrc, sizeof(*pstRxAttr));

	pstRxAttr->img_size.width = g_astSC535HGS_mode[pstSnsState->u8ImgMode].astImg[0].stSnsSize.u32Width;
	pstRxAttr->img_size.height = g_astSC535HGS_mode[pstSnsState->u8ImgMode].astImg[0].stSnsSize.u32Height;
	if (pstSnsState->enWDRMode == WDR_MODE_NONE) {
		pstRxAttr->mipi_attr.wdr_mode = CVI_MIPI_WDR_MODE_NONE;
	}
	pstRxAttrSrc = CVI_NULL;
	return CVI_SUCCESS;

}

static CVI_S32 sensor_patch_rx_attr(VI_PIPE ViPipe, RX_INIT_ATTR_S *pstRxInitAttr)
{
	int i;
	SNS_COMBO_DEV_ATTR_S* pstRxAttr = CVI_NULL;

	if (!g_pastSC535HGSComboDevArray[ViPipe]) {
		pstRxAttr = malloc(sizeof(SNS_COMBO_DEV_ATTR_S));
	} else {
		SC535HGS_SENSOR_GET_COMBO(ViPipe, pstRxAttr);
	}
	memcpy(pstRxAttr, &sc535hgs_rx_attr, sizeof(SNS_COMBO_DEV_ATTR_S));
	SC535HGS_SENSOR_SET_COMBO(ViPipe, pstRxAttr);
	CMOS_CHECK_POINTER(pstRxInitAttr);

	if (pstRxInitAttr->stMclkAttr.bMclkEn)
		pstRxAttr->mclk.cam = pstRxInitAttr->stMclkAttr.u8Mclk;

	if (pstRxInitAttr->MipiDev >= VI_MAX_DEV_NUM)
		return CVI_SUCCESS;

	pstRxAttr->devno = pstRxInitAttr->MipiDev;
	pstRxAttr->cif_mode = pstRxInitAttr->MipiMode;

	if (pstRxAttr->input_mode == INPUT_MODE_MIPI) {
		struct mipi_dev_attr_s *attr = &pstRxAttr->mipi_attr;

		for (i = 0; i < MIPI_LANE_NUM + 1; i++) {
			attr->lane_id[i] = pstRxInitAttr->as16LaneId[i];
			attr->pn_swap[i] = pstRxInitAttr->as8PNSwap[i];
		}
	} else {
		struct lvds_dev_attr_s *attr = &pstRxAttr->lvds_attr;

		for (i = 0; i < MIPI_LANE_NUM + 1; i++) {
			attr->lane_id[i] = pstRxInitAttr->as16LaneId[i];
			attr->pn_swap[i] = pstRxInitAttr->as8PNSwap[i];
		}
	}
	pstRxAttr = CVI_NULL;
	return CVI_SUCCESS;
}

void sc535hgs_exit(VI_PIPE ViPipe)
{
	if (g_pastSC535HGSComboDevArray[ViPipe]) {
		free(g_pastSC535HGSComboDevArray[ViPipe]);
		g_pastSC535HGSComboDevArray[ViPipe] = CVI_NULL;
	}
	sc535hgs_i2c_exit(ViPipe);
}

static CVI_S32 cmos_init_sensor_exp_function(ISP_SENSOR_EXP_FUNC_S *pstSensorExpFunc)
{
	CMOS_CHECK_POINTER(pstSensorExpFunc);

	memset(pstSensorExpFunc, 0, sizeof(ISP_SENSOR_EXP_FUNC_S));

	pstSensorExpFunc->pfn_cmos_sensor_init = sc535hgs_init;
	pstSensorExpFunc->pfn_cmos_sensor_exit = sc535hgs_exit;
	pstSensorExpFunc->pfn_cmos_sensor_global_init = sensor_global_init;
	pstSensorExpFunc->pfn_cmos_set_image_mode = cmos_set_image_mode;
	pstSensorExpFunc->pfn_cmos_set_wdr_mode = cmos_set_wdr_mode;

	pstSensorExpFunc->pfn_cmos_get_isp_default = cmos_get_isp_default;
	pstSensorExpFunc->pfn_cmos_get_isp_black_level = cmos_get_blc_default;
	pstSensorExpFunc->pfn_cmos_get_sns_reg_info = cmos_get_sns_regs_info;

	return CVI_SUCCESS;
}

/****************************************************************************
 * callback structure                                                       *
 ****************************************************************************/
static CVI_VOID sensor_patch_i2c_addr(VI_PIPE ViPipe, CVI_S32 s32I2cAddr)
{
	if (SC535HGS_I2C_ADDR_IS_VALID(s32I2cAddr))
		g_aunSC535HGS_AddrInfo[ViPipe].s8I2cAddr = s32I2cAddr;
	else {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C addr input error ,please check [0x%x]\n", s32I2cAddr);
		g_aunSC535HGS_AddrInfo[ViPipe].s8I2cAddr = SC535HGS_I2C_ADDR;
	}
}

static CVI_S32 sc535hgs_set_bus_info(VI_PIPE ViPipe, ISP_SNS_COMMBUS_U unSNSBusInfo)
{
	g_aunSC535HGS_BusInfo[ViPipe].s8I2cDev = unSNSBusInfo.s8I2cDev;

	return CVI_SUCCESS;
}

static CVI_S32 sensor_ctx_init(VI_PIPE ViPipe)
{
	ISP_SNS_STATE_S *pastSnsStateCtx = CVI_NULL;

	SC535HGS_SENSOR_GET_CTX(ViPipe, pastSnsStateCtx);

	if (pastSnsStateCtx == CVI_NULL) {
		pastSnsStateCtx = (ISP_SNS_STATE_S *)malloc(sizeof(ISP_SNS_STATE_S));
		if (pastSnsStateCtx == CVI_NULL) {
			CVI_TRACE_SNS(CVI_DBG_ERR, "Isp[%d] SnsCtx malloc memory failed!\n", ViPipe);
			return -ENOMEM;
		}
	}

	memset(pastSnsStateCtx, 0, sizeof(ISP_SNS_STATE_S));

	SC535HGS_SENSOR_SET_CTX(ViPipe, pastSnsStateCtx);

	return CVI_SUCCESS;
}

static CVI_VOID sensor_ctx_exit(VI_PIPE ViPipe)
{
	ISP_SNS_STATE_S *pastSnsStateCtx = CVI_NULL;

	SC535HGS_SENSOR_GET_CTX(ViPipe, pastSnsStateCtx);
	SENSOR_FREE(pastSnsStateCtx);
	SC535HGS_SENSOR_RESET_CTX(ViPipe);
}

static CVI_S32 sensor_register_callback(VI_PIPE ViPipe, ALG_LIB_S *pstAeLib, ALG_LIB_S *pstAwbLib)
{
	CVI_S32 s32Ret;
	ISP_SENSOR_REGISTER_S stIspRegister;
	AE_SENSOR_REGISTER_S  stAeRegister;
	AWB_SENSOR_REGISTER_S stAwbRegister;
	ISP_SNS_ATTR_INFO_S   stSnsAttrInfo;

	CMOS_CHECK_POINTER(pstAeLib);
	CMOS_CHECK_POINTER(pstAwbLib);

	s32Ret = sensor_ctx_init(ViPipe);

	if (s32Ret != CVI_SUCCESS)
		return CVI_FAILURE;

	stSnsAttrInfo.eSensorId = SC535HGS_ID;

	s32Ret  = cmos_init_sensor_exp_function(&stIspRegister.stSnsExp);
	s32Ret |= CVI_ISP_SensorRegCallBack(ViPipe, &stSnsAttrInfo, &stIspRegister);

	if (s32Ret != CVI_SUCCESS) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "sensor register callback function failed!\n");
		return s32Ret;
	}

	s32Ret  = cmos_init_ae_exp_function(&stAeRegister.stAeExp);
	s32Ret |= CVI_AE_SensorRegCallBack(ViPipe, pstAeLib, &stSnsAttrInfo, &stAeRegister);

	if (s32Ret != CVI_SUCCESS) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "sensor register callback function to ae lib failed!\n");
		return s32Ret;
	}

	s32Ret  = cmos_init_awb_exp_function(&stAwbRegister.stAwbExp);
	s32Ret |= CVI_AWB_SensorRegCallBack(ViPipe, pstAwbLib, &stSnsAttrInfo, &stAwbRegister);

	if (s32Ret != CVI_SUCCESS) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "sensor register callback function to awb lib failed!\n");
		return s32Ret;
	}

	return CVI_SUCCESS;
}

static CVI_S32 sensor_unregister_callback(VI_PIPE ViPipe, ALG_LIB_S *pstAeLib, ALG_LIB_S *pstAwbLib)
{
	CVI_S32 s32Ret;

	CMOS_CHECK_POINTER(pstAeLib);
	CMOS_CHECK_POINTER(pstAwbLib);

	s32Ret = CVI_ISP_SensorUnRegCallBack(ViPipe, SC535HGS_ID);
	if (s32Ret != CVI_SUCCESS) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "sensor unregister callback function failed!\n");
		return s32Ret;
	}

	s32Ret = CVI_AE_SensorUnRegCallBack(ViPipe, pstAeLib, SC535HGS_ID);
	if (s32Ret != CVI_SUCCESS) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "sensor unregister callback function to ae lib failed!\n");
		return s32Ret;
	}

	s32Ret = CVI_AWB_SensorUnRegCallBack(ViPipe, pstAwbLib, SC535HGS_ID);
	if (s32Ret != CVI_SUCCESS) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "sensor unregister callback function to awb lib failed!\n");
		return s32Ret;
	}

	sensor_ctx_exit(ViPipe);

	return CVI_SUCCESS;
}

static CVI_S32 sensor_set_init(VI_PIPE ViPipe, ISP_INIT_ATTR_S *pstInitAttr)
{
	CMOS_CHECK_POINTER(pstInitAttr);

	g_au32InitExposure[ViPipe] = pstInitAttr->u32Exposure;
	g_au32LinesPer500ms[ViPipe] = pstInitAttr->u32LinesPer500ms;
	g_au16InitWBGain[ViPipe][0] = pstInitAttr->u16WBRgain;
	g_au16InitWBGain[ViPipe][1] = pstInitAttr->u16WBGgain;
	g_au16InitWBGain[ViPipe][2] = pstInitAttr->u16WBBgain;
	g_au16SampleRgain[ViPipe] = pstInitAttr->u16SampleRgain;
	g_au16SampleBgain[ViPipe] = pstInitAttr->u16SampleBgain;
	g_au16SC535HGS_GainMode[ViPipe] = pstInitAttr->enGainMode;

	return CVI_SUCCESS;
}

ISP_SNS_OBJ_S stSnsSC535HGS_Obj = {
	.pfnRegisterCallback    = sensor_register_callback,
	.pfnUnRegisterCallback  = sensor_unregister_callback,
	.pfnStandby             = sc535hgs_standby,
	.pfnRestart             = sc535hgs_restart,
	.pfnMirrorFlip          = sc535hgs_mirror_flip,
	.pfnWriteReg            = sc535hgs_write_register,
	.pfnReadReg             = sc535hgs_read_register,
	.pfnSetBusInfo          = sc535hgs_set_bus_info,
	.pfnSetInit             = sensor_set_init,
	.pfnPatchRxAttr		= sensor_patch_rx_attr,
	.pfnPatchI2cAddr	= sensor_patch_i2c_addr,
	.pfnGetRxAttr		= sensor_rx_attr,
	.pfnExpSensorCb		= cmos_init_sensor_exp_function,
	.pfnExpAeCb		= cmos_init_ae_exp_function,
	.pfnSnsProbe		= sc535hgs_probe,
};
