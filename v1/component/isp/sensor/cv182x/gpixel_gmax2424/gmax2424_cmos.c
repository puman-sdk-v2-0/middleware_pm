#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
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

#include "gmax2424_cmos_ex.h"
#include "gmax2424_cmos_param.h"

#define DIV_0_TO_1(a)   ((0 == (a)) ? 1 : (a))
#define DIV_0_TO_1_FLOAT(a) ((((a) < 1E-10) && ((a) > -1E-10)) ? 1 : (a))
#define GMAX2424_ID 2020
#define SENSOR_GMAX2424_WIDTH 6144
#define SENSOR_GMAX2424_HEIGHT 4096
#define GMAX2424_I2C_ADDR_1 0x10
#define GMAX2424_I2C_ADDR_2 0x1A
#define GMAX2424_I2C_ADDR_IS_VALID(addr)	((addr) == GMAX2424_I2C_ADDR_1 || (addr) == GMAX2424_I2C_ADDR_2)

/****************************************************************************
 * global variables                                                            *
 ****************************************************************************/

ISP_SNS_STATE_S *g_pastGMAX2424[VI_MAX_PIPE_NUM] = {CVI_NULL};
SNS_COMBO_DEV_ATTR_S* g_pastGMAX2424ComboDevArray[VI_MAX_PIPE_NUM] = {CVI_NULL};

#define GMAX2424_SENSOR_GET_CTX(dev, pstCtx)   (pstCtx = g_pastGMAX2424[dev])
#define GMAX2424_SENSOR_SET_CTX(dev, pstCtx)   (g_pastGMAX2424[dev] = pstCtx)
#define GMAX2424_SENSOR_RESET_CTX(dev)         (g_pastGMAX2424[dev] = CVI_NULL)
#define GMAX2424_SENSOR_SET_COMBO(dev, pstCtx)   (g_pastGMAX2424ComboDevArray[dev] = pstCtx)
#define GMAX2424_SENSOR_GET_COMBO(dev, pstCtx)   (pstCtx = g_pastGMAX2424ComboDevArray[dev])

ISP_SNS_COMMBUS_U g_aunGMAX2424_BusInfo[VI_MAX_PIPE_NUM] = {
	[0] = { .s8I2cDev = 0},
	[1 ... VI_MAX_PIPE_NUM - 1] = { .s8I2cDev = -1}
};

ISP_SNS_COMMADDR_U g_aunGmax2424_AddrInfo[VI_MAX_PIPE_NUM] = {
	[0] = { .s8I2cAddr = 0},
	[1 ... VI_MAX_PIPE_NUM - 1] = { .s8I2cAddr = -1}
};

CVI_U16 g_au16GMAX2424_GainMode[VI_MAX_PIPE_NUM] = {0};
CVI_U16 g_au16GMAX2424_L2SMode[VI_MAX_PIPE_NUM] = {0};

ISP_SNS_MIRRORFLIP_TYPE_E g_aeGMAX2424_MirrorFip[VI_MAX_PIPE_NUM] = {0};

/****************************************************************************
 * local variables and functions                                             *
 ****************************************************************************/
static CVI_U32 g_au32InitExposure[VI_MAX_PIPE_NUM]  = {0};
static CVI_U32 g_au32LinesPer500ms[VI_MAX_PIPE_NUM] = {0};
static CVI_U16 g_au16InitWBGain[VI_MAX_PIPE_NUM][3] = {{0} };
static CVI_U16 g_au16SampleRgain[VI_MAX_PIPE_NUM] = {0};
static CVI_U16 g_au16SampleBgain[VI_MAX_PIPE_NUM] = {0};
static CVI_S32 cmos_get_wdr_size(VI_PIPE ViPipe, ISP_SNS_ISP_INFO_S *pstIspCfg);
/*****GMAX2424 Lines Range*****/

#define GMAX2424_RES_IS_6144P(w, h)      ((w) == SENSOR_GMAX2424_WIDTH && (h) == SENSOR_GMAX2424_HEIGHT)

static CVI_S32 cmos_get_ae_default(VI_PIPE ViPipe, AE_SENSOR_DEFAULT_S *pstAeSnsDft)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;

	CMOS_CHECK_POINTER(pstAeSnsDft);
	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);

	pstAeSnsDft->u32FullLinesStd = pstSnsState->u32FLStd;
	pstAeSnsDft->u32FlickerFreq = 50 * 256;
	pstAeSnsDft->u32FullLinesMax = GMAX2424_FULL_LINES_MAX;
	pstAeSnsDft->u32HmaxTimes = (CVI_U32)(1000000.0 /
		(pstSnsState->u32FLStd * g_astGMAX2424_mode[pstSnsState->u8ImgMode].f32MaxFps));

	pstAeSnsDft->stIntTimeAccu.enAccuType = AE_ACCURACY_LINEAR;
	pstAeSnsDft->stIntTimeAccu.f32Accuracy = GMAX2424_EXPACCURACY;
	pstAeSnsDft->stIntTimeAccu.f32Offset = 0;

	pstAeSnsDft->stAgainAccu.enAccuType = AE_ACCURACY_DB;
	pstAeSnsDft->stAgainAccu.f32Accuracy = 6;

	pstAeSnsDft->stDgainAccu.enAccuType = AE_ACCURACY_TABLE;
	pstAeSnsDft->stDgainAccu.f32Accuracy = 1;

	pstAeSnsDft->u32ISPDgainShift = 8;
	pstAeSnsDft->u32MinISPDgainTarget = 1 << pstAeSnsDft->u32ISPDgainShift;
	pstAeSnsDft->u32MaxISPDgainTarget = 2 << pstAeSnsDft->u32ISPDgainShift;

	if (g_au32LinesPer500ms[ViPipe] == 0)
		pstAeSnsDft->u32LinesPer500ms = (CVI_U32)(pstSnsState->u32FLStd *
			g_astGMAX2424_mode[pstSnsState->u8ImgMode].f32MaxFps / 2);
	else
		pstAeSnsDft->u32LinesPer500ms = g_au32LinesPer500ms[ViPipe];
	pstAeSnsDft->u32SnsStableFrame = 0;

	switch (pstSnsState->enWDRMode) {
	case WDR_MODE_NONE:   /*linear mode*/
		pstAeSnsDft->f32Fps = g_astGMAX2424_mode[pstSnsState->u8ImgMode].f32MaxFps;
		pstAeSnsDft->f32MinFps = g_astGMAX2424_mode[pstSnsState->u8ImgMode].f32MinFps;
		pstAeSnsDft->au8HistThresh[0] = 0xd;
		pstAeSnsDft->au8HistThresh[1] = 0x28;
		pstAeSnsDft->au8HistThresh[2] = 0x60;
		pstAeSnsDft->au8HistThresh[3] = 0x80;

		pstAeSnsDft->u32MaxAgain = g_astGMAX2424_mode[pstSnsState->u8ImgMode].stAgain[0].u32Max;
		pstAeSnsDft->u32MinAgain = g_astGMAX2424_mode[pstSnsState->u8ImgMode].stAgain[0].u32Min;
		pstAeSnsDft->u32MaxAgainTarget = pstAeSnsDft->u32MaxAgain;
		pstAeSnsDft->u32MinAgainTarget = pstAeSnsDft->u32MinAgain;

		pstAeSnsDft->u32MaxDgain = g_astGMAX2424_mode[pstSnsState->u8ImgMode].stDgain[0].u32Max;
		pstAeSnsDft->u32MinDgain = g_astGMAX2424_mode[pstSnsState->u8ImgMode].stDgain[0].u32Min;
		pstAeSnsDft->u32MaxDgainTarget = pstAeSnsDft->u32MaxDgain;
		pstAeSnsDft->u32MinDgainTarget = pstAeSnsDft->u32MinDgain;

		pstAeSnsDft->u8AeCompensation = 40;
		pstAeSnsDft->u32InitAESpeed = 64;
		pstAeSnsDft->u32InitAETolerance = 5;
		pstAeSnsDft->u32AEResponseFrame = 4;
		pstAeSnsDft->enAeExpMode = AE_EXP_HIGHLIGHT_PRIOR;
		pstAeSnsDft->u32InitExposure = g_au32InitExposure[ViPipe] ? g_au32InitExposure[ViPipe] : 76151;

		pstAeSnsDft->u32MaxIntTime = g_astGMAX2424_mode[pstSnsState->u8ImgMode].stExp[0].u32Max;
		pstAeSnsDft->u32MinIntTime = g_astGMAX2424_mode[pstSnsState->u8ImgMode].stExp[0].u32Min;
		pstAeSnsDft->u32MaxIntTimeTarget = 65535;
		pstAeSnsDft->u32MinIntTimeTarget = 1;
		break;
	default:
		CVI_TRACE_SNS(CVI_DBG_ERR, "Not support sensor mode: %d\n", pstSnsState->u8ImgMode);
		return CVI_FAILURE;
	}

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
	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);

	u32Vts = g_astGMAX2424_mode[pstSnsState->u8ImgMode].u32VtsDef;
	pstSnsRegsInfo = &pstSnsState->astSyncInfo[0].snsCfg;
	f32MaxFps = g_astGMAX2424_mode[pstSnsState->u8ImgMode].f32MaxFps;
	f32MinFps = g_astGMAX2424_mode[pstSnsState->u8ImgMode].f32MinFps;

	switch (pstSnsState->u8ImgMode) {
	case GMAX2424_MODE_6144P18:
		if ((f32Fps <= f32MaxFps) && (f32Fps >= f32MinFps)) {
			u32VMAX = u32Vts * f32MaxFps / DIV_0_TO_1_FLOAT(f32Fps);
		} else {
			CVI_TRACE_SNS(CVI_DBG_ERR, "Not support Fps: %f\n", f32Fps);
			return CVI_FAILURE;
		}
		u32VMAX = (u32VMAX > GMAX2424_FULL_LINES_MAX) ? GMAX2424_FULL_LINES_MAX : u32VMAX;
		break;
	default:
		CVI_TRACE_SNS(CVI_DBG_ERR, "Not support sensor mode: %d\n", pstSnsState->u8ImgMode);
		return CVI_FAILURE;
	}

	pstSnsState->u32FLStd = u32VMAX;

	pstSnsRegsInfo->astI2cData[LINEAR_VMAX_0_ADDR].u32Data = u32VMAX & 0xFF;
	pstSnsRegsInfo->astI2cData[LINEAR_VMAX_1_ADDR].u32Data = (u32VMAX >> 8) & 0xFF;
	pstSnsRegsInfo->astI2cData[LINEAR_VMAX_2_ADDR].u32Data = (u32VMAX >> 16) & 0x03;
	pstAeSnsDft->f32Fps = f32Fps;
	pstAeSnsDft->u32LinesPer500ms = pstSnsState->u32FLStd * f32Fps / 2;
	pstAeSnsDft->u32FullLinesStd = pstSnsState->u32FLStd;
	pstAeSnsDft->u32MaxIntTime = pstSnsState->u32FLStd - 1;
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
	CVI_U32 u32TmpIntTime, u32MinTime, u32MaxTime;

	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);
	CMOS_CHECK_POINTER(u32IntTime);
	pstSnsRegsInfo = &pstSnsState->astSyncInfo[0].snsCfg;

	/* Datasheet V0.3.3 L4774 Exposure Time Calculation (10bit MIPI):
	 *   Texp_int = (VMAX - EXP_COARSE_CTRL) × TLINE - EXP_FINE_CTRL × TSLOT_LINE - 212 × TCLK_PIX
	 *   constraint (L4777): 0 < (EXP_FINE × TLINE) + (EXP_COARSE × T) ≤ (VMAX - 2) × TLINE
	 * EXP_FINE_CTRL is left at 0 (default), so EXP_COARSE_CTRL must be strictly > 0.
	 * Register stores (VMAX - exposure_lines), not exposure_lines directly:
	 *   N_exposure = VMAX - EXP_COARSE_CTRL
	 *   EXP_COARSE_CTRL range: 1 ≤ reg ≤ VMAX-2
	 *   => N_exposure range: 2 ≤ N ≤ VMAX-1
	 */
	u32MinTime = 2;
	u32MaxTime = pstSnsState->au32FL[0] - 1;
	u32TmpIntTime = (u32IntTime[0] > u32MaxTime) ? u32MaxTime : u32IntTime[0];
	u32TmpIntTime = (u32TmpIntTime < u32MinTime) ? u32MinTime : u32TmpIntTime;

	u32TmpIntTime = pstSnsState->au32FL[0] - u32TmpIntTime;

	pstSnsRegsInfo->astI2cData[LINEAR_EXP_0_ADDR].u32Data = u32TmpIntTime & 0xFF;
	pstSnsRegsInfo->astI2cData[LINEAR_EXP_1_ADDR].u32Data = (u32TmpIntTime >> 8) & 0xFF;
	pstSnsRegsInfo->astI2cData[LINEAR_EXP_2_ADDR].u32Data = (u32TmpIntTime >> 16) & 0x03;

	return CVI_SUCCESS;
}

static CVI_U32 Again_table[] = {
	1024, 1035, 1047, 1059, 1070, 1082, 1094, 1106, 1118, 1131, 1143, 1156,
	1168, 1181, 1194, 1207, 1220, 1233, 1247, 1260, 1274, 1288, 1301, 1315,
	1330, 1344, 1358, 1373, 1388, 1403, 1418, 1433, 1448, 1464, 1480, 1496,
	1512, 1528, 1544, 1561, 1578, 1594, 1612, 1629, 1646, 1664, 1682, 1700,
	1718, 1737, 1755, 1774, 1793, 1813, 1832, 1852, 1872, 1893, 1913, 1934,
	1955, 1976, 1998, 2020, 2048, 2071, 2094, 2117, 2141, 2164, 2188, 2212,
	2237, 2261, 2286, 2311, 2336, 2362, 2388, 2414, 2440, 2466, 2493, 2520,
	2548, 2575, 2603, 2631, 2659, 2688, 2717, 2746, 2776, 2806, 2836, 2866,
	2897, 2928, 2959, 2991, 3023, 3056, 3088, 3122, 3155, 3189, 3223, 3258,
	3293, 3328, 3364, 3400, 3436, 3473, 3511, 3549, 3587, 3626, 3665, 3704,
	3745, 3785, 3826, 3868, 3910, 3952, 3995, 4039, 4096, 4142, 4188, 4234,
	4281, 4329, 4377, 4425, 4474, 4523, 4572, 4622, 4673, 4724, 4775, 4827,
	4880, 4933, 4986, 5040, 5095, 5150, 5206, 5262, 5319, 5376, 5434, 5492,
	5551, 5611, 5671, 5732, 5794, 5856, 5919, 5982, 6046, 6111, 6177, 6243,
	6310, 6378, 6446, 6515, 6585, 6656, 6728, 6800, 6873, 6947, 7022, 7097,
	7174, 7251, 7330, 7409, 7489, 7570, 7652, 7736, 7820, 7905, 7991, 8078,
};

static const CVI_U32 again_table_size = ARRAY_SIZE(Again_table);

static CVI_S32 cmos_again_calc_table(VI_PIPE ViPipe, CVI_U32 *pu32AgainLin, CVI_U32 *pu32AgainDb)
{
	CVI_U32 i;

	(void)ViPipe;

	CMOS_CHECK_POINTER(pu32AgainLin);
	CMOS_CHECK_POINTER(pu32AgainDb);

	if (*pu32AgainLin >= Again_table[again_table_size - 1]) {
		*pu32AgainLin = Again_table[again_table_size - 1];
		*pu32AgainDb = again_table_size - 1;
		return CVI_SUCCESS;
	}

	for (i = 1; i < again_table_size; i++) {
		if (*pu32AgainLin < Again_table[i]) {
			*pu32AgainLin = Again_table[i - 1];
			*pu32AgainDb = i - 1;
			break;
		}
	}
	return CVI_SUCCESS;
}

/* Dgain lookup table, 0.5dB step (coarser than datasheet's 0.1dB reg
 * precision). Reduces single-frame measurement noise ratio in AE linear
 * test: 0.1dB step = +1.2%/frame, noise ±5 = 71% of step → LR 98~103;
 * 0.5dB step = +6.1%/frame, noise ±5 = 14% → LR 100~101 (like os04a10/
 * bg0808). reg still follows datasheet Table 40 (reg = dB×10), only the
 * Q10→reg snap granularity is coarsened. Db output is the reg value
 * (0,5,...,235), consumed directly by cmos_gains_update
 * (dgain_reg = pu32Dgain[0]); no index→reg conversion needed.
 * Matches os04a10/bg0808 table[i-1] snap semantics (output ≤ input). */
static CVI_U32 Dgain_table[48] = {
	1024, 1084, 1148, 1217, 1289, 1365, 1446, 1532, 1622, 1719, 1820, 1928,
	2043, 2164, 2292, 2428, 2572, 2724, 2886, 3057, 3238, 3430, 3633, 3848,
	4076, 4318, 4574, 4845, 5132, 5436, 5758, 6099, 6461, 6843, 7249, 7678,
	8133, 8615, 9126, 9667, 10240, 10846, 11489, 12170, 12891, 13655, 14464, 15321,
};
static const CVI_U32 dgain_reg_table[48] = {
	0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55,
	60, 65, 70, 75, 80, 85, 90, 95, 100, 105, 110, 115,
	120, 125, 130, 135, 140, 145, 150, 155, 160, 165, 170, 175,
	180, 185, 190, 195, 200, 205, 210, 215, 220, 225, 230, 235,
};
static const CVI_U32 dgain_table_size = ARRAY_SIZE(Dgain_table);

static CVI_S32 cmos_dgain_calc_table(VI_PIPE ViPipe, CVI_U32 *pu32DgainLin, CVI_U32 *pu32DgainDb)
{
	CVI_U32 i;

	(void) ViPipe;

	CMOS_CHECK_POINTER(pu32DgainLin);
	CMOS_CHECK_POINTER(pu32DgainDb);

	/* 0.5dB coarse step table. Snap DOWN to nearest table entry
	 * (output <= input), matching os04a10/bg0808 table[i-1] semantics. */
	if (*pu32DgainLin >= Dgain_table[dgain_table_size - 1]) {
		*pu32DgainLin = Dgain_table[dgain_table_size - 1];
		*pu32DgainDb = dgain_reg_table[dgain_table_size - 1];
		return CVI_SUCCESS;
	}

	for (i = 1; i < dgain_table_size; i++) {
		if (*pu32DgainLin < Dgain_table[i]) {
			*pu32DgainLin = Dgain_table[i - 1];
			*pu32DgainDb = dgain_reg_table[i - 1];
			break;
		}
	}
	return CVI_SUCCESS;
}

/* 4dB boundary indirect write sequence (Datasheet V0.3.3 Table 45, L15494-15976).
 * 24 writes for LE (<=4dB, last 2 LE-only), 22 writes for GT (>4dB).
 * Each write = (0x4812 bank, 0x4811 subaddr, 0x4810 value). */
static const struct {
	CVI_U8 bank; CVI_U8 sub; CVI_U8 val;
} g_4dB_seq_le[24] = {
	{0x24, 0x08, 0x40}, {0x04, 0x00, 0x20}, {0x0C, 0x00, 0x20},
	{0x28, 0x00, 0x00}, {0x38, 0x00, 0x00}, {0x04, 0x40, 0x00},
	{0x04, 0x08, 0x00}, {0x14, 0x00, 0x08}, {0x34, 0x00, 0x08},
	{0x10, 0x01, 0x00}, {0x30, 0x00, 0x00}, {0x38, 0x00, 0x00},
	{0x04, 0x40, 0x40}, {0x0C, 0x08, 0x40}, {0x24, 0x10, 0x00},
	{0x3C, 0x00, 0x00}, {0x04, 0x40, 0x00}, {0x04, 0x08, 0x80},
	{0x10, 0x00, 0x0C}, {0x06, 0x80, 0x00}, {0x20, 0x00, 0x0C},
	{0x38, 0x00, 0x00}, {0x3C, 0x00, 0x00}, {0x00, 0x00, 0x80},
};
static const struct {
	CVI_U8 bank; CVI_U8 sub; CVI_U8 val;
} g_4dB_seq_gt[22] = {
	{0x0C, 0x08, 0x40}, {0x2C, 0x00, 0x00}, {0x38, 0x00, 0x00},
	{0x04, 0x40, 0x00}, {0x04, 0x08, 0x00}, {0x14, 0x00, 0x08},
	{0x34, 0x00, 0x08}, {0x10, 0x01, 0x00}, {0x30, 0x00, 0x00},
	{0x38, 0x00, 0x00}, {0x04, 0x40, 0x40}, {0x0C, 0x08, 0x40},
	{0x24, 0x10, 0x00}, {0x3C, 0x00, 0x00}, {0x04, 0x40, 0x00},
	{0x04, 0x08, 0x80}, {0x10, 0x00, 0x0C}, {0x06, 0x80, 0x00},
	{0x20, 0x00, 0x0C}, {0x38, 0x00, 0x00}, {0x3C, 0x00, 0x00},
	{0x00, 0x00, 0x80},
};

static CVI_S32 cmos_gains_update(VI_PIPE ViPipe, CVI_U32 *pu32Again, CVI_U32 *pu32Dgain)
{
	ISP_SNS_STATE_S *p=CVI_NULL; ISP_SNS_REGS_INFO_S *r=CVI_NULL;
	GMAX2424_SENSOR_GET_CTX(ViPipe,p); CMOS_CHECK_POINTER(p); CMOS_CHECK_POINTER(pu32Again); CMOS_CHECK_POINTER(pu32Dgain);
	r=&p->astSyncInfo[0].snsCfg;
	/* Datasheet V0.3.3 gain formula (Table 42, 10bit sub-LVDS/MIPI):
	 *   Gain(dB) = 20*log10((48/ANA_COARSE) × (150+ANA_FINE) / (225-ANA_FINE))
	 *   COARSE ∈ {32,16,8}, FINE ∈ 0..63
	 *     idx  0~63  -> COARSE=32, FINE=0~63   (0.00~5.90 dB)
	 *     idx 64~127 -> COARSE=16, FINE=0~63   (6.02~11.92 dB)
	 *     idx 128+   -> COARSE=8,  FINE=0~63   (12.04~17.94 dB)
	 *
	 * TBL_ODD_1/TBL_EVEN_1 (Table 48/49): 15-bit two's complement dark-offset
	 * regs (0x3408/3409, 0x3808/3809), little-endian. Table 49 says 10bit MIPI
	 * needs TBL=32 (0x20) @0~12dB and TBL=64 (0x40) @>12dB. FAE 2026-08-13
	 * confirmed: keeping TBL too low at high gain starves the dark pedestal ->
	 * dark-scene pixels clip at 0 -> "black dots". Fix per FAE (option B): hold
	 * TBL=64 (0x40) across ALL gains. Costs a little top-end DR (higher black
	 * pedestal), but removes the 12dB boundary switch/transient and needs only
	 * one BLC value. NOTE: linearity must be judged AFTER subtracting BLC, not
	 * on raw Luma -- the earlier "+31% spike at 12dB" was raw Luma with BLC
	 * still tuned for TBL=32, not a real non-linearity.
	 *
	 * LD_EN (0x501F, Table 50): FAE 2026-08-13 confirmed it is a 10bit sub-LVDS
	 * feature; 10bit MIPI does NOT use it -> leave at its default 0x15, never
	 * switch at 12dB.
	 *
	 * 4dB boundary (Datasheet Table 45):
	 *   0x3430/0x3830 flip 1→0 when crossing 4dB.
	 *   0x4810/4811/4812 indirect-write sequence (24 LE / 22 GT) filled below. */
	if (pu32Again[0] < 64) {
		r->astI2cData[LINEAR_AGAIN_ADDR].u32Data = 32;
		r->astI2cData[LINEAR_AFINE_ADDR].u32Data = (CVI_U8)pu32Again[0];
		r->astI2cData[LINEAR_TBL_ODD_1_LOW_ADDR].u32Data  = 0x40;
		r->astI2cData[LINEAR_TBL_EVEN_1_LOW_ADDR].u32Data = 0x40;
		r->astI2cData[LINEAR_LD_EN_ADDR].u32Data = 0x15;
	} else if (pu32Again[0] < 128) {
		r->astI2cData[LINEAR_AGAIN_ADDR].u32Data = 16;
		r->astI2cData[LINEAR_AFINE_ADDR].u32Data = (CVI_U8)(pu32Again[0] - 64);
		r->astI2cData[LINEAR_TBL_ODD_1_LOW_ADDR].u32Data  = 0x40;
		r->astI2cData[LINEAR_TBL_EVEN_1_LOW_ADDR].u32Data = 0x40;
		r->astI2cData[LINEAR_LD_EN_ADDR].u32Data = 0x15;
	} else {
		r->astI2cData[LINEAR_AGAIN_ADDR].u32Data = 8;
		r->astI2cData[LINEAR_AFINE_ADDR].u32Data = (CVI_U8)(pu32Again[0] - 128);
		r->astI2cData[LINEAR_TBL_ODD_1_LOW_ADDR].u32Data  = 0x40;
		r->astI2cData[LINEAR_TBL_EVEN_1_LOW_ADDR].u32Data = 0x40;
		r->astI2cData[LINEAR_LD_EN_ADDR].u32Data = 0x15;
	}
	r->astI2cData[LINEAR_TBL_ODD_1_HIGH_ADDR].u32Data  = 0x00;
	r->astI2cData[LINEAR_TBL_EVEN_1_HIGH_ADDR].u32Data = 0x00;

	/* 4dB boundary (Datasheet Table 45, L5857):
	 *   idx <  43 -> <=4dB, 0x3430/0x3830 = 0x01, LE sequence (24 indirect writes)
	 *   idx >= 43 ->  >4dB, 0x3430/0x3830 = 0x00, GT sequence (22 indirect writes)
	 * 4dB @ COARSE=32, FINE≈43 (Gain(dB)=20·log10(1.5×(150+43)/(225-43))≈4.03).
	 * 4800/4801 same for both columns (0x21, 0x0B). GT has 22 writes; entries
	 * [22..23] filled with GT[21] repeat so bUpdate=FALSE in >4dB steady state. */
	{
		CVI_BOOL is_le = (pu32Again[0] < 43);
		CVI_U32 i;

		r->astI2cData[LINEAR_4DB_ODD_ADDR].u32Data  = is_le ? 0x01 : 0x00;
		r->astI2cData[LINEAR_4DB_EVEN_ADDR].u32Data = is_le ? 0x01 : 0x00;
		r->astI2cData[LINEAR_4DB_4800_ADDR].u32Data = 0x21;
		r->astI2cData[LINEAR_4DB_4801_ADDR].u32Data = 0x0B;

		if (is_le) {
			for (i = 0; i < 24; i++) {
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 0].u32Data = g_4dB_seq_le[i].bank;
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 1].u32Data = g_4dB_seq_le[i].sub;
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 2].u32Data = g_4dB_seq_le[i].val;
			}
		} else {
			for (i = 0; i < 22; i++) {
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 0].u32Data = g_4dB_seq_gt[i].bank;
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 1].u32Data = g_4dB_seq_gt[i].sub;
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 2].u32Data = g_4dB_seq_gt[i].val;
			}
			/* GT has 22 writes; fill [22..23] with GT[21] repeat so bUpdate=FALSE. */
			for (i = 22; i < 24; i++) {
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 0].u32Data = g_4dB_seq_gt[21].bank;
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 1].u32Data = g_4dB_seq_gt[21].sub;
				r->astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 2].u32Data = g_4dB_seq_gt[21].val;
			}
		}
	}

	/* Digital gain: pu32Dgain[0] is ALREADY the register value (0~239),
	 * NOT Q10 — cmos_dgain_calc_table wrote reg into *pu32DgainDb,
	 * and sample_ae.c passes dgainDb (not pdgain) to cmos_gains_update.
	 * 9-bit split: LSB at 0x3403/0x3803, bit 8 at 0x3404/0x3804.
	 * Odd/even columns same value. Category A (frame-boundary). */
	{
		CVI_U32 dgain_reg = pu32Dgain[0];

		if (dgain_reg > 239)
			dgain_reg = 239;
		r->astI2cData[LINEAR_DGAIN_ODD_LOW_ADDR].u32Data   = dgain_reg & 0xFF;
		r->astI2cData[LINEAR_DGAIN_ODD_HIGH_ADDR].u32Data  = (dgain_reg >> 8) & 0x01;
		r->astI2cData[LINEAR_DGAIN_EVEN_LOW_ADDR].u32Data  = dgain_reg & 0xFF;
		r->astI2cData[LINEAR_DGAIN_EVEN_HIGH_ADDR].u32Data = (dgain_reg >> 8) & 0x01;
	}

	return CVI_SUCCESS;
}

static CVI_S32 cmos_init_ae_exp_function(AE_SENSOR_EXP_FUNC_S *pstExpFuncs)
{
	CMOS_CHECK_POINTER(pstExpFuncs);

	memset(pstExpFuncs, 0, sizeof(AE_SENSOR_EXP_FUNC_S));

	pstExpFuncs->pfn_cmos_get_ae_default    = cmos_get_ae_default;
	pstExpFuncs->pfn_cmos_fps_set           = cmos_fps_set;
	//pstExpFuncs->pfn_cmos_slow_framerate_set = cmos_slow_framerate_set;
	pstExpFuncs->pfn_cmos_inttime_update    = cmos_inttime_update;
	pstExpFuncs->pfn_cmos_gains_update      = cmos_gains_update;
	pstExpFuncs->pfn_cmos_again_calc_table  = cmos_again_calc_table;
	pstExpFuncs->pfn_cmos_dgain_calc_table  = cmos_dgain_calc_table;
	//pstExpFuncs->pfn_cmos_get_inttime_max   = cmos_get_inttime_max;
	//pstExpFuncs->pfn_cmos_ae_fswdr_attr_set = cmos_ae_fswdr_attr_set;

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
	const GMAX2424_MODE_S *pstMode = CVI_NULL;
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;

	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);
	pstMode = &g_astGMAX2424_mode[pstSnsState->u8ImgMode];

	if (pstSnsState->enWDRMode != WDR_MODE_NONE) {
		pstIspCfg->frm_num = 2;
		memcpy(&pstIspCfg->img_size[0], &pstMode->astImg[0], sizeof(ISP_WDR_SIZE_S));
		memcpy(&pstIspCfg->img_size[1], &pstMode->astImg[1], sizeof(ISP_WDR_SIZE_S));
	} else {
		pstIspCfg->frm_num = 1;
		memcpy(&pstIspCfg->img_size[0], &pstMode->astImg[0], sizeof(ISP_WDR_SIZE_S));
	}

	return CVI_SUCCESS;
}

static CVI_S32 cmos_set_wdr_mode(VI_PIPE ViPipe, CVI_U8 u8Mode)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;

	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);

	pstSnsState->bSyncInit = CVI_FALSE;

	switch (u8Mode) {
	case WDR_MODE_NONE:
		pstSnsState->u8ImgMode = GMAX2424_MODE_6144P18;
		pstSnsState->enWDRMode = WDR_MODE_NONE;
		pstSnsState->u32FLStd = g_astGMAX2424_mode[pstSnsState->u8ImgMode].u32VtsDef;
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
	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);
	pstSnsRegsInfo = &pstSnsSyncInfo->snsCfg;
	pstCfg0 = &pstSnsState->astSyncInfo[0];
	pstCfg1 = &pstSnsState->astSyncInfo[1];
	pstI2c_data = pstCfg0->snsCfg.astI2cData;

	if ((pstSnsState->bSyncInit == CVI_FALSE) || (pstSnsRegsInfo->bConfig == CVI_FALSE)) {
		pstCfg0->snsCfg.enSnsType = SNS_I2C_TYPE;
		pstCfg0->snsCfg.unComBus.s8I2cDev = g_aunGMAX2424_BusInfo[ViPipe].s8I2cDev;
		pstCfg0->snsCfg.u8Cfg2ValidDelayMax = 0;
		pstCfg0->snsCfg.use_snsr_sram = CVI_TRUE;
		pstCfg0->snsCfg.u32RegNum = LINEAR_REGS_NUM;

		for (i = 0; i < pstCfg0->snsCfg.u32RegNum; i++) {
			pstI2c_data[i].bUpdate = CVI_TRUE;
			pstI2c_data[i].u8DelayFrmNum = 1;	/* default (exposure/VMAX): dly=1 */
			pstI2c_data[i].u8DevAddr = g_aunGmax2424_AddrInfo[ViPipe].s8I2cAddr;
			pstI2c_data[i].u32AddrByteNum = gmax2424_addr_byte;
			pstI2c_data[i].u32DataByteNum = gmax2424_data_byte;
		}
		switch (pstSnsState->enWDRMode) {
		case WDR_MODE_NONE:
			//Linear Mode Regs
			pstI2c_data[LINEAR_EXP_0_ADDR].u32RegAddr     = 0x3090;
			pstI2c_data[LINEAR_EXP_1_ADDR].u32RegAddr     = 0x3091;
			pstI2c_data[LINEAR_EXP_2_ADDR].u32RegAddr     = 0x3092;
			/* 0x3093 EXP_FINE_CTRL bits[7:0], TSLOT_LINE unit. Default 0 = no fine
			 * adjustment. Kept in enum for completeness; cmos_gains_update does
			 * not write it (only COARSE exposure is controlled by AE). */
			pstI2c_data[LINEAR_EXP_FINE_ADDR].u32RegAddr = 0x3093;
			pstI2c_data[LINEAR_EXP_FINE_ADDR].u32Data    = 0x00;

			pstI2c_data[LINEAR_AGAIN_ADDR].u32RegAddr      = 0x5201;
			pstI2c_data[LINEAR_AFINE_ADDR].u32RegAddr      = 0x5011;

			pstI2c_data[LINEAR_VMAX_0_ADDR].u32RegAddr     = 0x3060;
			pstI2c_data[LINEAR_VMAX_1_ADDR].u32RegAddr     = 0x3061;
			pstI2c_data[LINEAR_VMAX_2_ADDR].u32RegAddr     = 0x3062;

			/* TBL_ODD_1 / TBL_EVEN_1 (15-bit two's complement dark offset,
			 * little-endian, Datasheet Table 48/49). Held at 64 (0x40) for
			 * ALL gains (FAE option B, see cmos_gains_update) so >12dB dark
			 * pixels don't clip to 0. Init to 0x40 to match steady state. */
			pstI2c_data[LINEAR_TBL_ODD_1_LOW_ADDR].u32RegAddr  = 0x3408;
			pstI2c_data[LINEAR_TBL_ODD_1_HIGH_ADDR].u32RegAddr = 0x3409;
			pstI2c_data[LINEAR_TBL_EVEN_1_LOW_ADDR].u32RegAddr  = 0x3808;
			pstI2c_data[LINEAR_TBL_EVEN_1_HIGH_ADDR].u32RegAddr = 0x3809;
			pstI2c_data[LINEAR_TBL_ODD_1_LOW_ADDR].u32Data   = 0x40;
			pstI2c_data[LINEAR_TBL_ODD_1_HIGH_ADDR].u32Data  = 0x00;
			pstI2c_data[LINEAR_TBL_EVEN_1_LOW_ADDR].u32Data   = 0x40;
			pstI2c_data[LINEAR_TBL_EVEN_1_HIGH_ADDR].u32Data  = 0x00;

			/* LD_EN (0x501F). 10bit sub-LVDS feature only; 10bit MIPI does
			 * not use it (FAE 2026-08-13). Left at default 0x15, never
			 * switched by cmos_gains_update. */
			pstI2c_data[LINEAR_LD_EN_ADDR].u32RegAddr = 0x501F;
			pstI2c_data[LINEAR_LD_EN_ADDR].u32Data    = 0x15;

			/* Digital gain (DIG_GAIN1, Datasheet Table 40).
			 * 9-bit split: LSB at 0x3403/0x3803, bit 8 at 0x3404/0x3804.
			 * Odd/even columns same value. Default 0 = 0dB = 1×. */
			pstI2c_data[LINEAR_DGAIN_ODD_LOW_ADDR].u32RegAddr  = 0x3403;
			pstI2c_data[LINEAR_DGAIN_ODD_HIGH_ADDR].u32RegAddr = 0x3404;
			pstI2c_data[LINEAR_DGAIN_EVEN_LOW_ADDR].u32RegAddr  = 0x3803;
			pstI2c_data[LINEAR_DGAIN_EVEN_HIGH_ADDR].u32RegAddr = 0x3804;
			pstI2c_data[LINEAR_DGAIN_ODD_LOW_ADDR].u32Data  = 0;
			pstI2c_data[LINEAR_DGAIN_ODD_HIGH_ADDR].u32Data = 0;
			pstI2c_data[LINEAR_DGAIN_EVEN_LOW_ADDR].u32Data  = 0;
			pstI2c_data[LINEAR_DGAIN_EVEN_HIGH_ADDR].u32Data = 0;

			/* 4dB boundary regs (Datasheet Table 45, L5857+).
			 * Default 0x01 @ <=4dB (matches init value from Excel V0.3.0
			 * MIPI_10bit_1200M sheet). cmos_gains_update fills the full
			 * Table 45 indirect-write sequence (24 LE / 22 GT) when
			 * crossing 4dB. 4800/4801 = 0x21/0x0B (same both columns). */
			pstI2c_data[LINEAR_4DB_ODD_ADDR].u32RegAddr  = 0x3430;
			pstI2c_data[LINEAR_4DB_EVEN_ADDR].u32RegAddr = 0x3830;
			pstI2c_data[LINEAR_4DB_4800_ADDR].u32RegAddr = 0x4800;
			pstI2c_data[LINEAR_4DB_4801_ADDR].u32RegAddr = 0x4801;
			pstI2c_data[LINEAR_4DB_ODD_ADDR].u32Data  = 0x01;
			pstI2c_data[LINEAR_4DB_EVEN_ADDR].u32Data = 0x01;
			pstI2c_data[LINEAR_4DB_4800_ADDR].u32Data = 0x21;
			pstI2c_data[LINEAR_4DB_4801_ADDR].u32Data = 0x0B;
			/* 24 indirect writes × (0x4812, 0x4811, 0x4810).
			 * Default = LE sequence (<=4dB, power-on state). */
			for (i = 0; i < 24; i++) {
				pstI2c_data[LINEAR_4DB_SEQ_BASE + 3*i + 0].u32RegAddr = 0x4812;
				pstI2c_data[LINEAR_4DB_SEQ_BASE + 3*i + 1].u32RegAddr = 0x4811;
				pstI2c_data[LINEAR_4DB_SEQ_BASE + 3*i + 2].u32RegAddr = 0x4810;
				pstI2c_data[LINEAR_4DB_SEQ_BASE + 3*i + 0].u32Data = g_4dB_seq_le[i].bank;
				pstI2c_data[LINEAR_4DB_SEQ_BASE + 3*i + 1].u32Data = g_4dB_seq_le[i].sub;
				pstI2c_data[LINEAR_4DB_SEQ_BASE + 3*i + 2].u32Data = g_4dB_seq_le[i].val;
			}

			/* Response-frame alignment (u32AEResponseFrame=4):
			 *   exposure/VMAX dly=1 (set as loop default)  -> exp  response 4
			 *   gain regs     dly=2 (set below)            -> gain response 4
			 * Gain is physically 1 frame ahead of exposure, so gain needs
			 * one extra delay frame than exposure to land on the same frame.
			 * dly_frm_num is per-register in vi.c:3204/3216 (each reg fires at
			 * magic_num + its own dly_frm_num); it does NOT delay the whole node
			 * for already-written regs. */
			pstI2c_data[LINEAR_AGAIN_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_AFINE_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_TBL_ODD_1_LOW_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_TBL_ODD_1_HIGH_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_TBL_EVEN_1_LOW_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_TBL_EVEN_1_HIGH_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_LD_EN_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_DGAIN_ODD_LOW_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_DGAIN_ODD_HIGH_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_DGAIN_EVEN_LOW_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_DGAIN_EVEN_HIGH_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_4DB_ODD_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_4DB_EVEN_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_4DB_4800_ADDR].u8DelayFrmNum = 2;
			pstI2c_data[LINEAR_4DB_4801_ADDR].u8DelayFrmNum = 2;
			for (i = 0; i < 72; i++)
				pstI2c_data[LINEAR_4DB_SEQ_BASE + i].u8DelayFrmNum = 2;

			break;
		default:
			CVI_TRACE_SNS(CVI_DBG_ERR, "NOT support this mode!\n");
			return CVI_FAILURE;
		}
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
		/* 4dB boundary indirect writes are stateful (bank/sub/val triplets).
		 * Per-slot bUpdate diff breaks the sequence when LE<->GT flips: some
		 * slots happen to have the same u32Data at the same index, so 0x4810
		 * isn't written, leaving the indirect register at the wrong value.
		 * When 0x3430 (boundary flag) flips, force all 72 indirect slots
		 * bUpdate=TRUE so driver re-drives the full 24-triplet sequence in order. */
		if (pstCfg0->snsCfg.astI2cData[LINEAR_4DB_ODD_ADDR].bUpdate == CVI_TRUE) {
			for (i = 0; i < 24; i++) {
				pstCfg0->snsCfg.astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 0].bUpdate = CVI_TRUE;
				pstCfg0->snsCfg.astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 1].bUpdate = CVI_TRUE;
				pstCfg0->snsCfg.astI2cData[LINEAR_4DB_SEQ_BASE + 3*i + 2].bUpdate = CVI_TRUE;
			}
			pstCfg0->snsCfg.need_update = CVI_TRUE;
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
	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER(pstSnsState);

	u8SensorImageMode = pstSnsState->u8ImgMode;
	pstSnsState->bSyncInit = CVI_FALSE;

	if (pstSensorImageMode->f32Fps <= 30) {
		if (pstSnsState->enWDRMode == WDR_MODE_NONE) {
			if (GMAX2424_RES_IS_6144P(pstSensorImageMode->u16Width, pstSensorImageMode->u16Height)) {
				u8SensorImageMode = GMAX2424_MODE_6144P18;
			} else {
				CVI_TRACE_SNS(CVI_DBG_ERR, "Not support! Width:%d, Height:%d, Fps:%f, WDRMode:%d\n",
				       pstSensorImageMode->u16Width,
				       pstSensorImageMode->u16Height,
				       pstSensorImageMode->f32Fps,
				       pstSnsState->enWDRMode);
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
	}

	if ((pstSnsState->bInit == CVI_TRUE) && (u8SensorImageMode == pstSnsState->u8ImgMode)) {
		/* Don't need to switch SensorImageMode */
		return CVI_FAILURE;
	}

	pstSnsState->u8ImgMode = u8SensorImageMode;

	return CVI_SUCCESS;
}

static CVI_VOID sensor_mirror_flip(VI_PIPE ViPipe, ISP_SNS_MIRRORFLIP_TYPE_E eSnsMirrorFlip)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;

	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER_VOID(pstSnsState);
	if (pstSnsState->bInit == CVI_TRUE && g_aeGMAX2424_MirrorFip[ViPipe] != eSnsMirrorFlip) {
		gmax2424_mirror_flip(ViPipe, eSnsMirrorFlip);
		g_aeGMAX2424_MirrorFip[ViPipe] = eSnsMirrorFlip;
	}
}

static CVI_VOID sensor_global_init(VI_PIPE ViPipe)
{
	ISP_SNS_STATE_S *pstSnsState = CVI_NULL;
	const GMAX2424_MODE_S *pstMode = CVI_NULL;

	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	CMOS_CHECK_POINTER_VOID(pstSnsState);

	pstSnsState->bInit = CVI_FALSE;
	pstSnsState->bSyncInit = CVI_FALSE;
	pstSnsState->u8ImgMode = GMAX2424_MODE_6144P18;
	pstSnsState->enWDRMode = WDR_MODE_NONE;
	pstMode = &g_astGMAX2424_mode[pstSnsState->u8ImgMode];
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

	GMAX2424_SENSOR_GET_CTX(ViPipe, pstSnsState);
	GMAX2424_SENSOR_GET_COMBO(ViPipe, pstRxAttrSrc);

	CMOS_CHECK_POINTER(pstSnsState);
	CMOS_CHECK_POINTER(pstRxAttr);
	CMOS_CHECK_POINTER(pstRxAttrSrc);

	memcpy(pstRxAttr, pstRxAttrSrc, sizeof(*pstRxAttr));

	pstRxAttr->img_size.width = g_astGMAX2424_mode[pstSnsState->u8ImgMode].astImg[0].stSnsSize.u32Width;
	pstRxAttr->img_size.height = g_astGMAX2424_mode[pstSnsState->u8ImgMode].astImg[0].stSnsSize.u32Height;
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

	if (!g_pastGMAX2424ComboDevArray[ViPipe]) {
		pstRxAttr = malloc(sizeof(SNS_COMBO_DEV_ATTR_S));
	} else {
		GMAX2424_SENSOR_GET_COMBO(ViPipe, pstRxAttr);
	}
	memcpy(pstRxAttr, &gmax2424_rx_attr, sizeof(SNS_COMBO_DEV_ATTR_S));
	GMAX2424_SENSOR_SET_COMBO(ViPipe, pstRxAttr);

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

void gmax2424_exit(VI_PIPE ViPipe)
{
	if (g_pastGMAX2424ComboDevArray[ViPipe]) {
		free(g_pastGMAX2424ComboDevArray[ViPipe]);
		g_pastGMAX2424ComboDevArray[ViPipe] = CVI_NULL;
	}
	gmax2424_i2c_exit(ViPipe);
}

static CVI_S32 cmos_init_sensor_exp_function(ISP_SENSOR_EXP_FUNC_S *pstSensorExpFunc)
{
	CMOS_CHECK_POINTER(pstSensorExpFunc);

	memset(pstSensorExpFunc, 0, sizeof(ISP_SENSOR_EXP_FUNC_S));

	pstSensorExpFunc->pfn_cmos_sensor_init = gmax2424_init;
	pstSensorExpFunc->pfn_cmos_sensor_exit = gmax2424_exit;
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
	if (GMAX2424_I2C_ADDR_IS_VALID(s32I2cAddr))
		g_aunGmax2424_AddrInfo[ViPipe].s8I2cAddr = s32I2cAddr;
	else {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C addr input error ,please check [0x%x]\n", s32I2cAddr);
		g_aunGmax2424_AddrInfo[ViPipe].s8I2cAddr = GMAX2424_I2C_ADDR_2;
	}
}

static CVI_S32 gmax2424_set_bus_info(VI_PIPE ViPipe, ISP_SNS_COMMBUS_U unSNSBusInfo)
{
	g_aunGMAX2424_BusInfo[ViPipe].s8I2cDev = unSNSBusInfo.s8I2cDev;

	return CVI_SUCCESS;
}

static CVI_S32 sensor_ctx_init(VI_PIPE ViPipe)
{
	ISP_SNS_STATE_S *pastSnsStateCtx = CVI_NULL;

	GMAX2424_SENSOR_GET_CTX(ViPipe, pastSnsStateCtx);

	if (pastSnsStateCtx == CVI_NULL) {
		pastSnsStateCtx = (ISP_SNS_STATE_S *)malloc(sizeof(ISP_SNS_STATE_S));
		if (pastSnsStateCtx == CVI_NULL) {
			CVI_TRACE_SNS(CVI_DBG_ERR, "Isp[%d] SnsCtx malloc memory failed!\n", ViPipe);
			return -ENOMEM;
		}
	}

	memset(pastSnsStateCtx, 0, sizeof(ISP_SNS_STATE_S));

	GMAX2424_SENSOR_SET_CTX(ViPipe, pastSnsStateCtx);

	return CVI_SUCCESS;
}

static CVI_VOID sensor_ctx_exit(VI_PIPE ViPipe)
{
	ISP_SNS_STATE_S *pastSnsStateCtx = CVI_NULL;

	GMAX2424_SENSOR_GET_CTX(ViPipe, pastSnsStateCtx);
	SENSOR_FREE(pastSnsStateCtx);
	GMAX2424_SENSOR_RESET_CTX(ViPipe);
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

	stSnsAttrInfo.eSensorId = GMAX2424_ID;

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

	s32Ret = CVI_ISP_SensorUnRegCallBack(ViPipe, GMAX2424_ID);
	if (s32Ret != CVI_SUCCESS) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "sensor unregister callback function failed!\n");
		return s32Ret;
	}

	s32Ret = CVI_AE_SensorUnRegCallBack(ViPipe, pstAeLib, GMAX2424_ID);
	if (s32Ret != CVI_SUCCESS) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "sensor unregister callback function to ae lib failed!\n");
		return s32Ret;
	}

	s32Ret = CVI_AWB_SensorUnRegCallBack(ViPipe, pstAwbLib, GMAX2424_ID);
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
	g_au16GMAX2424_GainMode[ViPipe] = pstInitAttr->enGainMode;
	g_au16GMAX2424_L2SMode[ViPipe] = pstInitAttr->enL2SMode;

	return CVI_SUCCESS;
}

ISP_SNS_OBJ_S stSnsGMAX2424_Obj = {
	.pfnRegisterCallback	= sensor_register_callback,
	.pfnUnRegisterCallback	= sensor_unregister_callback,
	.pfnStandby		= gmax2424_standby,
	.pfnRestart		= gmax2424_restart,
	.pfnMirrorFlip		= sensor_mirror_flip,
	.pfnWriteReg		= gmax2424_write_register,
	.pfnReadReg		= gmax2424_read_register,
	.pfnSetBusInfo		= gmax2424_set_bus_info,
	.pfnSetInit		= sensor_set_init,
	.pfnPatchRxAttr		= sensor_patch_rx_attr,
	.pfnPatchI2cAddr	= sensor_patch_i2c_addr,
	.pfnGetRxAttr		= sensor_rx_attr,
	.pfnExpSensorCb		= cmos_init_sensor_exp_function,
	.pfnExpAeCb		= cmos_init_ae_exp_function,
	.pfnSnsProbe		= gmax2424_probe,
};

