#include <stdio.h>
#include <sys/types.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <syslog.h>
#include <fcntl.h>
#include <unistd.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
#ifdef ARCH_CV182X
#include <linux/cvi_vip_snsr.h>
#include "cvi_comm_video.h"
#else

#include <cvi_comm_video.h>
#endif
#include "cvi_sns_ctrl.h"
#include "sc535hgs_cmos_ex.h"

static void sc535hgs_linear_5m_60fps_4l_master_init(VI_PIPE ViPipe);
static void sc535hgs_linear_5m_60fps_4l_slave_init(VI_PIPE ViPipe);

const CVI_U8 sc535hgs_i2c_addr   = 0x30;        /* I2C Address of SC535HGS */
const CVI_U32 sc535hgs_addr_byte = 2;
const CVI_U32 sc535hgs_data_byte = 1;
static int g_fd[VI_MAX_PIPE_NUM] = {[0 ... (VI_MAX_PIPE_NUM - 1)] = -1};

int sc535hgs_i2c_init(VI_PIPE ViPipe)
{
	char acDevFile[16] = {0};
	CVI_U8 u8DevNum;

	if (g_fd[ViPipe] >= 0)
		return CVI_SUCCESS;
	int ret;

	u8DevNum = g_aunSC535HGS_BusInfo[ViPipe].s8I2cDev;
	snprintf(acDevFile, sizeof(acDevFile),  "/dev/i2c-%u", u8DevNum);

	g_fd[ViPipe] = open(acDevFile, O_RDWR, 0600);

	if (g_fd[ViPipe] < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "Open /dev/cvi_i2c_drv-%u error!\n", u8DevNum);
		return CVI_FAILURE;
	}

	ret = ioctl(g_fd[ViPipe], I2C_SLAVE_FORCE, g_aunSC535HGS_AddrInfo[ViPipe].s8I2cAddr);
	if (ret < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C_SLAVE_FORCE error!\n");
		close(g_fd[ViPipe]);
		g_fd[ViPipe] = -1;
		return ret;
	}

	return CVI_SUCCESS;
}

int sc535hgs_i2c_exit(VI_PIPE ViPipe)
{
	if (g_fd[ViPipe] >= 0) {
		close(g_fd[ViPipe]);
		g_fd[ViPipe] = -1;
		return CVI_SUCCESS;
	}
	return CVI_FAILURE;
}

int sc535hgs_read_register(VI_PIPE ViPipe, int addr)
{
	int ret, data;
	CVI_U8 buf[8];
	CVI_U8 idx = 0;

	if (g_fd[ViPipe] < 0)
		return CVI_FAILURE;

	if (sc535hgs_addr_byte == 2)
		buf[idx++] = (addr >> 8) & 0xff;

	buf[idx++] = addr & 0xff;

	ret = write(g_fd[ViPipe], buf, sc535hgs_addr_byte);
	if (ret < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C_WRITE error!\n");
		return ret;
	}

	buf[0] = 0;
	buf[1] = 0;
	ret = read(g_fd[ViPipe], buf, sc535hgs_data_byte);
	if (ret < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C_READ error!\n");
		return ret;
	}

	data = 0;
	if (sc535hgs_data_byte == 2) {
		data = buf[0] << 8;
		data += buf[1];
	} else {
		data = buf[0];
	}

	syslog(LOG_DEBUG, "i2c r 0x%x = 0x%x\n", addr, data);
	return data;
}

int sc535hgs_write_register(VI_PIPE ViPipe, int addr, int data)
{
	CVI_U8 idx = 0;
	int ret;
	CVI_U8 buf[8];

	if (g_fd[ViPipe] < 0)
		return CVI_SUCCESS;

	if (sc535hgs_addr_byte == 2) {
		buf[idx] = (addr >> 8) & 0xff;
		idx++;
		buf[idx] = addr & 0xff;
		idx++;
	}

	if (sc535hgs_data_byte == 1) {
		buf[idx] = data & 0xff;
		idx++;
	}

	ret = write(g_fd[ViPipe], buf, sc535hgs_addr_byte + sc535hgs_data_byte);
	if (ret < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C_WRITE error!\n");
		return CVI_FAILURE;
	}
	syslog(LOG_DEBUG, "i2c w 0x%x 0x%x\n", addr, data);
	return CVI_SUCCESS;
}

static void delay_ms(int ms)
{
	usleep(ms * 1000);
}

/* SC535HGS: stream control register is 0x2100 (NOT 0x0100 like sc233hgs) */
void sc535hgs_standby(VI_PIPE ViPipe)
{
	sc535hgs_write_register(ViPipe, 0x2100, 0x00);
}

void sc535hgs_restart(VI_PIPE ViPipe)
{
	sc535hgs_write_register(ViPipe, 0x2100, 0x00);
	delay_ms(20);
	sc535hgs_write_register(ViPipe, 0x2100, 0x01);
}

void sc535hgs_default_reg_init(VI_PIPE ViPipe)
{
	CVI_U32 i;

	for (i = 0; i < g_pastSC535HGS[ViPipe]->astSyncInfo[0].snsCfg.u32RegNum; i++) {
		sc535hgs_write_register(ViPipe,
				g_pastSC535HGS[ViPipe]->astSyncInfo[0].snsCfg.astI2cData[i].u32RegAddr,
				g_pastSC535HGS[ViPipe]->astSyncInfo[0].snsCfg.astI2cData[i].u32Data);
	}
}

#define sc535hgs_CHIP_ID_HI_ADDR		0x3107
#define sc535hgs_CHIP_ID_LO_ADDR		0x3108
#define sc535hgs_CHIP_ID				0xBE77

void sc535hgs_mirror_flip(VI_PIPE ViPipe, ISP_SNS_MIRRORFLIP_TYPE_E eSnsMirrorFlip)
{
	CVI_U8 val = 0;

	switch (eSnsMirrorFlip) {
	case ISP_SNS_NORMAL:
		break;
	case ISP_SNS_MIRROR:
		val |= 0x6;
		break;
	case ISP_SNS_FLIP:
		val |= 0x60;
		break;
	case ISP_SNS_MIRROR_FLIP:
		val |= 0x66;
		break;
	default:
		return;
	}

	sc535hgs_write_register(ViPipe, 0x3221, val);
}

int sc535hgs_probe(VI_PIPE ViPipe)
{
	int nVal;
	CVI_U16 chip_id;

	delay_ms(4);
	if (sc535hgs_i2c_init(ViPipe) != CVI_SUCCESS)
		return CVI_FAILURE;

	nVal = sc535hgs_read_register(ViPipe, sc535hgs_CHIP_ID_HI_ADDR);
	if (nVal < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "read sensor id error.\n");
		return nVal;
	}
	chip_id = (nVal & 0xFF) << 8;
	nVal = sc535hgs_read_register(ViPipe, sc535hgs_CHIP_ID_LO_ADDR);
	if (nVal < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "read sensor id error.\n");
		return nVal;
	}
	chip_id |= (nVal & 0xFF);

	if (chip_id != sc535hgs_CHIP_ID) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "Sensor ID Mismatch! Use the wrong sensor??\n");
		return CVI_FAILURE;
	}

	return CVI_SUCCESS;
}

void sc535hgs_init(VI_PIPE ViPipe)
{
	CVI_U8 u8ImgMode = g_pastSC535HGS[ViPipe]->u8ImgMode;

	sc535hgs_i2c_init(ViPipe);
	if (u8ImgMode == SC535HGS_MODE_5M_60FPS_4L_MASTER) {
		sc535hgs_linear_5m_60fps_4l_master_init(ViPipe);
	} else if (u8ImgMode == SC535HGS_MODE_5M_60FPS_4L_SLAVE) {
		sc535hgs_linear_5m_60fps_4l_slave_init(ViPipe);
	} else {
		sc535hgs_linear_5m_60fps_4l_master_init(ViPipe);
		CVI_TRACE_SNS(CVI_DBG_ERR,
			"Sensor imagemode[%d] unsupport!,use default mode\n", u8ImgMode);
	}

	g_pastSC535HGS[ViPipe]->bInit = CVI_TRUE;
}

/* ============================================================================
 * SC535HGS 5M 60fps 4-lane master 10bit LINEAR init
 *
 * Init sequence source: Z project sc535hai mode_linear_1920p30_4l_master_regs
 * (this is the FAE-verified init that produces image output on hardware).
 *
 * NOTE: Z project file is named "sc535hai" but the register sequence and chip
 * ID 0xBE77 confirm this is SC535HGS silicon. Only the init sequence is trusted
 * from Z; all other register semantics are taken from SC535HGS V1.1 PDF + FAE Q1-Q7.
 *
 * FAE Q1-Q7 全部答复 (2026-08-04), init 表已按答复补写:
 *   - 0x3e08 = 0x00, 0x3e09 = 0x20  (ANA 1.0×, FAE Q1/Q2 — ANA Coarse=0x3e08, ANA Fine=0x3e09, base 0x20)
 *   - 0x3e06 = 0x00, 0x3e07 = 0x80  (DIG 1.0×, FAE Q1/Q2/Q4 — DIG Coarse=0x3e06, DIG Fine=0x3e07, base 0x80, "一般我们会写")
 *   - 0x3e03 = 0x0b  (FAE Q5 — 不用控制, 用 bit[3]=1 gain table 模式)
 *   - 0x3e02[3:0] = 保留  (FAE Q6 — "不需要关注")
 *   - 0x3363 = 0x9f  (FAE Q7 — "不需要关注")
 * ========================================================================= */
static void sc535hgs_linear_5m_60fps_4l_master_init(VI_PIPE ViPipe)
{
	sc535hgs_write_register(ViPipe, 0x2103, 0x01);
	sc535hgs_write_register(ViPipe, 0x2100, 0x00);
	sc535hgs_write_register(ViPipe, 0x36e9, 0x80);
	sc535hgs_write_register(ViPipe, 0x37f9, 0x80);
	sc535hgs_write_register(ViPipe, 0x3018, 0x7b);
	sc535hgs_write_register(ViPipe, 0x3019, 0xf0);
	sc535hgs_write_register(ViPipe, 0x301f, 0x24);
	sc535hgs_write_register(ViPipe, 0x3031, 0x0a);
	sc535hgs_write_register(ViPipe, 0x3037, 0x00);
	sc535hgs_write_register(ViPipe, 0x3058, 0x21);
	sc535hgs_write_register(ViPipe, 0x3059, 0x43);
	sc535hgs_write_register(ViPipe, 0x305a, 0x65);
	sc535hgs_write_register(ViPipe, 0x3062, 0x00);
	sc535hgs_write_register(ViPipe, 0x309f, 0xb0);
	sc535hgs_write_register(ViPipe, 0x30b8, 0x44);
	sc535hgs_write_register(ViPipe, 0x3200, 0x00);
	sc535hgs_write_register(ViPipe, 0x3201, 0x00);
	sc535hgs_write_register(ViPipe, 0x3202, 0x00);
	sc535hgs_write_register(ViPipe, 0x3203, 0x00);
	sc535hgs_write_register(ViPipe, 0x3204, 0x09);
	sc535hgs_write_register(ViPipe, 0x3205, 0x9f);
	sc535hgs_write_register(ViPipe, 0x3206, 0x08);
	sc535hgs_write_register(ViPipe, 0x3207, 0x0f);
	sc535hgs_write_register(ViPipe, 0x3208, 0x09);
	sc535hgs_write_register(ViPipe, 0x3209, 0x90);
	sc535hgs_write_register(ViPipe, 0x320a, 0x08);
	sc535hgs_write_register(ViPipe, 0x320b, 0x00);
	sc535hgs_write_register(ViPipe, 0x320c, 0x03);
	sc535hgs_write_register(ViPipe, 0x320d, 0x84);
	sc535hgs_write_register(ViPipe, 0x320e, 0x08);
	sc535hgs_write_register(ViPipe, 0x320f, 0x34);
	sc535hgs_write_register(ViPipe, 0x3210, 0x00);
	sc535hgs_write_register(ViPipe, 0x3211, 0x08);
	sc535hgs_write_register(ViPipe, 0x3212, 0x00);
	sc535hgs_write_register(ViPipe, 0x3213, 0x08);
	sc535hgs_write_register(ViPipe, 0x321f, 0x0b);
	sc535hgs_write_register(ViPipe, 0x3227, 0x00);
	sc535hgs_write_register(ViPipe, 0x322f, 0x00);
	sc535hgs_write_register(ViPipe, 0x3231, 0x00);
	sc535hgs_write_register(ViPipe, 0x3241, 0x00);
	sc535hgs_write_register(ViPipe, 0x3243, 0x03);
	sc535hgs_write_register(ViPipe, 0x3248, 0x04);
	sc535hgs_write_register(ViPipe, 0x3249, 0x0f);
	sc535hgs_write_register(ViPipe, 0x3250, 0x03);
	sc535hgs_write_register(ViPipe, 0x3271, 0x10);
	sc535hgs_write_register(ViPipe, 0x3273, 0x13);
	sc535hgs_write_register(ViPipe, 0x32c0, 0x07);
	sc535hgs_write_register(ViPipe, 0x3300, 0x04);
	sc535hgs_write_register(ViPipe, 0x3301, 0x10);
	sc535hgs_write_register(ViPipe, 0x3303, 0x24);
	sc535hgs_write_register(ViPipe, 0x3304, 0x40);
	sc535hgs_write_register(ViPipe, 0x3306, 0x58);
	sc535hgs_write_register(ViPipe, 0x3309, 0x58);
	sc535hgs_write_register(ViPipe, 0x330b, 0xb8);
	sc535hgs_write_register(ViPipe, 0x330e, 0x02);
	sc535hgs_write_register(ViPipe, 0x330f, 0x04);
	sc535hgs_write_register(ViPipe, 0x3310, 0x80);
	sc535hgs_write_register(ViPipe, 0x3311, 0x04);
	sc535hgs_write_register(ViPipe, 0x3312, 0x54);
	sc535hgs_write_register(ViPipe, 0x3313, 0x11);
	sc535hgs_write_register(ViPipe, 0x3314, 0x1c);
	sc535hgs_write_register(ViPipe, 0x3316, 0x11);
	sc535hgs_write_register(ViPipe, 0x3317, 0x5e);
	sc535hgs_write_register(ViPipe, 0x331b, 0x08);
	sc535hgs_write_register(ViPipe, 0x331c, 0xd1);
	sc535hgs_write_register(ViPipe, 0x331d, 0x3e);
	sc535hgs_write_register(ViPipe, 0x331f, 0x02);
	sc535hgs_write_register(ViPipe, 0x3320, 0xf1);
	sc535hgs_write_register(ViPipe, 0x333b, 0x3c);
	sc535hgs_write_register(ViPipe, 0x3352, 0x1e);
	sc535hgs_write_register(ViPipe, 0x3356, 0x18);
	sc535hgs_write_register(ViPipe, 0x3357, 0x1e);
	sc535hgs_write_register(ViPipe, 0x3360, 0x80);
	sc535hgs_write_register(ViPipe, 0x3361, 0x20);
	sc535hgs_write_register(ViPipe, 0x3363, 0x9f);
	sc535hgs_write_register(ViPipe, 0x3385, 0x21);
	sc535hgs_write_register(ViPipe, 0x3387, 0x39);
	sc535hgs_write_register(ViPipe, 0x33ad, 0x38);
	sc535hgs_write_register(ViPipe, 0x33af, 0x40);
	sc535hgs_write_register(ViPipe, 0x33b0, 0x00);
	sc535hgs_write_register(ViPipe, 0x33b5, 0x08);
	sc535hgs_write_register(ViPipe, 0x33b6, 0x18);
	sc535hgs_write_register(ViPipe, 0x33b8, 0x30);
	sc535hgs_write_register(ViPipe, 0x33ba, 0x40);
	sc535hgs_write_register(ViPipe, 0x33ef, 0x04);
	sc535hgs_write_register(ViPipe, 0x33f0, 0x00);
	sc535hgs_write_register(ViPipe, 0x33f8, 0x01);
	sc535hgs_write_register(ViPipe, 0x33f9, 0x00);
	sc535hgs_write_register(ViPipe, 0x33fa, 0x01);
	sc535hgs_write_register(ViPipe, 0x3406, 0x1e);
	sc535hgs_write_register(ViPipe, 0x3407, 0x2f);
	sc535hgs_write_register(ViPipe, 0x341e, 0x16);
	sc535hgs_write_register(ViPipe, 0x3420, 0x88);
	sc535hgs_write_register(ViPipe, 0x3421, 0x98);
	sc535hgs_write_register(ViPipe, 0x3422, 0xb8);
	sc535hgs_write_register(ViPipe, 0x3424, 0x30);
	sc535hgs_write_register(ViPipe, 0x3426, 0x38);
	sc535hgs_write_register(ViPipe, 0x3428, 0x40);
	sc535hgs_write_register(ViPipe, 0x342a, 0x40);
	sc535hgs_write_register(ViPipe, 0x3435, 0x07);
	sc535hgs_write_register(ViPipe, 0x3436, 0x01);
	sc535hgs_write_register(ViPipe, 0x3437, 0x21);
	sc535hgs_write_register(ViPipe, 0x3438, 0x01);
	sc535hgs_write_register(ViPipe, 0x3439, 0x21);
	sc535hgs_write_register(ViPipe, 0x343a, 0x01);
	sc535hgs_write_register(ViPipe, 0x343b, 0x21);
	sc535hgs_write_register(ViPipe, 0x343c, 0x01);
	sc535hgs_write_register(ViPipe, 0x343d, 0x1c);
	sc535hgs_write_register(ViPipe, 0x34af, 0x02);
	sc535hgs_write_register(ViPipe, 0x34f2, 0x00);
	sc535hgs_write_register(ViPipe, 0x34f3, 0x08);
	sc535hgs_write_register(ViPipe, 0x34f4, 0x18);
	sc535hgs_write_register(ViPipe, 0x34f5, 0x80);
	sc535hgs_write_register(ViPipe, 0x361a, 0x40);
	sc535hgs_write_register(ViPipe, 0x361b, 0x98);
	sc535hgs_write_register(ViPipe, 0x361f, 0x00);
	sc535hgs_write_register(ViPipe, 0x3628, 0xa0);
	sc535hgs_write_register(ViPipe, 0x3629, 0x82);
	sc535hgs_write_register(ViPipe, 0x362a, 0x00);
	sc535hgs_write_register(ViPipe, 0x3630, 0x80);
	sc535hgs_write_register(ViPipe, 0x3633, 0x44);
	sc535hgs_write_register(ViPipe, 0x3634, 0x04);
	sc535hgs_write_register(ViPipe, 0x3636, 0x53);
	sc535hgs_write_register(ViPipe, 0x3639, 0x80);
	sc535hgs_write_register(ViPipe, 0x363a, 0x06);
	sc535hgs_write_register(ViPipe, 0x363b, 0x0e);
	sc535hgs_write_register(ViPipe, 0x363c, 0x0e);
	sc535hgs_write_register(ViPipe, 0x363d, 0x08);
	sc535hgs_write_register(ViPipe, 0x363e, 0x4e);
	sc535hgs_write_register(ViPipe, 0x363f, 0x22);
	sc535hgs_write_register(ViPipe, 0x3654, 0x40);
	sc535hgs_write_register(ViPipe, 0x365c, 0x40);
	sc535hgs_write_register(ViPipe, 0x3665, 0x08);
	sc535hgs_write_register(ViPipe, 0x3666, 0x80);
	sc535hgs_write_register(ViPipe, 0x3667, 0x98);
	sc535hgs_write_register(ViPipe, 0x3668, 0xb8);
	sc535hgs_write_register(ViPipe, 0x3670, 0xc0);
	sc535hgs_write_register(ViPipe, 0x3671, 0xa8);
	sc535hgs_write_register(ViPipe, 0x3672, 0xaa);
	sc535hgs_write_register(ViPipe, 0x3676, 0x82);
	sc535hgs_write_register(ViPipe, 0x3677, 0x82);
	sc535hgs_write_register(ViPipe, 0x3678, 0x82);
	sc535hgs_write_register(ViPipe, 0x3679, 0x81);
	sc535hgs_write_register(ViPipe, 0x367a, 0x81);
	sc535hgs_write_register(ViPipe, 0x367c, 0x44);
	sc535hgs_write_register(ViPipe, 0x367d, 0x44);
	sc535hgs_write_register(ViPipe, 0x367e, 0x55);
	sc535hgs_write_register(ViPipe, 0x3680, 0x04);
	sc535hgs_write_register(ViPipe, 0x3681, 0x04);
	sc535hgs_write_register(ViPipe, 0x3682, 0x04);
	sc535hgs_write_register(ViPipe, 0x3684, 0x53);
	sc535hgs_write_register(ViPipe, 0x3685, 0x53);
	sc535hgs_write_register(ViPipe, 0x3686, 0x53);
	sc535hgs_write_register(ViPipe, 0x3699, 0x53);
	sc535hgs_write_register(ViPipe, 0x369a, 0x53);
	sc535hgs_write_register(ViPipe, 0x369b, 0x53);
	sc535hgs_write_register(ViPipe, 0x36c0, 0x88);
	sc535hgs_write_register(ViPipe, 0x36c1, 0xb8);
	sc535hgs_write_register(ViPipe, 0x36c2, 0x18);
	sc535hgs_write_register(ViPipe, 0x36c3, 0x98);
	sc535hgs_write_register(ViPipe, 0x36c8, 0x08);
	sc535hgs_write_register(ViPipe, 0x36c9, 0x38);
	sc535hgs_write_register(ViPipe, 0x36ca, 0x00);
	sc535hgs_write_register(ViPipe, 0x36cb, 0x80);
	sc535hgs_write_register(ViPipe, 0x36d2, 0x00);
	sc535hgs_write_register(ViPipe, 0x36d3, 0x00);
	sc535hgs_write_register(ViPipe, 0x36d4, 0x00);
	sc535hgs_write_register(ViPipe, 0x36ea, 0x11);
	sc535hgs_write_register(ViPipe, 0x36eb, 0x14);
	sc535hgs_write_register(ViPipe, 0x36ec, 0x42);
	sc535hgs_write_register(ViPipe, 0x36ed, 0x84);
	sc535hgs_write_register(ViPipe, 0x3718, 0x05);
	sc535hgs_write_register(ViPipe, 0x3720, 0x04);
	sc535hgs_write_register(ViPipe, 0x3722, 0xc8);
	sc535hgs_write_register(ViPipe, 0x3724, 0xa1);
	sc535hgs_write_register(ViPipe, 0x3770, 0x14);
	sc535hgs_write_register(ViPipe, 0x3771, 0x14);
	sc535hgs_write_register(ViPipe, 0x3772, 0x15);
	sc535hgs_write_register(ViPipe, 0x3778, 0xd8);
	sc535hgs_write_register(ViPipe, 0x3779, 0xd8);
	sc535hgs_write_register(ViPipe, 0x377a, 0xd8);
	sc535hgs_write_register(ViPipe, 0x37c0, 0x08);
	sc535hgs_write_register(ViPipe, 0x37c1, 0x98);
	sc535hgs_write_register(ViPipe, 0x37c4, 0x08);
	sc535hgs_write_register(ViPipe, 0x37c5, 0x38);
	sc535hgs_write_register(ViPipe, 0x37fa, 0x15);
	sc535hgs_write_register(ViPipe, 0x37fb, 0x45);
	sc535hgs_write_register(ViPipe, 0x37fc, 0x20);
	sc535hgs_write_register(ViPipe, 0x37fd, 0x04);
	sc535hgs_write_register(ViPipe, 0x3900, 0x1d);
	sc535hgs_write_register(ViPipe, 0x3901, 0x02);
	sc535hgs_write_register(ViPipe, 0x3903, 0x40);
	sc535hgs_write_register(ViPipe, 0x3904, 0x08);
	sc535hgs_write_register(ViPipe, 0x3905, 0x4d);
	sc535hgs_write_register(ViPipe, 0x3907, 0x00);
	sc535hgs_write_register(ViPipe, 0x3908, 0x40);
	sc535hgs_write_register(ViPipe, 0x391f, 0x44);
	sc535hgs_write_register(ViPipe, 0x3933, 0x80);
	sc535hgs_write_register(ViPipe, 0x3934, 0x00);
	sc535hgs_write_register(ViPipe, 0x3937, 0x74);
	sc535hgs_write_register(ViPipe, 0x393a, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e00, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e01, 0x82);
	sc535hgs_write_register(ViPipe, 0x3e02, 0xa0);	/* [7:4]=0xA → init exp=0x082A=2090=VTS-10 (max). FAE init 0xC0=2092 超 max, 已改 */
	sc535hgs_write_register(ViPipe, 0x3e03, 0x0b);
	sc535hgs_write_register(ViPipe, 0x3e08, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e09, 0x20);
	sc535hgs_write_register(ViPipe, 0x3e06, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e07, 0x80);
	sc535hgs_write_register(ViPipe, 0x3e15, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e16, 0x01);
	sc535hgs_write_register(ViPipe, 0x3e17, 0x8c);
	sc535hgs_write_register(ViPipe, 0x3e18, 0x01);
	sc535hgs_write_register(ViPipe, 0x3e19, 0x8c);
	sc535hgs_write_register(ViPipe, 0x4310, 0x00);
	sc535hgs_write_register(ViPipe, 0x4311, 0x00);
	sc535hgs_write_register(ViPipe, 0x4312, 0x00);
	sc535hgs_write_register(ViPipe, 0x4313, 0x08);
	sc535hgs_write_register(ViPipe, 0x4314, 0x01);
	sc535hgs_write_register(ViPipe, 0x4315, 0x80);
	sc535hgs_write_register(ViPipe, 0x4330, 0x50);
	sc535hgs_write_register(ViPipe, 0x4331, 0x20);
	sc535hgs_write_register(ViPipe, 0x4338, 0xae);
	sc535hgs_write_register(ViPipe, 0x4350, 0x20);
	sc535hgs_write_register(ViPipe, 0x4360, 0x0f);
	sc535hgs_write_register(ViPipe, 0x4362, 0xb8);
	sc535hgs_write_register(ViPipe, 0x4364, 0xc8);
	sc535hgs_write_register(ViPipe, 0x4365, 0x08);
	sc535hgs_write_register(ViPipe, 0x4366, 0x18);
	sc535hgs_write_register(ViPipe, 0x4368, 0x58);
	sc535hgs_write_register(ViPipe, 0x436a, 0x68);
	sc535hgs_write_register(ViPipe, 0x436b, 0x08);
	sc535hgs_write_register(ViPipe, 0x436c, 0x18);
	sc535hgs_write_register(ViPipe, 0x4370, 0x20);
	sc535hgs_write_register(ViPipe, 0x4371, 0x20);
	sc535hgs_write_register(ViPipe, 0x4372, 0x08);
	sc535hgs_write_register(ViPipe, 0x4373, 0x18);
	sc535hgs_write_register(ViPipe, 0x437a, 0x10);
	sc535hgs_write_register(ViPipe, 0x437b, 0x38);
	sc535hgs_write_register(ViPipe, 0x4380, 0x20);
	sc535hgs_write_register(ViPipe, 0x4381, 0x20);
	sc535hgs_write_register(ViPipe, 0x4382, 0x10);
	sc535hgs_write_register(ViPipe, 0x4383, 0x08);
	sc535hgs_write_register(ViPipe, 0x4384, 0x18);
	sc535hgs_write_register(ViPipe, 0x4385, 0x38);
	sc535hgs_write_register(ViPipe, 0x4503, 0x20);
	sc535hgs_write_register(ViPipe, 0x4509, 0x40);
	sc535hgs_write_register(ViPipe, 0x450a, 0x00);
	sc535hgs_write_register(ViPipe, 0x450d, 0x14);
	sc535hgs_write_register(ViPipe, 0x4800, 0x24);
	sc535hgs_write_register(ViPipe, 0x4816, 0x21);
	sc535hgs_write_register(ViPipe, 0x4837, 0x11);
	sc535hgs_write_register(ViPipe, 0x4b01, 0x11);
	sc535hgs_write_register(ViPipe, 0x4b0b, 0x00);
	sc535hgs_write_register(ViPipe, 0x5000, 0x38);
	sc535hgs_write_register(ViPipe, 0x5002, 0x00);
	sc535hgs_write_register(ViPipe, 0x502e, 0xa1);
	sc535hgs_write_register(ViPipe, 0x5030, 0x09);
	sc535hgs_write_register(ViPipe, 0x5031, 0xa0);
	sc535hgs_write_register(ViPipe, 0x5032, 0x08);
	sc535hgs_write_register(ViPipe, 0x5033, 0x10);
	sc535hgs_write_register(ViPipe, 0x5034, 0x03);
	sc535hgs_write_register(ViPipe, 0x5104, 0x14);
	sc535hgs_write_register(ViPipe, 0x5105, 0x10);
	sc535hgs_write_register(ViPipe, 0x5106, 0x03);
	sc535hgs_write_register(ViPipe, 0x5107, 0xb9);
	sc535hgs_write_register(ViPipe, 0x5780, 0x76);
	sc535hgs_write_register(ViPipe, 0x5784, 0x10);
	sc535hgs_write_register(ViPipe, 0x5785, 0x08);
	sc535hgs_write_register(ViPipe, 0x5787, 0x0a);
	sc535hgs_write_register(ViPipe, 0x5788, 0x0a);
	sc535hgs_write_register(ViPipe, 0x5789, 0x08);
	sc535hgs_write_register(ViPipe, 0x578a, 0x0a);
	sc535hgs_write_register(ViPipe, 0x578b, 0x0a);
	sc535hgs_write_register(ViPipe, 0x578c, 0x08);
	sc535hgs_write_register(ViPipe, 0x578d, 0x40);
	sc535hgs_write_register(ViPipe, 0x5790, 0x08);
	sc535hgs_write_register(ViPipe, 0x5791, 0x04);
	sc535hgs_write_register(ViPipe, 0x5792, 0x04);
	sc535hgs_write_register(ViPipe, 0x5793, 0x08);
	sc535hgs_write_register(ViPipe, 0x5794, 0x04);
	sc535hgs_write_register(ViPipe, 0x5795, 0x04);
	sc535hgs_write_register(ViPipe, 0x57a8, 0xd2);
	sc535hgs_write_register(ViPipe, 0x57aa, 0x2a);
	sc535hgs_write_register(ViPipe, 0x57ab, 0x7f);
	sc535hgs_write_register(ViPipe, 0x57ac, 0x00);
	sc535hgs_write_register(ViPipe, 0x57ad, 0x00);
	sc535hgs_write_register(ViPipe, 0x6ec0, 0x09);
	sc535hgs_write_register(ViPipe, 0x6ec1, 0x90);
	sc535hgs_write_register(ViPipe, 0x6ec2, 0x08);
	sc535hgs_write_register(ViPipe, 0x6ec3, 0x00);
	sc535hgs_write_register(ViPipe, 0x36e9, 0x04);
	sc535hgs_write_register(ViPipe, 0x37f9, 0x37);
	sc535hgs_write_register(ViPipe, 0x550e, 0x02);
	sc535hgs_write_register(ViPipe, 0x550f, 0x88);
	sc535hgs_write_register(ViPipe, 0x4412, 0x01);
	sc535hgs_write_register(ViPipe, 0x4424, 0x01);
	sc535hgs_write_register(ViPipe, 0x2100, 0x01);
	sc535hgs_write_register(ViPipe, 0x363a, 0x26);
	sc535hgs_write_register(ViPipe, 0x363a, 0x06);

	sc535hgs_default_reg_init(ViPipe);

	sc535hgs_write_register(ViPipe, 0x2100, 0x01);

	printf("ViPipe:%d,===sc535hgs 5M 60fps 4lane master 10bit LINE Init OK!===\n", ViPipe);
}

/* Slave mode: same as master but with slave sync regs (0x3222, 0x3231) */
static void sc535hgs_linear_5m_60fps_4l_slave_init(VI_PIPE ViPipe)
{
	sc535hgs_write_register(ViPipe, 0x2103, 0x01);
	sc535hgs_write_register(ViPipe, 0x2100, 0x00);
	sc535hgs_write_register(ViPipe, 0x36e9, 0x80);
	sc535hgs_write_register(ViPipe, 0x37f9, 0x80);
	sc535hgs_write_register(ViPipe, 0x3018, 0x7b);
	sc535hgs_write_register(ViPipe, 0x3019, 0xf0);
	sc535hgs_write_register(ViPipe, 0x301f, 0x24);
	sc535hgs_write_register(ViPipe, 0x3031, 0x0a);
	sc535hgs_write_register(ViPipe, 0x3037, 0x00);
	sc535hgs_write_register(ViPipe, 0x3058, 0x21);
	sc535hgs_write_register(ViPipe, 0x3059, 0x43);
	sc535hgs_write_register(ViPipe, 0x305a, 0x65);
	sc535hgs_write_register(ViPipe, 0x3062, 0x00);
	sc535hgs_write_register(ViPipe, 0x309f, 0xb0);
	sc535hgs_write_register(ViPipe, 0x30b8, 0x44);
	sc535hgs_write_register(ViPipe, 0x3200, 0x00);
	sc535hgs_write_register(ViPipe, 0x3201, 0x00);
	sc535hgs_write_register(ViPipe, 0x3202, 0x00);
	sc535hgs_write_register(ViPipe, 0x3203, 0x00);
	sc535hgs_write_register(ViPipe, 0x3204, 0x09);
	sc535hgs_write_register(ViPipe, 0x3205, 0x9f);
	sc535hgs_write_register(ViPipe, 0x3206, 0x08);
	sc535hgs_write_register(ViPipe, 0x3207, 0x0f);
	sc535hgs_write_register(ViPipe, 0x3208, 0x09);
	sc535hgs_write_register(ViPipe, 0x3209, 0x90);
	sc535hgs_write_register(ViPipe, 0x320a, 0x08);
	sc535hgs_write_register(ViPipe, 0x320b, 0x00);
	sc535hgs_write_register(ViPipe, 0x320c, 0x03);
	sc535hgs_write_register(ViPipe, 0x320d, 0x84);
	sc535hgs_write_register(ViPipe, 0x320e, 0x08);
	sc535hgs_write_register(ViPipe, 0x320f, 0x34);
	sc535hgs_write_register(ViPipe, 0x3210, 0x00);
	sc535hgs_write_register(ViPipe, 0x3211, 0x08);
	sc535hgs_write_register(ViPipe, 0x3212, 0x00);
	sc535hgs_write_register(ViPipe, 0x3213, 0x08);
	sc535hgs_write_register(ViPipe, 0x321f, 0x0b);
	sc535hgs_write_register(ViPipe, 0x3227, 0x00);
	sc535hgs_write_register(ViPipe, 0x322f, 0x00);
	sc535hgs_write_register(ViPipe, 0x3222, 0x01);
	sc535hgs_write_register(ViPipe, 0x3231, 0x08);
	sc535hgs_write_register(ViPipe, 0x3241, 0x00);
	sc535hgs_write_register(ViPipe, 0x3243, 0x03);
	sc535hgs_write_register(ViPipe, 0x3248, 0x04);
	sc535hgs_write_register(ViPipe, 0x3249, 0x0f);
	sc535hgs_write_register(ViPipe, 0x3250, 0x03);
	sc535hgs_write_register(ViPipe, 0x3271, 0x10);
	sc535hgs_write_register(ViPipe, 0x3273, 0x13);
	sc535hgs_write_register(ViPipe, 0x32c0, 0x07);
	sc535hgs_write_register(ViPipe, 0x3300, 0x04);
	sc535hgs_write_register(ViPipe, 0x3301, 0x10);
	sc535hgs_write_register(ViPipe, 0x3303, 0x24);
	sc535hgs_write_register(ViPipe, 0x3304, 0x40);
	sc535hgs_write_register(ViPipe, 0x3306, 0x58);
	sc535hgs_write_register(ViPipe, 0x3309, 0x58);
	sc535hgs_write_register(ViPipe, 0x330b, 0xb8);
	sc535hgs_write_register(ViPipe, 0x330e, 0x02);
	sc535hgs_write_register(ViPipe, 0x330f, 0x04);
	sc535hgs_write_register(ViPipe, 0x3310, 0x80);
	sc535hgs_write_register(ViPipe, 0x3311, 0x04);
	sc535hgs_write_register(ViPipe, 0x3312, 0x54);
	sc535hgs_write_register(ViPipe, 0x3313, 0x11);
	sc535hgs_write_register(ViPipe, 0x3314, 0x1c);
	sc535hgs_write_register(ViPipe, 0x3316, 0x11);
	sc535hgs_write_register(ViPipe, 0x3317, 0x5e);
	sc535hgs_write_register(ViPipe, 0x331b, 0x08);
	sc535hgs_write_register(ViPipe, 0x331c, 0xd1);
	sc535hgs_write_register(ViPipe, 0x331d, 0x3e);
	sc535hgs_write_register(ViPipe, 0x331f, 0x02);
	sc535hgs_write_register(ViPipe, 0x3320, 0xf1);
	sc535hgs_write_register(ViPipe, 0x333b, 0x3c);
	sc535hgs_write_register(ViPipe, 0x3352, 0x1e);
	sc535hgs_write_register(ViPipe, 0x3356, 0x18);
	sc535hgs_write_register(ViPipe, 0x3357, 0x1e);
	sc535hgs_write_register(ViPipe, 0x3360, 0x80);
	sc535hgs_write_register(ViPipe, 0x3361, 0x20);
	sc535hgs_write_register(ViPipe, 0x3363, 0x9f);
	sc535hgs_write_register(ViPipe, 0x3385, 0x21);
	sc535hgs_write_register(ViPipe, 0x3387, 0x39);
	sc535hgs_write_register(ViPipe, 0x33ad, 0x38);
	sc535hgs_write_register(ViPipe, 0x33af, 0x40);
	sc535hgs_write_register(ViPipe, 0x33b0, 0x00);
	sc535hgs_write_register(ViPipe, 0x33b5, 0x08);
	sc535hgs_write_register(ViPipe, 0x33b6, 0x18);
	sc535hgs_write_register(ViPipe, 0x33b8, 0x30);
	sc535hgs_write_register(ViPipe, 0x33ba, 0x40);
	sc535hgs_write_register(ViPipe, 0x33ef, 0x04);
	sc535hgs_write_register(ViPipe, 0x33f0, 0x00);
	sc535hgs_write_register(ViPipe, 0x33f8, 0x01);
	sc535hgs_write_register(ViPipe, 0x33f9, 0x00);
	sc535hgs_write_register(ViPipe, 0x33fa, 0x01);
	sc535hgs_write_register(ViPipe, 0x3406, 0x1e);
	sc535hgs_write_register(ViPipe, 0x3407, 0x2f);
	sc535hgs_write_register(ViPipe, 0x341e, 0x16);
	sc535hgs_write_register(ViPipe, 0x3420, 0x88);
	sc535hgs_write_register(ViPipe, 0x3421, 0x98);
	sc535hgs_write_register(ViPipe, 0x3422, 0xb8);
	sc535hgs_write_register(ViPipe, 0x3424, 0x30);
	sc535hgs_write_register(ViPipe, 0x3426, 0x38);
	sc535hgs_write_register(ViPipe, 0x3428, 0x40);
	sc535hgs_write_register(ViPipe, 0x342a, 0x40);
	sc535hgs_write_register(ViPipe, 0x3435, 0x07);
	sc535hgs_write_register(ViPipe, 0x3436, 0x01);
	sc535hgs_write_register(ViPipe, 0x3437, 0x21);
	sc535hgs_write_register(ViPipe, 0x3438, 0x01);
	sc535hgs_write_register(ViPipe, 0x3439, 0x21);
	sc535hgs_write_register(ViPipe, 0x343a, 0x01);
	sc535hgs_write_register(ViPipe, 0x343b, 0x21);
	sc535hgs_write_register(ViPipe, 0x343c, 0x01);
	sc535hgs_write_register(ViPipe, 0x343d, 0x1c);
	sc535hgs_write_register(ViPipe, 0x34af, 0x02);
	sc535hgs_write_register(ViPipe, 0x34f2, 0x00);
	sc535hgs_write_register(ViPipe, 0x34f3, 0x08);
	sc535hgs_write_register(ViPipe, 0x34f4, 0x18);
	sc535hgs_write_register(ViPipe, 0x34f5, 0x80);
	sc535hgs_write_register(ViPipe, 0x361a, 0x40);
	sc535hgs_write_register(ViPipe, 0x361b, 0x98);
	sc535hgs_write_register(ViPipe, 0x361f, 0x00);
	sc535hgs_write_register(ViPipe, 0x3628, 0xa0);
	sc535hgs_write_register(ViPipe, 0x3629, 0x82);
	sc535hgs_write_register(ViPipe, 0x362a, 0x00);
	sc535hgs_write_register(ViPipe, 0x3630, 0x80);
	sc535hgs_write_register(ViPipe, 0x3633, 0x44);
	sc535hgs_write_register(ViPipe, 0x3634, 0x04);
	sc535hgs_write_register(ViPipe, 0x3636, 0x53);
	sc535hgs_write_register(ViPipe, 0x3639, 0x80);
	sc535hgs_write_register(ViPipe, 0x363a, 0x06);
	sc535hgs_write_register(ViPipe, 0x363b, 0x0e);
	sc535hgs_write_register(ViPipe, 0x363c, 0x0e);
	sc535hgs_write_register(ViPipe, 0x363d, 0x08);
	sc535hgs_write_register(ViPipe, 0x363e, 0x4e);
	sc535hgs_write_register(ViPipe, 0x363f, 0x22);
	sc535hgs_write_register(ViPipe, 0x3654, 0x40);
	sc535hgs_write_register(ViPipe, 0x365c, 0x40);
	sc535hgs_write_register(ViPipe, 0x3665, 0x08);
	sc535hgs_write_register(ViPipe, 0x3666, 0x80);
	sc535hgs_write_register(ViPipe, 0x3667, 0x98);
	sc535hgs_write_register(ViPipe, 0x3668, 0xb8);
	sc535hgs_write_register(ViPipe, 0x3670, 0xc0);
	sc535hgs_write_register(ViPipe, 0x3671, 0xa8);
	sc535hgs_write_register(ViPipe, 0x3672, 0xaa);
	sc535hgs_write_register(ViPipe, 0x3676, 0x82);
	sc535hgs_write_register(ViPipe, 0x3677, 0x82);
	sc535hgs_write_register(ViPipe, 0x3678, 0x82);
	sc535hgs_write_register(ViPipe, 0x3679, 0x81);
	sc535hgs_write_register(ViPipe, 0x367a, 0x81);
	sc535hgs_write_register(ViPipe, 0x367c, 0x44);
	sc535hgs_write_register(ViPipe, 0x367d, 0x44);
	sc535hgs_write_register(ViPipe, 0x367e, 0x55);
	sc535hgs_write_register(ViPipe, 0x3680, 0x04);
	sc535hgs_write_register(ViPipe, 0x3681, 0x04);
	sc535hgs_write_register(ViPipe, 0x3682, 0x04);
	sc535hgs_write_register(ViPipe, 0x3684, 0x53);
	sc535hgs_write_register(ViPipe, 0x3685, 0x53);
	sc535hgs_write_register(ViPipe, 0x3686, 0x53);
	sc535hgs_write_register(ViPipe, 0x3699, 0x53);
	sc535hgs_write_register(ViPipe, 0x369a, 0x53);
	sc535hgs_write_register(ViPipe, 0x369b, 0x53);
	sc535hgs_write_register(ViPipe, 0x36c0, 0x88);
	sc535hgs_write_register(ViPipe, 0x36c1, 0xb8);
	sc535hgs_write_register(ViPipe, 0x36c2, 0x18);
	sc535hgs_write_register(ViPipe, 0x36c3, 0x98);
	sc535hgs_write_register(ViPipe, 0x36c8, 0x08);
	sc535hgs_write_register(ViPipe, 0x36c9, 0x38);
	sc535hgs_write_register(ViPipe, 0x36ca, 0x00);
	sc535hgs_write_register(ViPipe, 0x36cb, 0x80);
	sc535hgs_write_register(ViPipe, 0x36d2, 0x00);
	sc535hgs_write_register(ViPipe, 0x36d3, 0x00);
	sc535hgs_write_register(ViPipe, 0x36d4, 0x00);
	sc535hgs_write_register(ViPipe, 0x36ea, 0x11);
	sc535hgs_write_register(ViPipe, 0x36eb, 0x14);
	sc535hgs_write_register(ViPipe, 0x36ec, 0x42);
	sc535hgs_write_register(ViPipe, 0x36ed, 0x84);
	sc535hgs_write_register(ViPipe, 0x3718, 0x05);
	sc535hgs_write_register(ViPipe, 0x3720, 0x04);
	sc535hgs_write_register(ViPipe, 0x3722, 0xc8);
	sc535hgs_write_register(ViPipe, 0x3724, 0xa1);
	sc535hgs_write_register(ViPipe, 0x3770, 0x14);
	sc535hgs_write_register(ViPipe, 0x3771, 0x14);
	sc535hgs_write_register(ViPipe, 0x3772, 0x15);
	sc535hgs_write_register(ViPipe, 0x3778, 0xd8);
	sc535hgs_write_register(ViPipe, 0x3779, 0xd8);
	sc535hgs_write_register(ViPipe, 0x377a, 0xd8);
	sc535hgs_write_register(ViPipe, 0x37c0, 0x08);
	sc535hgs_write_register(ViPipe, 0x37c1, 0x98);
	sc535hgs_write_register(ViPipe, 0x37c4, 0x08);
	sc535hgs_write_register(ViPipe, 0x37c5, 0x38);
	sc535hgs_write_register(ViPipe, 0x37fa, 0x15);
	sc535hgs_write_register(ViPipe, 0x37fb, 0x45);
	sc535hgs_write_register(ViPipe, 0x37fc, 0x20);
	sc535hgs_write_register(ViPipe, 0x37fd, 0x04);
	sc535hgs_write_register(ViPipe, 0x3900, 0x1d);
	sc535hgs_write_register(ViPipe, 0x3901, 0x02);
	sc535hgs_write_register(ViPipe, 0x3903, 0x40);
	sc535hgs_write_register(ViPipe, 0x3904, 0x08);
	sc535hgs_write_register(ViPipe, 0x3905, 0x4d);
	sc535hgs_write_register(ViPipe, 0x3907, 0x00);
	sc535hgs_write_register(ViPipe, 0x3908, 0x40);
	sc535hgs_write_register(ViPipe, 0x391f, 0x44);
	sc535hgs_write_register(ViPipe, 0x3933, 0x80);
	sc535hgs_write_register(ViPipe, 0x3934, 0x00);
	sc535hgs_write_register(ViPipe, 0x3937, 0x74);
	sc535hgs_write_register(ViPipe, 0x393a, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e00, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e01, 0x82);
	sc535hgs_write_register(ViPipe, 0x3e02, 0xa0);	/* [7:4]=0xA → init exp=0x082A=2090=VTS-10 (max). FAE init 0xC0=2092 超 max, 已改 */
	sc535hgs_write_register(ViPipe, 0x3e03, 0x0b);
	sc535hgs_write_register(ViPipe, 0x3e08, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e09, 0x20);
	sc535hgs_write_register(ViPipe, 0x3e06, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e07, 0x80);
	sc535hgs_write_register(ViPipe, 0x3e15, 0x00);
	sc535hgs_write_register(ViPipe, 0x3e16, 0x01);
	sc535hgs_write_register(ViPipe, 0x3e17, 0x8c);
	sc535hgs_write_register(ViPipe, 0x3e18, 0x01);
	sc535hgs_write_register(ViPipe, 0x3e19, 0x8c);
	sc535hgs_write_register(ViPipe, 0x4310, 0x00);
	sc535hgs_write_register(ViPipe, 0x4311, 0x00);
	sc535hgs_write_register(ViPipe, 0x4312, 0x00);
	sc535hgs_write_register(ViPipe, 0x4313, 0x08);
	sc535hgs_write_register(ViPipe, 0x4314, 0x01);
	sc535hgs_write_register(ViPipe, 0x4315, 0x80);
	sc535hgs_write_register(ViPipe, 0x4330, 0x50);
	sc535hgs_write_register(ViPipe, 0x4331, 0x20);
	sc535hgs_write_register(ViPipe, 0x4338, 0xae);
	sc535hgs_write_register(ViPipe, 0x4350, 0x20);
	sc535hgs_write_register(ViPipe, 0x4360, 0x0f);
	sc535hgs_write_register(ViPipe, 0x4362, 0xb8);
	sc535hgs_write_register(ViPipe, 0x4364, 0xc8);
	sc535hgs_write_register(ViPipe, 0x4365, 0x08);
	sc535hgs_write_register(ViPipe, 0x4366, 0x18);
	sc535hgs_write_register(ViPipe, 0x4368, 0x58);
	sc535hgs_write_register(ViPipe, 0x436a, 0x68);
	sc535hgs_write_register(ViPipe, 0x436b, 0x08);
	sc535hgs_write_register(ViPipe, 0x436c, 0x18);
	sc535hgs_write_register(ViPipe, 0x4370, 0x20);
	sc535hgs_write_register(ViPipe, 0x4371, 0x20);
	sc535hgs_write_register(ViPipe, 0x4372, 0x08);
	sc535hgs_write_register(ViPipe, 0x4373, 0x18);
	sc535hgs_write_register(ViPipe, 0x437a, 0x10);
	sc535hgs_write_register(ViPipe, 0x437b, 0x38);
	sc535hgs_write_register(ViPipe, 0x4380, 0x20);
	sc535hgs_write_register(ViPipe, 0x4381, 0x20);
	sc535hgs_write_register(ViPipe, 0x4382, 0x10);
	sc535hgs_write_register(ViPipe, 0x4383, 0x08);
	sc535hgs_write_register(ViPipe, 0x4384, 0x18);
	sc535hgs_write_register(ViPipe, 0x4385, 0x38);
	sc535hgs_write_register(ViPipe, 0x4503, 0x20);
	sc535hgs_write_register(ViPipe, 0x4509, 0x40);
	sc535hgs_write_register(ViPipe, 0x450a, 0x00);
	sc535hgs_write_register(ViPipe, 0x450d, 0x14);
	sc535hgs_write_register(ViPipe, 0x4800, 0x24);
	sc535hgs_write_register(ViPipe, 0x4816, 0x21);
	sc535hgs_write_register(ViPipe, 0x4837, 0x11);
	sc535hgs_write_register(ViPipe, 0x4b01, 0x11);
	sc535hgs_write_register(ViPipe, 0x4b0b, 0x00);
	sc535hgs_write_register(ViPipe, 0x5000, 0x38);
	sc535hgs_write_register(ViPipe, 0x5002, 0x00);
	sc535hgs_write_register(ViPipe, 0x502e, 0xa1);
	sc535hgs_write_register(ViPipe, 0x5030, 0x09);
	sc535hgs_write_register(ViPipe, 0x5031, 0xa0);
	sc535hgs_write_register(ViPipe, 0x5032, 0x08);
	sc535hgs_write_register(ViPipe, 0x5033, 0x10);
	sc535hgs_write_register(ViPipe, 0x5034, 0x03);
	sc535hgs_write_register(ViPipe, 0x5104, 0x14);
	sc535hgs_write_register(ViPipe, 0x5105, 0x10);
	sc535hgs_write_register(ViPipe, 0x5106, 0x03);
	sc535hgs_write_register(ViPipe, 0x5107, 0xb9);
	sc535hgs_write_register(ViPipe, 0x5780, 0x76);
	sc535hgs_write_register(ViPipe, 0x5784, 0x10);
	sc535hgs_write_register(ViPipe, 0x5785, 0x08);
	sc535hgs_write_register(ViPipe, 0x5787, 0x0a);
	sc535hgs_write_register(ViPipe, 0x5788, 0x0a);
	sc535hgs_write_register(ViPipe, 0x5789, 0x08);
	sc535hgs_write_register(ViPipe, 0x578a, 0x0a);
	sc535hgs_write_register(ViPipe, 0x578b, 0x0a);
	sc535hgs_write_register(ViPipe, 0x578c, 0x08);
	sc535hgs_write_register(ViPipe, 0x578d, 0x40);
	sc535hgs_write_register(ViPipe, 0x5790, 0x08);
	sc535hgs_write_register(ViPipe, 0x5791, 0x04);
	sc535hgs_write_register(ViPipe, 0x5792, 0x04);
	sc535hgs_write_register(ViPipe, 0x5793, 0x08);
	sc535hgs_write_register(ViPipe, 0x5794, 0x04);
	sc535hgs_write_register(ViPipe, 0x5795, 0x04);
	sc535hgs_write_register(ViPipe, 0x57a8, 0xd2);
	sc535hgs_write_register(ViPipe, 0x57aa, 0x2a);
	sc535hgs_write_register(ViPipe, 0x57ab, 0x7f);
	sc535hgs_write_register(ViPipe, 0x57ac, 0x00);
	sc535hgs_write_register(ViPipe, 0x57ad, 0x00);
	sc535hgs_write_register(ViPipe, 0x6ec0, 0x09);
	sc535hgs_write_register(ViPipe, 0x6ec1, 0x90);
	sc535hgs_write_register(ViPipe, 0x6ec2, 0x08);
	sc535hgs_write_register(ViPipe, 0x6ec3, 0x00);
	sc535hgs_write_register(ViPipe, 0x36e9, 0x04);
	sc535hgs_write_register(ViPipe, 0x37f9, 0x37);
	sc535hgs_write_register(ViPipe, 0x550e, 0x02);
	sc535hgs_write_register(ViPipe, 0x550f, 0x88);
	sc535hgs_write_register(ViPipe, 0x4412, 0x01);
	sc535hgs_write_register(ViPipe, 0x4424, 0x01);
	sc535hgs_write_register(ViPipe, 0x2100, 0x01);
	sc535hgs_write_register(ViPipe, 0x363a, 0x26);
	sc535hgs_write_register(ViPipe, 0x363a, 0x06);

	sc535hgs_default_reg_init(ViPipe);

	sc535hgs_write_register(ViPipe, 0x2100, 0x01);

	printf("ViPipe:%d,===sc535hgs 5M 60fps 4lane slave 10bit LINE Init OK!===\n", ViPipe);
}
