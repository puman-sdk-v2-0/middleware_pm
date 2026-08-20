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
#include "gmax2424_cmos_ex.h"

static void gmax2424_linear_6144p18_init(VI_PIPE ViPipe);

const CVI_U32 gmax2424_addr_byte = 2;
const CVI_U32 gmax2424_data_byte = 1;
static int g_fd[VI_MAX_PIPE_NUM] = {[0 ... (VI_MAX_PIPE_NUM - 1)] = -1};

int gmax2424_i2c_init(VI_PIPE ViPipe)
{
	char acDevFile[16] = {0};
	CVI_U8 u8DevNum;

	if (g_fd[ViPipe] >= 0)
		return CVI_SUCCESS;
	int ret;

	u8DevNum = g_aunGMAX2424_BusInfo[ViPipe].s8I2cDev;
	snprintf(acDevFile, sizeof(acDevFile),  "/dev/i2c-%u", u8DevNum);

	g_fd[ViPipe] = open(acDevFile, O_RDWR, 0600);

	if (g_fd[ViPipe] < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "Open /dev/cvi_i2c_drv-%u error!\n", u8DevNum);
		return CVI_FAILURE;
	}

	ret = ioctl(g_fd[ViPipe], I2C_SLAVE_FORCE,  g_aunGmax2424_AddrInfo[ViPipe].s8I2cAddr);
	if (ret < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C_SLAVE_FORCE error!\n");
		close(g_fd[ViPipe]);
		g_fd[ViPipe] = -1;
		return ret;
	}

	return CVI_SUCCESS;
}

int gmax2424_i2c_exit(VI_PIPE ViPipe)
{
	if (g_fd[ViPipe] >= 0) {
		close(g_fd[ViPipe]);
		g_fd[ViPipe] = -1;
		return CVI_SUCCESS;
	}
	return CVI_FAILURE;
}

int gmax2424_read_register(VI_PIPE ViPipe, int addr)
{
	int ret, data;
	CVI_U8 buf[8];
	CVI_U8 idx = 0;

	if (g_fd[ViPipe] < 0)
		return CVI_FAILURE;

	if (gmax2424_addr_byte == 2)
		buf[idx++] = (addr >> 8) & 0xff;

	// add address byte 0
	buf[idx++] = addr & 0xff;

	ret = write(g_fd[ViPipe], buf, gmax2424_addr_byte);
	if (ret < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C_WRITE error!\n");
		return ret;
	}

	buf[0] = 0;
	buf[1] = 0;
	ret = read(g_fd[ViPipe], buf, gmax2424_data_byte);
	if (ret < 0) {
		CVI_TRACE_SNS(CVI_DBG_ERR, "I2C_READ error!\n");
		return ret;
	}

	// pack read back data
	data = 0;
	if (gmax2424_data_byte == 2) {
		data = buf[0] << 8;
		data += buf[1];
	} else {
		data = buf[0];
	}

	syslog(LOG_DEBUG, "i2c r 0x%x = 0x%x\n", addr, data);
	return data;
}

int gmax2424_write_register(VI_PIPE ViPipe, int addr, int data)
{
	CVI_U8 idx = 0;
	int ret;
	CVI_U8 buf[8];

	if (g_fd[ViPipe] < 0)
		return CVI_SUCCESS;

	if (gmax2424_addr_byte == 2) {
		buf[idx] = (addr >> 8) & 0xff;
		idx++;
		buf[idx] = addr & 0xff;
		idx++;
	}

	if (gmax2424_data_byte == 1) {
		buf[idx] = data & 0xff;
		idx++;
	} else {
		buf[idx] = (data >> 8) & 0xff;
		idx++;
		buf[idx] = data & 0xff;
		idx++;
	}

	ret = write(g_fd[ViPipe], buf, gmax2424_addr_byte + gmax2424_data_byte);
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

void gmax2424_standby(VI_PIPE ViPipe)
{
	/* GMAX2424 stream ctrl is 0x3000 bit0 (STREAM_EN), not OV 0x0100 */
	gmax2424_write_register(ViPipe, 0x3000, 0x00);
}

void gmax2424_restart(VI_PIPE ViPipe)
{
	/* GMAX2424 stream ctrl is 0x3000 bit0 (STREAM_EN) */
	gmax2424_write_register(ViPipe, 0x3000, 0x00);
	delay_ms(20);
	gmax2424_write_register(ViPipe, 0x3000, 0x01);
}

void gmax2424_default_reg_init(VI_PIPE ViPipe)
{
	CVI_U32 i;

	for (i = 0; i < g_pastGMAX2424[ViPipe]->astSyncInfo[0].snsCfg.u32RegNum; i++) {
		gmax2424_write_register(ViPipe,
				g_pastGMAX2424[ViPipe]->astSyncInfo[0].snsCfg.astI2cData[i].u32RegAddr,
				g_pastGMAX2424[ViPipe]->astSyncInfo[0].snsCfg.astI2cData[i].u32Data);
	}
}

void gmax2424_mirror_flip(VI_PIPE ViPipe, ISP_SNS_MIRRORFLIP_TYPE_E eSnsMirrorFlip)
{
	/* Datasheet V0.3.3 Table 29 (L4229-4240):
	 *   0x3400 bit[2:1] = image test mode (odd column),  bit0 = H flip (odd)
	 *   0x3800 bit[2:1] = image test mode (even column), bit0 = H flip (even)
	 *   0x3110 bit[6:5] = V scan direction (0=up→down, 1=down→up)
	 *   0x3110 bit0     = sub sample enable
	 * Init table (Excel V0.3.0 MIPI_10bit_1200M) sets 0x3400/0x3800 = 0x10
	 * (bit4=1, undocumented in Table 29 but Gpixel-recommended). Preserve
	 * it via hardcode rather than RMW — avoids depending on I2C read-back
	 * stability. Write 0x3110 unconditionally so MIRROR_FLIP→NORMAL clears
	 * the vflip bits (init value 0x00). */
	CVI_U8 hflip = 0;
	CVI_U8 vflip = 0;

	switch (eSnsMirrorFlip) {
	case ISP_SNS_NORMAL:
		break;
	case ISP_SNS_MIRROR:
		hflip = 1;
		break;
	case ISP_SNS_FLIP:
		vflip = 0x20;	/* bits[6:5] = 01 → down→up */
		break;
	case ISP_SNS_MIRROR_FLIP:
		hflip = 1;
		vflip = 0x20;
		break;
	default:
		return;
	}

	gmax2424_write_register(ViPipe, 0x3400, 0x10 | hflip);
	gmax2424_write_register(ViPipe, 0x3800, 0x10 | hflip);
	gmax2424_write_register(ViPipe, 0x3110, vflip);
}

#define GMAX2424_CHIP_ID_HI_ADDR		0x3107
#define GMAX2424_CHIP_ID_LO_ADDR		0x3108
#define GMAX2424_CHIP_ID			    0x9c42
/* Note: GMAX2424 has no readable chip ID register; the macros above are
 * placeholders kept for symmetry with other sensors' templates but are
 * not used by gmax2424_probe(). */

int gmax2424_probe(VI_PIPE ViPipe)
{
	/* GMAX2424 has no chip ID register (Gpixel product style).
	 * Probe relies on I2C address ACK at the kernel level; userspace
	 * just confirms the pipe index here. */
	(void) ViPipe;
	return CVI_SUCCESS;
}


void gmax2424_init(VI_PIPE ViPipe)
{
	gmax2424_i2c_init(ViPipe);

	gmax2424_linear_6144p18_init(ViPipe);

	g_pastGMAX2424[ViPipe]->bInit = CVI_TRUE;
}

/* 6144P18 = 6144x4096@18fps, MIPI 4-lane 10-bit.
 * Register table kept byte-for-byte identical to kernel mode_24m17_4l_regs[]
 * in linux_5.10/drivers/media/platform/soph/sensor/gmax2424/gmax2424.h.
 * Source of truth: GMAX2424 Pre-Datasheet V0.3.0 xlsx sheet "MIPI_10bit_1200M"
 * (731 writes, 457 unique addrs); kernel override at 0x3002 (XMASTER=1, master
 * mode + VSYNC trigger) is preserved here so userland and kernel init identically.
 * If you edit one, edit the other. */
static void gmax2424_linear_6144p18_init(VI_PIPE ViPipe)
{
	gmax2424_write_register(ViPipe, 0x3000, 0x00);
	gmax2424_write_register(ViPipe, 0x3001, 0x02);
	gmax2424_write_register(ViPipe, 0x3002, 0x31);
	gmax2424_write_register(ViPipe, 0x3003, 0x00);
	gmax2424_write_register(ViPipe, 0x3004, 0x02);
	gmax2424_write_register(ViPipe, 0x3005, 0x00);
	gmax2424_write_register(ViPipe, 0x3010, 0x00);
	gmax2424_write_register(ViPipe, 0x3011, 0x00);
	gmax2424_write_register(ViPipe, 0x3020, 0x01);
	gmax2424_write_register(ViPipe, 0x3021, 0x00);
	gmax2424_write_register(ViPipe, 0x3025, 0x02);
	gmax2424_write_register(ViPipe, 0x3060, 0x0A);
	gmax2424_write_register(ViPipe, 0x3061, 0x10);
	gmax2424_write_register(ViPipe, 0x3062, 0x00);
	gmax2424_write_register(ViPipe, 0x3070, 0x2F);
	gmax2424_write_register(ViPipe, 0x3071, 0x03);
	gmax2424_write_register(ViPipe, 0x3072, 0x2F);
	gmax2424_write_register(ViPipe, 0x3073, 0x03);
	gmax2424_write_register(ViPipe, 0x3074, 0x01);
	gmax2424_write_register(ViPipe, 0x3080, 0x0D);
	gmax2424_write_register(ViPipe, 0x3081, 0x00);
	gmax2424_write_register(ViPipe, 0x3082, 0x00);
	gmax2424_write_register(ViPipe, 0x3083, 0x17);
	gmax2424_write_register(ViPipe, 0x3084, 0x00);
	gmax2424_write_register(ViPipe, 0x3085, 0x00);
	gmax2424_write_register(ViPipe, 0x3090, 0x04);
	gmax2424_write_register(ViPipe, 0x3091, 0x00);
	gmax2424_write_register(ViPipe, 0x3092, 0x00);
	gmax2424_write_register(ViPipe, 0x3093, 0x00);
	gmax2424_write_register(ViPipe, 0x3095, 0x11);
	gmax2424_write_register(ViPipe, 0x3096, 0x00);
	gmax2424_write_register(ViPipe, 0x3097, 0x00);
	gmax2424_write_register(ViPipe, 0x3098, 0x00);
	gmax2424_write_register(ViPipe, 0x309A, 0x1B);
	gmax2424_write_register(ViPipe, 0x309B, 0x00);
	gmax2424_write_register(ViPipe, 0x309C, 0x00);
	gmax2424_write_register(ViPipe, 0x309D, 0x00);
	gmax2424_write_register(ViPipe, 0x30B2, 0x00);
	gmax2424_write_register(ViPipe, 0x30B3, 0x10);
	gmax2424_write_register(ViPipe, 0x30C0, 0x72);
	gmax2424_write_register(ViPipe, 0x30C1, 0x7E);
	gmax2424_write_register(ViPipe, 0x3100, 0x02);
	gmax2424_write_register(ViPipe, 0x3101, 0x00);
	gmax2424_write_register(ViPipe, 0x3103, 0x00);
	gmax2424_write_register(ViPipe, 0x3110, 0x00);
	gmax2424_write_register(ViPipe, 0x3111, 0x00);
	gmax2424_write_register(ViPipe, 0x3112, 0x00);
	gmax2424_write_register(ViPipe, 0x3113, 0x00);
	gmax2424_write_register(ViPipe, 0x3118, 0x00);
	gmax2424_write_register(ViPipe, 0x3119, 0x00);
	gmax2424_write_register(ViPipe, 0x311A, 0x00);
	gmax2424_write_register(ViPipe, 0x311B, 0x00);
	gmax2424_write_register(ViPipe, 0x3120, 0x00);
	gmax2424_write_register(ViPipe, 0x3121, 0x00);
	gmax2424_write_register(ViPipe, 0x3122, 0x00);
	gmax2424_write_register(ViPipe, 0x3123, 0x00);
	gmax2424_write_register(ViPipe, 0x3130, 0x00);
	gmax2424_write_register(ViPipe, 0x3131, 0x10);
	gmax2424_write_register(ViPipe, 0x3132, 0x00);
	gmax2424_write_register(ViPipe, 0x3133, 0x00);
	gmax2424_write_register(ViPipe, 0x3134, 0x00);
	gmax2424_write_register(ViPipe, 0x3135, 0x00);
	gmax2424_write_register(ViPipe, 0x3136, 0x00);
	gmax2424_write_register(ViPipe, 0x3137, 0x00);
	gmax2424_write_register(ViPipe, 0x3138, 0x00);
	gmax2424_write_register(ViPipe, 0x3139, 0x00);
	gmax2424_write_register(ViPipe, 0x313A, 0x00);
	gmax2424_write_register(ViPipe, 0x313B, 0x00);
	gmax2424_write_register(ViPipe, 0x313C, 0x00);
	gmax2424_write_register(ViPipe, 0x313D, 0x00);
	gmax2424_write_register(ViPipe, 0x313E, 0x00);
	gmax2424_write_register(ViPipe, 0x313F, 0x00);
	gmax2424_write_register(ViPipe, 0x3230, 0x38);
	gmax2424_write_register(ViPipe, 0x3231, 0x00);
	gmax2424_write_register(ViPipe, 0x3232, 0x00);
	gmax2424_write_register(ViPipe, 0x3233, 0x00);
	gmax2424_write_register(ViPipe, 0x3234, 0x00);
	gmax2424_write_register(ViPipe, 0x3235, 0x00);
	gmax2424_write_register(ViPipe, 0x3236, 0x00);
	gmax2424_write_register(ViPipe, 0x3237, 0x00);
	gmax2424_write_register(ViPipe, 0x3238, 0x00);
	gmax2424_write_register(ViPipe, 0x3239, 0x00);
	gmax2424_write_register(ViPipe, 0x323A, 0x00);
	gmax2424_write_register(ViPipe, 0x323B, 0x00);
	gmax2424_write_register(ViPipe, 0x323C, 0x00);
	gmax2424_write_register(ViPipe, 0x323D, 0x00);
	gmax2424_write_register(ViPipe, 0x323E, 0x00);
	gmax2424_write_register(ViPipe, 0x323F, 0x00);
	gmax2424_write_register(ViPipe, 0x3330, 0x00);
	gmax2424_write_register(ViPipe, 0x3331, 0x01);
	gmax2424_write_register(ViPipe, 0x3341, 0x00);
	gmax2424_write_register(ViPipe, 0x3351, 0x01);
	gmax2424_write_register(ViPipe, 0x3352, 0x00);
	gmax2424_write_register(ViPipe, 0x3353, 0x01);
	gmax2424_write_register(ViPipe, 0x3354, 0x00);
	gmax2424_write_register(ViPipe, 0x3355, 0x01);
	gmax2424_write_register(ViPipe, 0x3356, 0x00);
	gmax2424_write_register(ViPipe, 0x3357, 0x37);
	gmax2424_write_register(ViPipe, 0x3358, 0x00);
	gmax2424_write_register(ViPipe, 0x3359, 0x38);
	gmax2424_write_register(ViPipe, 0x335A, 0x10);
	gmax2424_write_register(ViPipe, 0x335B, 0x32);
	gmax2424_write_register(ViPipe, 0x335C, 0x00);
	gmax2424_write_register(ViPipe, 0x335D, 0x33);
	gmax2424_write_register(ViPipe, 0x335E, 0x00);
	gmax2424_write_register(ViPipe, 0x335F, 0x34);
	gmax2424_write_register(ViPipe, 0x3360, 0x00);
	gmax2424_write_register(ViPipe, 0x3370, 0x00);
	gmax2424_write_register(ViPipe, 0x3371, 0x00);
	gmax2424_write_register(ViPipe, 0x3372, 0x00);
	gmax2424_write_register(ViPipe, 0x3383, 0x00);
	gmax2424_write_register(ViPipe, 0x3384, 0x01);
	gmax2424_write_register(ViPipe, 0x3385, 0x01);
	gmax2424_write_register(ViPipe, 0x3390, 0x04);
	gmax2424_write_register(ViPipe, 0x3391, 0x04);
	gmax2424_write_register(ViPipe, 0x3394, 0x04);
	gmax2424_write_register(ViPipe, 0x3395, 0x00);
	gmax2424_write_register(ViPipe, 0x3396, 0x04);
	gmax2424_write_register(ViPipe, 0x3397, 0x00);
	gmax2424_write_register(ViPipe, 0x3398, 0x04);
	gmax2424_write_register(ViPipe, 0x3399, 0x00);
	gmax2424_write_register(ViPipe, 0x339A, 0x04);
	gmax2424_write_register(ViPipe, 0x339B, 0x00);
	gmax2424_write_register(ViPipe, 0x33B0, 0x02);
	gmax2424_write_register(ViPipe, 0x33B1, 0x02);
	gmax2424_write_register(ViPipe, 0x33B2, 0x00);
	gmax2424_write_register(ViPipe, 0x33B3, 0x04);
	gmax2424_write_register(ViPipe, 0x33B4, 0x04);
	gmax2424_write_register(ViPipe, 0x33B5, 0x00);
	gmax2424_write_register(ViPipe, 0x33B6, 0x04);
	gmax2424_write_register(ViPipe, 0x33B7, 0x04);
	gmax2424_write_register(ViPipe, 0x33B8, 0x00);
	gmax2424_write_register(ViPipe, 0x33D0, 0x00);
	gmax2424_write_register(ViPipe, 0x33E1, 0x00);
	gmax2424_write_register(ViPipe, 0x33E2, 0x03);
	gmax2424_write_register(ViPipe, 0x33E8, 0xC0);
	gmax2424_write_register(ViPipe, 0x33E9, 0x64);
	gmax2424_write_register(ViPipe, 0x33EA, 0x12);
	gmax2424_write_register(ViPipe, 0x33EB, 0x00);
	gmax2424_write_register(ViPipe, 0x33EC, 0x00);
	gmax2424_write_register(ViPipe, 0x33ED, 0x04);
	gmax2424_write_register(ViPipe, 0x33EF, 0x00);
	gmax2424_write_register(ViPipe, 0x33F0, 0x00);
	gmax2424_write_register(ViPipe, 0x3400, 0x10);
	gmax2424_write_register(ViPipe, 0x3401, 0xD0);
	gmax2424_write_register(ViPipe, 0x3402, 0x80);
	gmax2424_write_register(ViPipe, 0x3403, 0x00);
	gmax2424_write_register(ViPipe, 0x3404, 0x00);
	gmax2424_write_register(ViPipe, 0x3405, 0x00);
	gmax2424_write_register(ViPipe, 0x3406, 0x01);
	gmax2424_write_register(ViPipe, 0x3407, 0x00);
	gmax2424_write_register(ViPipe, 0x3408, 0x20);
	gmax2424_write_register(ViPipe, 0x3409, 0x00);
	gmax2424_write_register(ViPipe, 0x340B, 0x00);
	gmax2424_write_register(ViPipe, 0x340C, 0x00);
	gmax2424_write_register(ViPipe, 0x340D, 0x00);
	gmax2424_write_register(ViPipe, 0x3412, 0x02);
	gmax2424_write_register(ViPipe, 0x3413, 0x28);
	gmax2424_write_register(ViPipe, 0x3414, 0x00);
	gmax2424_write_register(ViPipe, 0x3415, 0x55);
	gmax2424_write_register(ViPipe, 0x3416, 0x55);
	gmax2424_write_register(ViPipe, 0x3417, 0x05);
	gmax2424_write_register(ViPipe, 0x3418, 0x00);
	gmax2424_write_register(ViPipe, 0x3419, 0x00);
	gmax2424_write_register(ViPipe, 0x341A, 0x00);
	gmax2424_write_register(ViPipe, 0x341B, 0x00);
	gmax2424_write_register(ViPipe, 0x342C, 0x00);
	gmax2424_write_register(ViPipe, 0x342D, 0x18);
	gmax2424_write_register(ViPipe, 0x342E, 0x00);
	gmax2424_write_register(ViPipe, 0x342F, 0x00);
	gmax2424_write_register(ViPipe, 0x3430, 0x01);
	gmax2424_write_register(ViPipe, 0x3431, 0x00);
	gmax2424_write_register(ViPipe, 0x3432, 0x00);
	gmax2424_write_register(ViPipe, 0x3433, 0x00);
	gmax2424_write_register(ViPipe, 0x3434, 0x00);
	gmax2424_write_register(ViPipe, 0x3435, 0x00);
	gmax2424_write_register(ViPipe, 0x3436, 0x00);
	gmax2424_write_register(ViPipe, 0x3437, 0x00);
	gmax2424_write_register(ViPipe, 0x3438, 0x01);
	gmax2424_write_register(ViPipe, 0x3439, 0x00);
	gmax2424_write_register(ViPipe, 0x343A, 0x35);
	gmax2424_write_register(ViPipe, 0x343B, 0x04);
	gmax2424_write_register(ViPipe, 0x343C, 0x00);
	gmax2424_write_register(ViPipe, 0x343D, 0x00);
	gmax2424_write_register(ViPipe, 0x343E, 0x00);
	gmax2424_write_register(ViPipe, 0x3441, 0x00);
	gmax2424_write_register(ViPipe, 0x3442, 0x00);
	gmax2424_write_register(ViPipe, 0x3443, 0x00);
	gmax2424_write_register(ViPipe, 0x3444, 0x80);
	gmax2424_write_register(ViPipe, 0x3445, 0x00);
	gmax2424_write_register(ViPipe, 0x3446, 0x00);
	gmax2424_write_register(ViPipe, 0x3449, 0x00);
	gmax2424_write_register(ViPipe, 0x344A, 0x00);
	gmax2424_write_register(ViPipe, 0x344B, 0x00);
	gmax2424_write_register(ViPipe, 0x344C, 0x80);
	gmax2424_write_register(ViPipe, 0x344D, 0x00);
	gmax2424_write_register(ViPipe, 0x344E, 0x00);
	gmax2424_write_register(ViPipe, 0x3800, 0x10);
	gmax2424_write_register(ViPipe, 0x3801, 0xD0);
	gmax2424_write_register(ViPipe, 0x3802, 0x80);
	gmax2424_write_register(ViPipe, 0x3803, 0x00);
	gmax2424_write_register(ViPipe, 0x3804, 0x00);
	gmax2424_write_register(ViPipe, 0x3805, 0x00);
	gmax2424_write_register(ViPipe, 0x3806, 0x01);
	gmax2424_write_register(ViPipe, 0x3807, 0x00);
	gmax2424_write_register(ViPipe, 0x3808, 0x20);
	gmax2424_write_register(ViPipe, 0x3809, 0x00);
	gmax2424_write_register(ViPipe, 0x380B, 0x00);
	gmax2424_write_register(ViPipe, 0x380C, 0x00);
	gmax2424_write_register(ViPipe, 0x380D, 0x00);
	gmax2424_write_register(ViPipe, 0x3812, 0x02);
	gmax2424_write_register(ViPipe, 0x3813, 0x28);
	gmax2424_write_register(ViPipe, 0x3814, 0x00);
	gmax2424_write_register(ViPipe, 0x3815, 0x55);
	gmax2424_write_register(ViPipe, 0x3816, 0x55);
	gmax2424_write_register(ViPipe, 0x3817, 0x05);
	gmax2424_write_register(ViPipe, 0x3818, 0x00);
	gmax2424_write_register(ViPipe, 0x3819, 0x00);
	gmax2424_write_register(ViPipe, 0x381A, 0x00);
	gmax2424_write_register(ViPipe, 0x381B, 0x00);
	gmax2424_write_register(ViPipe, 0x382C, 0x00);
	gmax2424_write_register(ViPipe, 0x382D, 0x18);
	gmax2424_write_register(ViPipe, 0x382E, 0x00);
	gmax2424_write_register(ViPipe, 0x382F, 0x00);
	gmax2424_write_register(ViPipe, 0x3830, 0x01);
	gmax2424_write_register(ViPipe, 0x3831, 0x00);
	gmax2424_write_register(ViPipe, 0x3832, 0x00);
	gmax2424_write_register(ViPipe, 0x3833, 0x00);
	gmax2424_write_register(ViPipe, 0x3834, 0x00);
	gmax2424_write_register(ViPipe, 0x3835, 0x00);
	gmax2424_write_register(ViPipe, 0x3836, 0x00);
	gmax2424_write_register(ViPipe, 0x3837, 0x00);
	gmax2424_write_register(ViPipe, 0x3838, 0x01);
	gmax2424_write_register(ViPipe, 0x3839, 0x00);
	gmax2424_write_register(ViPipe, 0x383A, 0x35);
	gmax2424_write_register(ViPipe, 0x383B, 0x04);
	gmax2424_write_register(ViPipe, 0x383C, 0x00);
	gmax2424_write_register(ViPipe, 0x383D, 0x00);
	gmax2424_write_register(ViPipe, 0x383E, 0x00);
	gmax2424_write_register(ViPipe, 0x3841, 0x00);
	gmax2424_write_register(ViPipe, 0x3842, 0x00);
	gmax2424_write_register(ViPipe, 0x3843, 0x00);
	gmax2424_write_register(ViPipe, 0x3844, 0x80);
	gmax2424_write_register(ViPipe, 0x3845, 0x00);
	gmax2424_write_register(ViPipe, 0x3846, 0x00);
	gmax2424_write_register(ViPipe, 0x3849, 0x00);
	gmax2424_write_register(ViPipe, 0x384A, 0x00);
	gmax2424_write_register(ViPipe, 0x384B, 0x00);
	gmax2424_write_register(ViPipe, 0x384C, 0x80);
	gmax2424_write_register(ViPipe, 0x384D, 0x00);
	gmax2424_write_register(ViPipe, 0x384E, 0x00);
	gmax2424_write_register(ViPipe, 0x3C00, 0x01);
	gmax2424_write_register(ViPipe, 0x3C01, 0x02);
	gmax2424_write_register(ViPipe, 0x3C02, 0x02);
	gmax2424_write_register(ViPipe, 0x3C03, 0x00);
	gmax2424_write_register(ViPipe, 0x3C04, 0x03);
	gmax2424_write_register(ViPipe, 0x3C05, 0x01);
	gmax2424_write_register(ViPipe, 0x3C06, 0x00);
	gmax2424_write_register(ViPipe, 0x3C07, 0x00);
	gmax2424_write_register(ViPipe, 0x3C09, 0x08);
	gmax2424_write_register(ViPipe, 0x3C0A, 0x00);
	gmax2424_write_register(ViPipe, 0x3C0B, 0x3F);
	gmax2424_write_register(ViPipe, 0x3C0C, 0x01);
	gmax2424_write_register(ViPipe, 0x3C0D, 0x0F);
	gmax2424_write_register(ViPipe, 0x3C0E, 0x00);
	gmax2424_write_register(ViPipe, 0x3C0F, 0x09);
	gmax2424_write_register(ViPipe, 0x3C10, 0x01);
	gmax2424_write_register(ViPipe, 0x3C11, 0x01);
	gmax2424_write_register(ViPipe, 0x3C12, 0x00);
	gmax2424_write_register(ViPipe, 0x3C13, 0x00);
	gmax2424_write_register(ViPipe, 0x3C14, 0x6E);
	gmax2424_write_register(ViPipe, 0x3C15, 0x08);
	gmax2424_write_register(ViPipe, 0x3C16, 0x04);
	gmax2424_write_register(ViPipe, 0x3C17, 0x00);
	gmax2424_write_register(ViPipe, 0x3C18, 0x08);
	gmax2424_write_register(ViPipe, 0x3C19, 0x07);
	gmax2424_write_register(ViPipe, 0x3C1A, 0x10);
	gmax2424_write_register(ViPipe, 0x3C1B, 0x07);
	gmax2424_write_register(ViPipe, 0x3C1C, 0x27);
	gmax2424_write_register(ViPipe, 0x3C1D, 0x00);
	gmax2424_write_register(ViPipe, 0x3C1E, 0x0B);
	gmax2424_write_register(ViPipe, 0x3C1F, 0x09);
	gmax2424_write_register(ViPipe, 0x3C20, 0x05);
	gmax2424_write_register(ViPipe, 0x3C21, 0x06);
	gmax2424_write_register(ViPipe, 0x3C22, 0x96);
	gmax2424_write_register(ViPipe, 0x3C23, 0x06);
	gmax2424_write_register(ViPipe, 0x3C24, 0x02);
	gmax2424_write_register(ViPipe, 0x3C26, 0x1F);
	gmax2424_write_register(ViPipe, 0x3C27, 0x1F);
	gmax2424_write_register(ViPipe, 0x3C28, 0x07);
	gmax2424_write_register(ViPipe, 0x3C29, 0x07);
	gmax2424_write_register(ViPipe, 0x3C2A, 0x04);
	gmax2424_write_register(ViPipe, 0x3C2B, 0x04);
	gmax2424_write_register(ViPipe, 0x3C2C, 0x04);
	gmax2424_write_register(ViPipe, 0x3C2D, 0x04);
	gmax2424_write_register(ViPipe, 0x3C2E, 0x00);
	gmax2424_write_register(ViPipe, 0x3C2F, 0x00);
	gmax2424_write_register(ViPipe, 0x3C32, 0x16);
	gmax2424_write_register(ViPipe, 0x3C33, 0x0A);
	gmax2424_write_register(ViPipe, 0x3C34, 0x0A);
	gmax2424_write_register(ViPipe, 0x3C35, 0x05);
	gmax2424_write_register(ViPipe, 0x3C36, 0x05);
	gmax2424_write_register(ViPipe, 0x3C37, 0x00);
	gmax2424_write_register(ViPipe, 0x3C38, 0x18);
	gmax2424_write_register(ViPipe, 0x3C40, 0x00);
	gmax2424_write_register(ViPipe, 0x3C41, 0x00);
	gmax2424_write_register(ViPipe, 0x3C42, 0x00);
	gmax2424_write_register(ViPipe, 0x3C43, 0x00);
	gmax2424_write_register(ViPipe, 0x3C44, 0x00);
	gmax2424_write_register(ViPipe, 0x3C45, 0x00);
	gmax2424_write_register(ViPipe, 0x3C46, 0x00);
	gmax2424_write_register(ViPipe, 0x3C47, 0x00);
	gmax2424_write_register(ViPipe, 0x4400, 0x00);
	gmax2424_write_register(ViPipe, 0x4401, 0x01);
	gmax2424_write_register(ViPipe, 0x4403, 0x00);
	gmax2424_write_register(ViPipe, 0x4404, 0x00);
	gmax2424_write_register(ViPipe, 0x4405, 0x00);
	gmax2424_write_register(ViPipe, 0x4406, 0x00);
	gmax2424_write_register(ViPipe, 0x4407, 0xFD);
	gmax2424_write_register(ViPipe, 0x4408, 0x00);
	gmax2424_write_register(ViPipe, 0x4409, 0x01);
	gmax2424_write_register(ViPipe, 0x4410, 0x00);
	gmax2424_write_register(ViPipe, 0x4411, 0x00);
	gmax2424_write_register(ViPipe, 0x4440, 0x00);
	gmax2424_write_register(ViPipe, 0x4C00, 0x00);
	gmax2424_write_register(ViPipe, 0x4C01, 0x00);
	gmax2424_write_register(ViPipe, 0x4C02, 0x01);
	gmax2424_write_register(ViPipe, 0x4C08, 0x00);
	gmax2424_write_register(ViPipe, 0x4C09, 0x00);
	gmax2424_write_register(ViPipe, 0x4C0B, 0x00);
	gmax2424_write_register(ViPipe, 0x4C0C, 0x00);
	gmax2424_write_register(ViPipe, 0x4C0D, 0x04);
	gmax2424_write_register(ViPipe, 0x4C0E, 0x00);
	gmax2424_write_register(ViPipe, 0x4C0F, 0x00);
	gmax2424_write_register(ViPipe, 0x4C10, 0x00);
	gmax2424_write_register(ViPipe, 0x4C14, 0x10);
	gmax2424_write_register(ViPipe, 0x4C15, 0x27);
	gmax2424_write_register(ViPipe, 0x4C20, 0x00);
	gmax2424_write_register(ViPipe, 0x4C21, 0x01);
	gmax2424_write_register(ViPipe, 0x4C22, 0x02);
	gmax2424_write_register(ViPipe, 0x4C23, 0x03);
	gmax2424_write_register(ViPipe, 0x4C24, 0x04);
	gmax2424_write_register(ViPipe, 0x4C25, 0x05);
	gmax2424_write_register(ViPipe, 0x4C26, 0x06);
	gmax2424_write_register(ViPipe, 0x4C27, 0x07);
	gmax2424_write_register(ViPipe, 0x4C28, 0x08);
	gmax2424_write_register(ViPipe, 0x4C29, 0x09);
	gmax2424_write_register(ViPipe, 0x4C2A, 0x0A);
	gmax2424_write_register(ViPipe, 0x4C2B, 0x0B);
	gmax2424_write_register(ViPipe, 0x4C2C, 0x0C);
	gmax2424_write_register(ViPipe, 0x4C2D, 0x0D);
	gmax2424_write_register(ViPipe, 0x4C2E, 0x0E);
	gmax2424_write_register(ViPipe, 0x4C2F, 0x0F);
	gmax2424_write_register(ViPipe, 0x4C30, 0x10);
	gmax2424_write_register(ViPipe, 0x4C31, 0x11);
	gmax2424_write_register(ViPipe, 0x4C32, 0x12);
	gmax2424_write_register(ViPipe, 0x4C40, 0x01);
	gmax2424_write_register(ViPipe, 0x4C41, 0x19);
	gmax2424_write_register(ViPipe, 0x4C42, 0x19);
	gmax2424_write_register(ViPipe, 0x4C43, 0x19);
	gmax2424_write_register(ViPipe, 0x4C44, 0x19);
	gmax2424_write_register(ViPipe, 0x4C45, 0x19);
	gmax2424_write_register(ViPipe, 0x4C46, 0x19);
	gmax2424_write_register(ViPipe, 0x4C47, 0x19);
	gmax2424_write_register(ViPipe, 0x4C48, 0x19);
	gmax2424_write_register(ViPipe, 0x4C49, 0x19);
	gmax2424_write_register(ViPipe, 0x4C4A, 0x19);
	gmax2424_write_register(ViPipe, 0x4C4B, 0x19);
	gmax2424_write_register(ViPipe, 0x4C4C, 0x19);
	gmax2424_write_register(ViPipe, 0x4C4D, 0x19);
	gmax2424_write_register(ViPipe, 0x4C4E, 0x7D);
	gmax2424_write_register(ViPipe, 0x4C4F, 0x19);
	gmax2424_write_register(ViPipe, 0x4C50, 0x19);
	gmax2424_write_register(ViPipe, 0x4C51, 0x7D);
	gmax2424_write_register(ViPipe, 0x4C52, 0x19);
	gmax2424_write_register(ViPipe, 0x4C53, 0x19);
	gmax2424_write_register(ViPipe, 0x4C54, 0x7D);
	gmax2424_write_register(ViPipe, 0x4C55, 0x19);
	gmax2424_write_register(ViPipe, 0x4C60, 0x1B);
	gmax2424_write_register(ViPipe, 0x4C61, 0x1B);
	gmax2424_write_register(ViPipe, 0x5000, 0x30);
	gmax2424_write_register(ViPipe, 0x5001, 0x13);
	gmax2424_write_register(ViPipe, 0x5002, 0x43);
	gmax2424_write_register(ViPipe, 0x5003, 0x27);
	gmax2424_write_register(ViPipe, 0x5004, 0x48);
	gmax2424_write_register(ViPipe, 0x5005, 0x00);
	gmax2424_write_register(ViPipe, 0x5006, 0x00);
	gmax2424_write_register(ViPipe, 0x5007, 0x4F);
	gmax2424_write_register(ViPipe, 0x5008, 0x49);
	gmax2424_write_register(ViPipe, 0x5009, 0x49);
	gmax2424_write_register(ViPipe, 0x500A, 0x53);
	gmax2424_write_register(ViPipe, 0x500B, 0x49);
	gmax2424_write_register(ViPipe, 0x500C, 0x49);
	gmax2424_write_register(ViPipe, 0x500D, 0x28);
	gmax2424_write_register(ViPipe, 0x500E, 0x20);
	gmax2424_write_register(ViPipe, 0x500F, 0x62);
	gmax2424_write_register(ViPipe, 0x5010, 0xAA);
	gmax2424_write_register(ViPipe, 0x5011, 0x00);
	gmax2424_write_register(ViPipe, 0x5012, 0x7F);
	gmax2424_write_register(ViPipe, 0x5013, 0x13);
	gmax2424_write_register(ViPipe, 0x5014, 0x13);
	gmax2424_write_register(ViPipe, 0x5015, 0x27);
	gmax2424_write_register(ViPipe, 0x5016, 0x0E);
	gmax2424_write_register(ViPipe, 0x5017, 0x7D);
	gmax2424_write_register(ViPipe, 0x5018, 0xE0);
	gmax2424_write_register(ViPipe, 0x5019, 0xF4);
	gmax2424_write_register(ViPipe, 0x501A, 0x53);
	gmax2424_write_register(ViPipe, 0x501B, 0xBF);
	gmax2424_write_register(ViPipe, 0x501C, 0x42);
	gmax2424_write_register(ViPipe, 0x501D, 0x41);
	gmax2424_write_register(ViPipe, 0x501E, 0x5D);
	gmax2424_write_register(ViPipe, 0x501F, 0x15);
	gmax2424_write_register(ViPipe, 0x5020, 0x0B);
	gmax2424_write_register(ViPipe, 0x5021, 0x14);
	gmax2424_write_register(ViPipe, 0x5022, 0x05);
	gmax2424_write_register(ViPipe, 0x5023, 0x00);
	gmax2424_write_register(ViPipe, 0x5024, 0x70);
	gmax2424_write_register(ViPipe, 0x5100, 0x7B);
	gmax2424_write_register(ViPipe, 0x5101, 0x01);
	gmax2424_write_register(ViPipe, 0x5200, 0x20);
	gmax2424_write_register(ViPipe, 0x5201, 0x20);
	gmax2424_write_register(ViPipe, 0x5202, 0x08);
	gmax2424_write_register(ViPipe, 0x5400, 0xA4);
	gmax2424_write_register(ViPipe, 0x5401, 0xA2);
	gmax2424_write_register(ViPipe, 0x5402, 0x9E);
	gmax2424_write_register(ViPipe, 0x5403, 0x98);
	gmax2424_write_register(ViPipe, 0x5404, 0xDB);
	gmax2424_write_register(ViPipe, 0x5405, 0xDB);
	gmax2424_write_register(ViPipe, 0x5406, 0x3F);
	gmax2424_write_register(ViPipe, 0x5407, 0x3F);
	gmax2424_write_register(ViPipe, 0x5408, 0x60);
	gmax2424_write_register(ViPipe, 0x5409, 0x3B);
	gmax2424_write_register(ViPipe, 0x540A, 0x20);
	gmax2424_write_register(ViPipe, 0x540B, 0x60);
	gmax2424_write_register(ViPipe, 0x540C, 0x7C);
	gmax2424_write_register(ViPipe, 0x540D, 0x4F);
	gmax2424_write_register(ViPipe, 0x540E, 0x7C);
	gmax2424_write_register(ViPipe, 0x540F, 0x4F);
	gmax2424_write_register(ViPipe, 0x5410, 0x7C);
	gmax2424_write_register(ViPipe, 0x5411, 0x18);
	gmax2424_write_register(ViPipe, 0x5412, 0x1A);
	gmax2424_write_register(ViPipe, 0x5413, 0xFE);
	gmax2424_write_register(ViPipe, 0x5414, 0x54);
	gmax2424_write_register(ViPipe, 0x5415, 0x3B);
	gmax2424_write_register(ViPipe, 0x5800, 0x0B);
	gmax2424_write_register(ViPipe, 0x5801, 0x00);
	gmax2424_write_register(ViPipe, 0x5802, 0x00);
	gmax2424_write_register(ViPipe, 0x5805, 0x01);
	gmax2424_write_register(ViPipe, 0x5808, 0x04);
	gmax2424_write_register(ViPipe, 0x5809, 0x00);
	gmax2424_write_register(ViPipe, 0x580A, 0x00);
	gmax2424_write_register(ViPipe, 0x4800, 0x01);
	gmax2424_write_register(ViPipe, 0x4801, 0x00);
	gmax2424_write_register(ViPipe, 0x4802, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x01);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x62);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x02);
	gmax2424_write_register(ViPipe, 0x4810, 0x4C);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x03);
	gmax2424_write_register(ViPipe, 0x4810, 0x80);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x01);
	gmax2424_write_register(ViPipe, 0x4810, 0x20);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x03);
	gmax2424_write_register(ViPipe, 0x4810, 0xC0);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x03);
	gmax2424_write_register(ViPipe, 0x4810, 0xC0);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x52);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x01);
	gmax2424_write_register(ViPipe, 0x4810, 0x41);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x03);
	gmax2424_write_register(ViPipe, 0x4810, 0x40);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x02);
	gmax2424_write_register(ViPipe, 0x4810, 0x10);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x03);
	gmax2424_write_register(ViPipe, 0x4810, 0x40);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x03);
	gmax2424_write_register(ViPipe, 0x4810, 0x80);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x03);
	gmax2424_write_register(ViPipe, 0x4810, 0xC0);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x01);
	gmax2424_write_register(ViPipe, 0x4810, 0x60);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0F);
	gmax2424_write_register(ViPipe, 0x4800, 0x00);
	gmax2424_write_register(ViPipe, 0x4800, 0x21);
	gmax2424_write_register(ViPipe, 0x4801, 0x00);
	gmax2424_write_register(ViPipe, 0x4802, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x01);
	gmax2424_write_register(ViPipe, 0x4812, 0x0F);
	gmax2424_write_register(ViPipe, 0x4811, 0x94);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x1C);
	gmax2424_write_register(ViPipe, 0x4811, 0x02);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x26);
	gmax2424_write_register(ViPipe, 0x4811, 0x10);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x3C);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x14);
	gmax2424_write_register(ViPipe, 0x4811, 0x08);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x24);
	gmax2424_write_register(ViPipe, 0x4811, 0x80);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x24);
	gmax2424_write_register(ViPipe, 0x4811, 0x08);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x34);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x1C);
	gmax2424_write_register(ViPipe, 0x4811, 0x01);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x04);
	gmax2424_write_register(ViPipe, 0x4811, 0x40);
	gmax2424_write_register(ViPipe, 0x4810, 0x40);
	gmax2424_write_register(ViPipe, 0x4812, 0x24);
	gmax2424_write_register(ViPipe, 0x4811, 0x08);
	gmax2424_write_register(ViPipe, 0x4810, 0x40);
	gmax2424_write_register(ViPipe, 0x4812, 0x04);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x20);
	gmax2424_write_register(ViPipe, 0x4812, 0x0C);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x20);
	gmax2424_write_register(ViPipe, 0x4812, 0x28);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x38);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x04);
	gmax2424_write_register(ViPipe, 0x4811, 0x40);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x04);
	gmax2424_write_register(ViPipe, 0x4811, 0x08);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x14);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x08);
	gmax2424_write_register(ViPipe, 0x4812, 0x34);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x08);
	gmax2424_write_register(ViPipe, 0x4812, 0x10);
	gmax2424_write_register(ViPipe, 0x4811, 0x01);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x30);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x38);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x04);
	gmax2424_write_register(ViPipe, 0x4811, 0x40);
	gmax2424_write_register(ViPipe, 0x4810, 0x40);
	gmax2424_write_register(ViPipe, 0x4812, 0x0C);
	gmax2424_write_register(ViPipe, 0x4811, 0x08);
	gmax2424_write_register(ViPipe, 0x4810, 0x40);
	gmax2424_write_register(ViPipe, 0x4812, 0x24);
	gmax2424_write_register(ViPipe, 0x4811, 0x10);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x3C);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x04);
	gmax2424_write_register(ViPipe, 0x4811, 0x40);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x04);
	gmax2424_write_register(ViPipe, 0x4811, 0x08);
	gmax2424_write_register(ViPipe, 0x4810, 0x80);
	gmax2424_write_register(ViPipe, 0x4812, 0x10);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0C);
	gmax2424_write_register(ViPipe, 0x4812, 0x06);
	gmax2424_write_register(ViPipe, 0x4811, 0x80);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x20);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0C);
	gmax2424_write_register(ViPipe, 0x4812, 0x38);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x3C);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x80);
	gmax2424_write_register(ViPipe, 0x4800, 0x20);
	gmax2424_write_register(ViPipe, 0x4800, 0x11);
	gmax2424_write_register(ViPipe, 0x4801, 0x00);
	gmax2424_write_register(ViPipe, 0x4802, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x01);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x14);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x2D);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x1E);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x34);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x38);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x3C);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x3C);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x3C);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x3C);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x16);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x01);
	gmax2424_write_register(ViPipe, 0x4800, 0x10);
	gmax2424_write_register(ViPipe, 0x4800, 0x51);
	gmax2424_write_register(ViPipe, 0x4801, 0x00);
	gmax2424_write_register(ViPipe, 0x4802, 0x00);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x01);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x10);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x60);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x70);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x78);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0C);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x14);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0A);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x12);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x60);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x70);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0A);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0A);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x68);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x39);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x58);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x70);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0C);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x14);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0A);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0A);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x58);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x78);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x0A);
	gmax2424_write_register(ViPipe, 0x4812, 0x00);
	gmax2424_write_register(ViPipe, 0x4811, 0x00);
	gmax2424_write_register(ViPipe, 0x4810, 0x02);
	gmax2424_write_register(ViPipe, 0x4800, 0x50);
}

