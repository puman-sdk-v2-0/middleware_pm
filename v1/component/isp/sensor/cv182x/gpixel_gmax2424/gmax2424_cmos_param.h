#ifndef __GMAX2424_CMOS_PARAM_H_
#define __GMAX2424_CMOS_PARAM_H_
#ifdef __cplusplus
extern "C" {
#endif
#include <cvi_comm_cif.h>
#include <cvi_type.h>
#include "cvi_sns_ctrl.h"
#include "gmax2424_cmos_ex.h"
static const GMAX2424_MODE_S g_astGMAX2424_mode[GMAX2424_MODE_NUM]={
 [GMAX2424_MODE_6144P18]={.name="6144x4096@10fps",
  .astImg[0]={.stSnsSize={6144,4096},.stWndRect={0,0,6144,4096},.stMaxSize={6144,4096}},
  .f32MaxFps=10,.f32MinFps=1.47,.u32HtsDef=815,.u32VtsDef=7390,
  .stExp[0]={.u32Min=2,.u32Max=4105,.u32Def=4,.u32Step=1},
  .stAgain[0]={.u32Min=1024,.u32Max=8078,.u32Def=1024,.u32Step=1},
  .stDgain[0]={.u32Min=1024,.u32Max=16044,.u32Def=1024,.u32Step=1},
 }};
struct combo_dev_attr_s gmax2424_rx_attr={
 .input_mode=INPUT_MODE_MIPI,.mac_clk=RX_MAC_CLK_900M,
 .mipi_attr={.raw_data_type=RAW_DATA_10BIT,.lane_id={2,0,1,3,5},.pn_swap={0},.wdr_mode=CVI_MIPI_WDR_MODE_NONE},
 .mclk={.cam=0,.freq=CAMPLL_FREQ_24M},.devno=0,
};

static ISP_CMOS_BLACK_LEVEL_S g_stIspBlcCalibratio = {
    .bUpdate = CVI_TRUE,
    .blcAttr = {
        .Enable = 1,
        .enOpType = OP_TYPE_AUTO,
        /* BLC = 裸黑 pedestal(Luma) x 4 = 66 x 4 = 264 (8bit Luma -> 10bit BLC reg).
         * 2026-08-13 实测: TBL_ODD_1/EVEN_1 全程 64 (方案B, 见 cmos_gains_update) 下,
         * 盖镜头纯黑 `2 0 70` BLC=0 时 Luma 稳定 = 66, x4 = 264.
         * (旧值 132 对应旧 TBL=32; TBL 抬到 64 后黑底 pedestal 升高, 故重标为 264.)
         * 输出黑底与增益无关 (TBL 固定 -> 各增益同一 pedestal), 故全 ISO 桶单值.
         * R2/Gr2/Gb2/B2 线性模式不用. */
        .stManual = {264, 264, 264, 264, 0, 0, 0, 0},
        .stAuto = {
            {264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264},
            {264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264},
            {264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264},
            {264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264, 264},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
            {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},
        },
    },
};

#ifdef __cplusplus
}
#endif
#endif
