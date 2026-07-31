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
 [GMAX2424_MODE_6144P18]={.name="6144x4096@18fps",
  .astImg[0]={.stSnsSize={6144,4096},.stWndRect={0,0,6144,4096},.stMaxSize={6144,4096}},
  .f32MaxFps=18,.f32MinFps=1.37,.u32HtsDef=815,.u32VtsDef=4106,
  .stExp[0]={.u32Min=1,.u32Max=4104,.u32Def=4,.u32Step=1},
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
        .stManual = {128, 128, 128, 128, 0, 0, 0, 0},
        .stAuto = {
            {128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128},
            {128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128},
            {128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128},
            {128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128, 128},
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
