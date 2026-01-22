#include "dbus_process.h"

static RC_Ctl_t RC_CtrlData;
float vx,vy,yaw=0.0,pitch=0.0,w=0.0;

static void change_to(RC_Ctl_t RC_CtrlData) {
    //映射为速度vx,vy,yaw,pitch
    //假设轮径8cm,车子半径40cm，则vx,vy,最大为0.55m/s(电机500rpm),yaw范围为-180~180度，pitch范围为0~50度
    //roll标识是否旋转底盘，正数则逆时针旋转，负数则顺时针旋转，0则不旋转，w单位rad/s,最大2.6rad/s
    vy=RC_CtrlData.rc.ch2/660.0f*0.55f;
    vx=RC_CtrlData.rc.ch3/660.0f*0.55f;
    yaw+=RC_CtrlData.rc.ch0/660.0f*2.5f;
    pitch=(RC_CtrlData.rc.ch1/660.0f)*25.0f+25.0f;
    w=RC_CtrlData.rc.roll/660.0f*2.6f;
}

void RemoteDataProcess(uint8_t *pData) {

  // 遥控器已减去偏移量，鼠标未减去
  RC_CtrlData.rc.ch0 = ((int16_t)pData[0] | ((int16_t)pData[1] << 8)) & 0x07FF;
  RC_CtrlData.rc.ch0 -= 1024;
  RC_CtrlData.rc.ch1 =
      (((int16_t)pData[1] >> 3) | ((int16_t)pData[2] << 5)) & 0x07FF;
  RC_CtrlData.rc.ch1 -= 1024;

  RC_CtrlData.rc.ch2 = (((int16_t)pData[2] >> 6) | ((int16_t)pData[3] << 2) |
                        ((int16_t)pData[4] << 10)) &
                       0x07FF;
  RC_CtrlData.rc.ch2 -= 1024;

  RC_CtrlData.rc.ch3 =
      (((int16_t)pData[4] >> 1) | ((int16_t)pData[5] << 7)) & 0x07FF;
  RC_CtrlData.rc.ch3 -= 1024;

  RC_CtrlData.rc.s1 = ((pData[5] >> 4) & 0x000C) >> 2;
  RC_CtrlData.rc.s2 = ((pData[5] >> 4) & 0x0003);
  RC_CtrlData.rc.roll = (pData[16] | (pData[17] << 8)) & 0x07FF; // 左上角滚轮
  RC_CtrlData.rc.roll -= 1024;

  RC_CtrlData.mouse.x = ((int16_t)pData[6]) | ((int16_t)pData[7] << 8);
  RC_CtrlData.mouse.y = ((int16_t)pData[8]) | ((int16_t)pData[9] << 8);
  RC_CtrlData.mouse.z = ((int16_t)pData[10]) | ((int16_t)pData[11] << 8);

  RC_CtrlData.mouse.press_l = pData[12];
  RC_CtrlData.mouse.press_r = pData[13];

  RC_CtrlData.key.v = ((int16_t)pData[14]); // | ((int16_t)pData[15] << 8);

  change_to(RC_CtrlData);
}

