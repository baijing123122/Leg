#ifndef __REMOTE_CONTROL_H
#define __REMOTE_CONTROL_H

#include "main.h"

#include "bsp_rc.h"

#define SBUS_RX_BUF_NUM 36u

#define RC_FRAME_LENGTH 18u

#define RC_CH_VALUE_MIN         ((uint16_t)364)
#define RC_CH_VALUE_OFFSET      ((uint16_t)1024)
#define RC_CH_VALUE_MAX         ((uint16_t)1684)

/* ----------------------- RC Switch Definition----------------------------- */
#define RC_SW_UP                ((uint16_t)1)
#define RC_SW_MID               ((uint16_t)3)
#define RC_SW_DOWN              ((uint16_t)2)
#define switch_is_down(s)       (s == RC_SW_DOWN)
#define switch_is_mid(s)        (s == RC_SW_MID)
#define switch_is_up(s)         (s == RC_SW_UP)
/* ----------------------- PC Key Definition-------------------------------- */
//以下的东西全是16位宏定义
#define KEY_PRESSED_OFFSET_W            ((uint16_t)1 << 0) // 二进制: 0000 0000 0000 0001
#define KEY_PRESSED_OFFSET_S            ((uint16_t)1 << 1) // 二进制: 0000 0000 0000 0010
#define KEY_PRESSED_OFFSET_A            ((uint16_t)1 << 2) // 二进制: 0000 0000 0000 0100
#define KEY_PRESSED_OFFSET_D            ((uint16_t)1 << 3)
#define KEY_PRESSED_OFFSET_SHIFT        ((uint16_t)1 << 4)
#define KEY_PRESSED_OFFSET_CTRL         ((uint16_t)1 << 5)
#define KEY_PRESSED_OFFSET_Q            ((uint16_t)1 << 6)
#define KEY_PRESSED_OFFSET_E            ((uint16_t)1 << 7)
#define KEY_PRESSED_OFFSET_R            ((uint16_t)1 << 8)
#define KEY_PRESSED_OFFSET_F            ((uint16_t)1 << 9)
#define KEY_PRESSED_OFFSET_G            ((uint16_t)1 << 10)
#define KEY_PRESSED_OFFSET_Z            ((uint16_t)1 << 11)
#define KEY_PRESSED_OFFSET_X            ((uint16_t)1 << 12)
#define KEY_PRESSED_OFFSET_C            ((uint16_t)1 << 13)
#define KEY_PRESSED_OFFSET_V            ((uint16_t)1 << 14)
#define KEY_PRESSED_OFFSET_B            ((uint16_t)1 << 15)



#define KEY_W            0x0001
#define KEY_S            0x0002
#define KEY_A            0x0004
#define KEY_D            0x0008
#define KEY_SHIFT        0x0010
#define KEY_CTRL         0x0020
#define KEY_Q            0x0040
#define KEY_E            0x0080
#define KEY_R            0x0100
#define KEY_F            0x0200
#define KEY_G            0x0400
#define KEY_Z            0x0800
#define KEY_X            0x1000
#define KEY_C            0x2000
#define KEY_V            0x4000
#define KEY_B            0x8000

/* ----------------------- Data Struct ------------------------------------- */
typedef __packed struct
{
        __packed struct
        {
                float ch[5];
                char s[2];
        } rc;
        __packed struct
        {
                int16_t x;
                int16_t y;
                int16_t z;
                uint8_t press_l;
                uint8_t press_r;
        } mouse;
        __packed struct
        {
                uint16_t v;
        } key;

} RC_Ctrl_t;

/* ----------------------- Internal Data ----------------------------------- */

void Remote_Control_Init(void);

void SBUS_TO_RC(void);

extern RC_Ctrl_t Rc_Ctrl;

#endif


