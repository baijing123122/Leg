#include "Super_Capacitor.h"

volatile pm01_od_t pm01_od;

/**
  * @brief          设置功率
  * @param[in]      new_power：新的功率值
                    save_flg: 0x00: 不保存至EEPROM  0x01: 保存至EEPROM
  * @retval         none
  */
void pm01_power_set( uint16_t new_power, uint8_t save_flg )
{
	uint8_t              power_can_send_data[8];

	power_can_send_data[0] = (uint8_t)(new_power >> 8   );
	power_can_send_data[1] = (uint8_t)(new_power &  0xFF);
	power_can_send_data[2] = 0x00;
	power_can_send_data[3] = (save_flg == 0x01);			

	Can_TxMessage(&hcan2,0x601,4,power_can_send_data,0);
}
/**
  * @brief          设置输出电压
  * @param[in]      new_volt：新的电压值
                    save_flg: 0x00: 不保存至EEPROM  0x01: 保存至EEPROM
  * @retval         none
  */
void pm01_voltage_set( uint16_t new_voltage, uint8_t save_flg )
{
	uint8_t              power_can_send_data[8];

	power_can_send_data[0] = (uint8_t)(new_voltage >> 8   );
	power_can_send_data[1] = (uint8_t)(new_voltage &  0xFF);
	power_can_send_data[2] = 0x00;
	power_can_send_data[3] = (save_flg == 0x01);			

	Can_TxMessage(&hcan2,0x602,4,power_can_send_data,0);
}

/**
  * @brief          读取输出功率电压电流
  * @param[in]      none
  * @retval         none
  */
void read_Power(void)
{
  Can_TxMessage(&hcan2,0x612,0x00,NULL,1);
}

/**
  * @brief          读取超电状态
  * @param[in]      none
  * @retval         none
  */
void read_err_Power(void)
{
  Can_TxMessage(&hcan2,0x610,0x00,NULL,1);
}



