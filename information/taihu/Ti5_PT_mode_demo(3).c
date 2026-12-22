#include "can_rv_Ti5.h"
#include "include.h"
// 已知型号
#define NO_BRAKE 0
#define CRA_RI3040_PRO 3040
#define CRA_RI4052_PRO 4052
#define CRA_RI5060_PRO 5060
#define CRA_RI5070_PRO 5070
#define CRA_RI6070_PRO 6070
#define CRA_RI6080_PRO 6080
#define CRA_RI7080_PRO 7080
#define CRA_RI7090_PRO 7090
#define CRA_RI8097_PRO 8097
#define CRA_RI80110_PRO 80110
#define CRA_RI100120_PRO 100120
#define CRA_RI100142_PRO 100142
#define CRA_RI110145_PRO 110145
#define CRA_RI110170_PRO 110170
#define CRA_RI170170_PRO 170170
// 定义型号
#define ACTUATOR_TYPE CRA_RI110170_PRO
#define BRAKE_TYPE NO_BRAKE

// 默认值
#define KP_MIN 0.0f
#define KP_MAX 1000.0f
#define KD_MIN 0.0f
#define KD_MAX 30.0f
#define POS_MIN -12.5f
#define POS_MAX 12.5f
#define SPD_MIN -18.0f
#define SPD_MAX 18.0f
// 支持型号
#define def_ratio 51
#if (ACTUATOR_TYPE == CRA_RI3040_PRO)
#define DEVICE_HW_VERSION "37V5.0"
#define def_ratio 51
#define def_KT 0.024f
#define T_MINX -3.3f
#define T_MAXX 3.3f
#define I_MINX -2.0f
#define I_MAXX 2.0f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI30-40-PRO-B"
#else
#define DEVICE_NAME "CRA-RI30-40-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI4052_PRO)
#define DEVICE_HW_VERSION "PR50C1-V2"
#define def_ratio 51
#define def_KT 0.050f
#define T_MINX -8.3f
#define T_MAXX 8.3f
#define I_MINX -3.0f
#define I_MAXX 3.0f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI40-52-PRO-B"
#else
#define DEVICE_NAME "CRA-RI40-52-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI5060_PRO)
#define DEVICE_HW_VERSION "PR57C1-V2"
#define def_ratio 51
#define def_KT 0.089f
#define T_MINX -6.6f * 2
#define T_MAXX 6.6f * 2
#define I_MINX -9.0f
#define I_MAXX 9.0f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI50-60-PRO-B"
#else
#define DEVICE_NAME "CRA-RI50-60-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI5070_PRO)
#define DEVICE_HW_VERSION "PR57C1-V2"
#define def_ratio 51
#define def_KT 0.089f
#define T_MINX -23.0f
#define T_MAXX 23.0f
#define I_MINX -5.0f
#define I_MAXX 5.0f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI50-70-PRO-B"
#else
#define DEVICE_NAME "CRA-RI50-70-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI6070_PRO)
#define DEVICE_HW_VERSION "PR57C1-V2"
#define def_ratio 51
#define def_KT 0.096f
#define T_MINX -19.8f * 2
#define T_MAXX 19.8f * 2
#define I_MINX -20.0f
#define I_MAXX 20.0f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI60-70-PRO-B"
#else
#define DEVICE_NAME "CRA-RI60-70-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI6080_PRO)
#define DEVICE_HW_VERSION "75A5G474-Ethercat-V3"
#define def_ratio 51
#define def_KT 0.096f
#define T_MINX -42.0f
#define T_MAXX 42.0f
#define I_MINX -6.7f
#define I_MAXX 6.7f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI60-80-PRO-B"
#else
#define DEVICE_NAME "CRA-RI60-80-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI7080_PRO)
#define DEVICE_HW_VERSION "75A5G474-Ethercat-V3"
#define def_ratio 51
#define def_KT 0.118f
#define T_MINX -69.0f
#define T_MAXX 69.0f
#define I_MINX -8.4f
#define I_MAXX 8.4f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI70-80-PRO-B"
#else
#define DEVICE_NAME "CRA-RI70-80-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI7090_PRO)
#define DEVICE_HW_VERSION "75A5G474-Ethercat-V3"
#define def_ratio 51
#define def_KT 0.118f
#define T_MINX -32.0f * 2
#define T_MAXX 32.0f * 2
#define I_MINX -22.0f
#define I_MAXX 22.0f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI70-90-PRO-B"
#else
#define DEVICE_NAME "CRA-RI70-90-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI8097_PRO)
#define DEVICE_HW_VERSION "75A5G474-Ethercat-V3"
#define def_ratio 51
#define def_KT 0.143f
#define T_MINX -121.0f
#define T_MAXX 121.0f
#define I_MINX -11.1f
#define I_MAXX 11.1f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI80-97-PRO-B"
#else
#define DEVICE_NAME "CRA-RI80-97-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI80110_PRO)
#define DEVICE_HW_VERSION "75A5G474-Ethercat-V3"
#define def_ratio 51
#define def_KT 0.143f
#define T_MINX -121.0f
#define T_MAXX 121.0f
#define I_MINX -10.4f
#define I_MAXX 10.4f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)

#define DEVICE_NAME "CRA-RI80-110-PRO-B"
#else
#define DEVICE_NAME "CRA-RI80-110-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI100120_PRO)
#define DEVICE_HW_VERSION "PR95C1V1.1"
#define def_ratio 51
#define def_KT 0.175f
#define T_MINX -94.0f * 2
#define T_MAXX 94.0f * 2
#define I_MINX -40.0f
#define I_MAXX 40.0f

#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI100-120-PRO-B"
#else
#define DEVICE_NAME "CRA-RI100-120-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI100142_PRO)
#define DEVICE_HW_VERSION "PR95C1V1.1"
#define def_ratio 51
#define def_KT 0.175f
#define T_MINX -267.0f
#define T_MAXX 267.0f
#define I_MINX -16.9f
#define I_MAXX 16.9f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI100-142-PRO-B"
#else
#define DEVICE_NAME "CRA-RI100-142-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI110145_PRO)
#define DEVICE_HW_VERSION "PR95C1V1.1"
#define def_ratio 51
#define def_KT 0.175f
#define T_MINX -267.0f
#define T_MAXX 267.0f
#define I_MINX -16.9f
#define I_MAXX 16.9f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI110-145-PRO-B"
#else
#define DEVICE_NAME "CRA-RI110-145-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI110170_PRO)
#define DEVICE_HW_VERSION "PR95C1V1.1"
#define def_ratio 51
#define def_KT 0.175f
#define T_MINX -497.0f
#define T_MAXX 497.0f
#define I_MINX -30.2f
#define I_MAXX 30.2f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI110-170-PRO-B"
#else
#define DEVICE_NAME "CRA-RI110-170-PRO"
#endif
#elif (ACTUATOR_TYPE == CRA_RI170170_PRO)
#define DEVICE_HW_VERSION "PR170C1V0.1"
#define def_ratio 51
#define def_KT 0.293f
#define T_MINX -497.0f
#define T_MAXX 497.0f
#define I_MINX -30.2f
#define I_MAXX 30.2f
#if defined(BRAKE_TYPE) && (BRAKE_TYPE != NO_BRAKE)
#define DEVICE_NAME "CRA-RI170-170-PRO-B"
#else
#define DEVICE_NAME "CRA-RI170-170-PRO"
#endif
#else
#error "Actuator Must Be Defined! 必须定义电机类型"
#endif
struct PT_mode
{
	// 发送数据
	float fPT_KP;
	float fhPT_KD;
	float targetpos_rad;
	float targetspeed_rads;
	float targettorque_NM;
	// 接收数据
	float actual_pos_rad;
	float actual_speed_rads;
	float actual_current_A;
	float actual_Coil_Temp_Celsiu;
	float actual_Board_Temp_Celsiu;

	// 电机端保存的，03，04保留不用
	/*********************************************************
电机端保存的，03，04保留不用

减速比：要和实际减速比对应，否则影响扭矩转换的电流
扭矩常数：一般不需要改
扭矩最大最小值：电机端必须和PC端保持一致，
电流最大最小值：电机端必须和PC端保持一致
*********************************************************/
	int32_t motor_ratio = def_ratio; // 0x201B,RW,01,
	float hPT_KT = def_KT;			 // 0x201B,RW,02,
	float hPT_KP;					 // 0x201B,RW,03,
	float hPT_KD;					 // 0x201B,RW,04,
	float T_Min = T_MINX;			 // 0x201B,RW,05,
	float T_Max = T_MAXX;			 // 0x201B,RW,06,
	float I_Min = I_MINX;			 // 0x201B,RW,07,
	float I_Max = T_MINX;			 // 0x201B,RW,08,
};

/*********************************************************
数据传输经过float转uint,在can总线传输,电机接受后进行uint转float过程,
max,min是解析转换的关键值,所以max和min电机端和pc端必须需要一致,
有修改需求,两端需要同时修改,修改参考协议

一个float4字节,需要传5个参数20字节,can只能传8字节,需要数据压缩发送,
用ethercat没有这个限制(4字节发送)
*********************************************************/
// 数据转换
int ti5_float_to_uint(float x, float x_min, float x_max, int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	return (int)((x - offset) * ((float)((1 << bits) - 1)) / span);
}
float ti5_uint_to_float(int x_int, float x_min, float x_max, int bits)
{
	float span = x_max - x_min;
	float offset = x_min;
	return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

/************** PC端的需要进行的数据处理(客户使用到的)********************/
void send_motor_ctrl_cmd_Ti5(uint16_t motor_id, float kp, float kd, float pos, float spd, float tor)
{
	u8 mbox;
	u16 i = 0;
	int kp_int;
	int kd_int;
	int pos_int;
	int spd_int;
	int tor_int;

	if (kp > KP_MAX)
		kp = KP_MAX;
	else if (kp < KP_MIN)
		kp = KP_MIN;

	if (kd > KD_MAX)
		kd = KD_MAX;
	else if (kd < KD_MIN)
		kd = KD_MIN;

	if (pos > POS_MAX)
		pos = POS_MAX;
	else if (pos < POS_MIN)
		pos = POS_MIN;

	if (spd > SPD_MAX)
		spd = SPD_MAX;
	else if (spd < SPD_MIN)
		spd = SPD_MIN;

	if (tor > T_MAXX)
		tor = T_MAXX;
	else if (tor < T_MINX)
		tor = T_MINX;

	kp_int = ti5_float_to_uint(kp, KP_MIN, KP_MAX, 12);
	kd_int = ti5_float_to_uint(kd, KD_MIN, KD_MAX, 9);
	pos_int = ti5_float_to_uint(pos, POS_MIN, POS_MAX, 16);
	spd_int = ti5_float_to_uint(spd, SPD_MIN, SPD_MAX, 12);
	tor_int = ti5_float_to_uint(tor, T_MINX, T_MAXX, 12);

	TxMessage.Data[0] = 0x00 | (kp_int >> 7);
	TxMessage.Data[1] = ((kp_int & 0X7F) << 1) | ((kd_int & 0X100) >> 8);
	TxMessage.Data[2] = kd_int & 0XFF;
	TxMessage.Data[3] = pos_int >> 8;
	TxMessage.Data[4] = pos_int & 0XFF;
	TxMessage.Data[5] = spd_int >> 4;
	TxMessage.Data[6] = RxData[6] = ((spd_int & 0X0F) << 4) | (tor_int >> 8);
	TxMessage.Data[7] = RxData[7] = tor_int & 0XFF;

	TxMessage.ID = 1;
	TxMessage.DLC = 8;
	CAN_Transmit(CAN1, &TxMessage);
}
void rece_motor_ctrl_Ti5(uint8_t *TxMessage)
{
	PT_mode.watch_window_error = TxData[0];
	int32_t pos_rad = (TxData[1] << 8) + TxData[2];
	int32_t speed_rads = (TxData[3] << 4) + (TxData[4] >> 4);
	int32_t current_A = ((TxData[4] & 0xf) << 8) + TxData[5];
	int32_t Coil_Temp_Celsiu = (TxData[6] - 50) / 2;
	int32_t Board_Temp_Celsiu = (TxData[7] - 50) / 2;

	PT_mode.actual_pos_rad = uint_to_float(pos_rad, POS_MIN, POS_MAX, 16);
	PT_mode.actual_speed_rads = uint_to_float(speed_rads, SPD_MIN, SPD_MAX, 12);
	PT_mode.actual_current_A = uint_to_float(current_A, I_MINX, I_MAXX, 12);
	PT_mode.actual_Coil_Temp_Celsiu = Coil_Temp_Celsiu;
	PT_mode.actual_Board_Temp_Celsiu = Board_Temp_Celsiu;
}

/************** 电机端的需要进行的数据处理（客户了解即可）********************/
void motor_rxdata(uint8_t *TxMessage)
{

	int kp_int = (RxData[0] << 7) + (RxData[1] >> 1);
	int kd_int = ((RxData[1] & 0X1) << 8) + RxData[2];
	int pos_int = (RxData[3] << 8) + RxData[4];
	int spd_int == ((RxData[5]) << 4) + (RxData[6] >> 4);
	int tor_int == ((RxData[6] & 0XF) << 8) + RxData[7];

	PT_mode.fPT_KP = uint_to_float(kp_int, KP_MIN, KP_MAX, 12);
	PT_mode.fhPT_KD = uint_to_float(kd_int, KD_MIN, KD_MAX, 9);
	PT_mode.targetpos_rad = uint_to_float(pos_int, POS_MIN, POS_MAX, 16);
	PT_mode.targetspeed_rads = uint_to_float(spd_int, SPD_MIN, SPD_MAX, 12);
	PT_mode.targettorque_NM = uint_to_float(tor_int, T_MINX, T_MAXX, 12);
}
void motor_txdata(uint16_t motor_id, int motor_error, float pos_rad, float speed_rads, float current_A, int temp1, int temp2)
{
	u8 mbox;
	u16 i = 0;
	int INTpos_rad;
	int INTspeed_rads;
	int INTcurrent_A;
	int spd_int;
	int tor_int;

	INTpos_rad = float_to_uint(pos_rad, POS_MIN, POS_MAX, 16);
	INTspeed_rads = float_to_uint(speed_rads, SPD_MIN, SPD_MAX, 12);
	INTcurrent_A = float_to_uint(current_A, I_MINX, I_MAXX, 12);

	TxMessage.Data[0] = 0x01 + motor_error;
	TxMessage.Data[1] = (INTpos_rad >> 8) & 0XFF;
	TxMessage.Data[2] = INTpos_rad & 0XFF;
	TxMessage.Data[3] = (INTspeed_rads >> 4) & 0XFF;
	TxMessage.Data[4] = ((INTspeed_rads & 0XF) << 4) | (INTcurrent_A >> 8);
	TxMessage.Data[5] = INTcurrent_A & 0XFF;
	TxMessage.Data[6] = (uint8_t)(temp1 * 2 + 50);
	TxMessage.Data[7] = (uint8_t)(temp2 * 2 + 50);
	TxMessage.ID = 1;
	TxMessage.DLC = 8;
	CAN_Transmit(CAN1, &TxMessage);
}
/************** 模式原理原理********************/
float cur_pod; // 实际位置rad
float cur_spd; // 实际速度rad/s
float cur_cur; // 实际电流ma
float kt;	   // 0.098NM/A
float radio;   // 101
void motor_pt_mode(float kp, float kd, float pos_rad, float spd_rad_S, float tor_NM)
{
	float pos_nm = kp * (pos_rad - cur_pod);
	float spd_nm = kd * (spd_rad_S - cur_spd);
	float tor_nm = tor_NM;

	float mA = 1000 * (pos_nm + spd_nm + tor_nm) / (kt * radio);
	send_mA(mA);
}
