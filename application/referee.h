#ifndef REFEREE_H
#define REFEREE_H

#include "main.h"

#include "protocol.h"

typedef enum
{
    RED_HERO = 1,
    RED_ENGINEER = 2,
    RED_STANDARD_1 = 3,
    RED_STANDARD_2 = 4,
    RED_STANDARD_3 = 5,
    RED_AERIAL = 6,
    RED_SENTRY = 7,
    BLUE_HERO = 101,
    BLUE_ENGINEER = 102,
    BLUE_STANDARD_1 = 103,
    BLUE_STANDARD_2 = 104,
    BLUE_STANDARD_3 = 105,
    BLUE_AERIAL = 106,
    BLUE_SENTRY = 107,
} robot_id_t;
typedef enum
{
    PROGRESS_UNSTART = 0,
    PROGRESS_PREPARE = 1,
    PROGRESS_SELFCHECK = 2,
    PROGRESS_5sCOUNTDOWN = 3,
    PROGRESS_BATTLE = 4,
    PROGRESS_CALCULATING = 5,
} game_progress_t;
typedef __packed struct // 0001
{
    uint8_t game_type : 4;
    uint8_t game_progress : 4;
    uint16_t stage_remain_time;
} ext_game_state_t;

typedef __packed struct // 0002
{
    uint8_t winner;
} ext_game_result_t;
typedef __packed struct
{
	uint16_t red_1_robot_HP;
	uint16_t red_2_robot_HP;
	uint16_t red_3_robot_HP;
	uint16_t red_4_robot_HP;
	uint16_t red_5_robot_HP;
	uint16_t red_7_robot_HP;
	uint16_t red_outpost_HP;
	uint16_t red_base_HP;
	uint16_t blue_1_robot_HP;
	uint16_t blue_2_robot_HP;
	uint16_t blue_3_robot_HP;
	uint16_t blue_4_robot_HP;
	uint16_t blue_5_robot_HP;
	uint16_t blue_7_robot_HP;
	uint16_t blue_outpost_HP;
	uint16_t blue_base_HP;
} ext_game_robot_HP_t;//0003
typedef __packed struct // 0101
{
    uint32_t event_type;
} ext_event_data_t;

typedef __packed struct // 0x0102
{
    uint8_t supply_projectile_id;
    uint8_t supply_robot_id;
    uint8_t supply_projectile_step;
    uint8_t supply_projectile_num;
} ext_supply_projectile_action_t;

typedef __packed struct // 0x0103
{
    uint8_t supply_projectile_id;
    uint8_t supply_robot_id;
    uint8_t supply_num;
} ext_supply_projectile_booking_t;

typedef __packed struct
{
    uint8_t level;
    uint8_t foul_robot_id;
} ext_referee_warning_t;
typedef __packed struct // 0x0201
{
    uint8_t robot_id;
    uint8_t robot_level;
    uint16_t remain_HP;
    uint16_t max_HP;
    uint16_t shooter_17mm_cooling_rate;
    uint16_t shooter_17mm_cooling_limit;
    uint16_t chassis_power_limit;
    uint8_t mains_power_gimbal_output : 1;
    uint8_t mains_power_chassis_output : 1;
    uint8_t mains_power_shooter_output : 1;

} ext_game_robot_state_t;

typedef __packed struct // 0x0202
{
    uint16_t chassis_volt;
    uint16_t chassis_current;
    float chassis_power;
    uint16_t chassis_power_buffer;
    uint16_t shooter_heat0;
    uint16_t shooter_heat1;
	uint16_t shooter_heat42mm;
} ext_power_heat_data_t;  //实时功率热量数据


typedef __packed struct // 0x0203
{
    float x;
    float y;
    float z;
    float yaw;
} ext_game_robot_pos_t;

typedef __packed struct // 0x0204
{
    uint8_t power_rune_buff;
} ext_buff_musk_t;//能量机关增益

typedef __packed struct // 0x0205
{
    uint8_t energy_point;
    uint8_t attack_time;
} aerial_robot_energy_t;//空中机器人能量和攻击状态信息

typedef __packed struct // 0x0206
{
    uint8_t armor_type : 4;
    uint8_t hurt_type : 4;
} ext_robot_hurt_t;

typedef __packed struct // 0x0207
{
    uint8_t bullet_type;
	uint8_t barrel_ID;
    uint8_t bullet_freq;
    float bullet_speed;
} ext_shoot_data_t;
typedef __packed struct
{
    uint16_t bullet_remaining_num;
} ext_bullet_remaining_t;
/*
uint32_t rfid_status;
表示当前机器人检测到的 RFID 区域状态。在 RoboMaster 等赛事中，
场地设有多个 RFID 标签区域（如资源岛、哨兵巡逻区、补给区等），
机器人通过底部 RFID 读卡器识别所在区域。
每一位（bit）可能代表一个特定区域是否被激活或进入；
例如：bit0 = 1 表示进入区域 A，bit1 = 1 表示进入区域 B，依此类推；
具体 bit 含义需参考官方《裁判系统通信协议》文档。
*/
typedef __packed struct//0x209
{
	uint32_t rfid_status;
}ext_rfid_status_t;

typedef __packed struct // 0x0301
{
    uint16_t send_ID;
    uint16_t receiver_ID;
    uint16_t data_cmd_id;
    uint16_t data_len;
    uint8_t *data;
} ext_student_interactive_data_t;

typedef __packed struct// 0X0303
{
	float target_position_x;
	float target_position_y;
	float target_position_z;
	uint8_t commd_keyboard;
	uint16_t target_robot_ID;
} ext_robot_command_t;
typedef __packed struct
{
    float data1;
    float data2;
    float data3;
    uint8_t data4;
} custom_data_t;

typedef __packed struct
{
    uint8_t data[64];
} ext_up_stream_data_t;

typedef __packed struct
{
    uint8_t data[32];
} ext_download_stream_data_t;

extern void init_referee_struct_data(void);
extern void referee_data_solve(uint8_t *frame);

extern void get_chassis_power_and_buffer_and_power_limit(float *power, float *buffer, float *power_limit);

extern uint8_t get_robot_id(void);

void get_shoot_heat_limit_and_heat(uint16_t *heat_limit, uint16_t *heat0, uint16_t *heat1);

extern void get_shoot_speed(float *speed1,float *speed2);

extern unsigned char get_hurt_type(void);
extern unsigned char get_hurted_armer(void);

extern uint16_t get_shoot_heat1(void);
extern uint16_t get_shoot_heat0(void);

extern unsigned char Get_Team(void);
extern uint16_t Get_Outpost_HP(char team);

extern uint16_t get_bullet_allowance(void);

extern ext_robot_command_t robot_command_t;

extern uint32_t get_sentry_patrol_zone_status(void);

extern uint16_t get_robot_HP(void);

extern ext_game_state_t game_state;
extern ext_game_robot_state_t robot_state;
extern ext_bullet_remaining_t bullet_remaining_t;
extern ext_robot_hurt_t robot_hurt_t;
extern ext_game_robot_HP_t game_robot_HP_t;
extern ext_rfid_status_t rfid_status_t;
#endif
