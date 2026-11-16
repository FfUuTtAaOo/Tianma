#ifndef _LH32_RS485_CMD_H
#define _LH32_RS485_CMD_H

#include "lh32m0xx_lhl.h"
#include "lh32_uart.h"

typedef struct {
    float fz_zero_v;
    uint8_t zero_flag;
    float fz_sum;
    uint8_t zero_count;
} ZERO_Params_t;

extern volatile ZERO_Params_t g_zero;

/* ---------------------------- 帧格式 ----------------------------
 *   AA 55 <cmd> [payload] 0D 0A
 *   cmd 应答 = cmd | 0x80
 *   例外: 0x38 读系数按上位机既有解析, 应答 cmd 仍是 0x38
 *   数据帧 cmd = 0x02(连续发送) / 0x03(单次采集)
 * ----------------------------------------------------------------- */
#define PROTO_HEAD0             0xAAu
#define PROTO_HEAD1             0x55u
#define PROTO_TAIL0             0x0Du
#define PROTO_TAIL1             0x0Au

#define PROTO_CMD_STOP          0x01u   /* 停止连续发送      -> ACK 81 */
#define PROTO_CMD_START         0x02u   /* 开始连续发送      -> 数据帧 02 */
#define PROTO_CMD_SINGLE        0x03u   /* 单次采集          -> 数据帧 03 */
#define PROTO_CMD_BAUD          0x04u   /* 切波特率 + 1B 参数 -> 先 ACK 84 再切换 */
#define PROTO_CMD_SN_READ       0x05u   /* 读序列号 -> AA 55 85 <ASCII> 0D 0A */
#define PROTO_CMD_VERSION       0x06u   /* 读版本   -> AA 55 86 01 00 00 0D 0A */
#define PROTO_CMD_SN_WRITE      0x0Au   /* 写序列号 + ASCII 1..15B -> AA 55 8A <状态> 0D 0A */
#define PROTO_CMD_COEF          0x20u   /* 写系数 + 1B 序号 + 4B float -> ACK A0
                                         * 序号: 01=a 02=b 03=c 04=k(最终倍数, 默认 1) */
#define PROTO_CMD_ZERO          0x30u   /* 清零(采 20 点取平均)-> ACK B0 */
#define PROTO_CMD_OUT_HEX       0x31u   /* HEX 格式输出      -> ACK B1 */
#define PROTO_CMD_OUT_ASCII     0x32u   /* ASCII 格式输出    -> ACK B2 */
#define PROTO_CMD_UNIT_KG       0x33u   /* 单位 kg           -> ACK B3 */
#define PROTO_CMD_RAW_MV        0x34u   /* 原始电压值(mV)    -> ACK B4 */
#define PROTO_CMD_UNIT_N        0x35u   /* 单位 N (kg×9.80665)-> ACK B5 */
#define PROTO_CMD_ZERO_CANCEL   0x36u   /* 取消清零          -> ACK B6 */
#define PROTO_CMD_COEF_ASCII    0x37u   /* 读 a/b/c/k -> 裸 ASCII "a = .. b = .. c = .. k = .." (无帧头帧尾) */
#define PROTO_CMD_COEF_READ     0x38u   /* 读单个系数 + 1B 序号 -> AA 55 38 <序号> <4B float 大端> 0D 0A */

/* ------------------------ 序列号 / 版本号 ------------------------ */
/*: 固件里 sn[] 的长度, 序列号最多 15 个字符(不含结尾 NUL) */
#define PROTO_SN_MAX_LEN        15u

/*: 0x0A 应答里的状态字节 */
#define PROTO_SN_OK             0x00u   /* 已保存 */
#define PROTO_SN_ERR_FORMAT     0x01u   /* 长度或字符非法 */
#define PROTO_SN_ERR_WRITE      0x02u   /* EEPROM 写失败 */

/*: 固件版本 -> 0x06 回复 01 00 05
 *  01.00.00  首个完整协议版本(含 0x0A 写序列号)
 *  01.00.01  增加系数 k(20 04 / 0x38 序号 04), 修上电首帧丢失
 *  01.00.02  RX FIFO + DE 建立时间, 修上位机端口刚打开时首帧被吞
 *  01.00.03  试验性的 0x39 乘 k 开关(已废弃, 不要使用)
 *  01.00.04  数据帧改为 3 个 float(试验, 已废弃)
 *  01.00.05  数据帧最终定为 2 个 float: 当前单位值 / 值×k */
#define PROTO_VER_MAJOR         1u
#define PROTO_VER_MINOR         0u
#define PROTO_VER_PATCH         5u

void uart_process(void);

/* 上电初始化: 从 AT24C04 读回 a/b/c 系数(全 F 或读失败时保留默认值)。
 * 必须在 i2c_init() 之后调用。 */
void rs485_init(void);

/* 主循环每来一个新 ADC 采样调用一次:
 *   value_final  = 当前单位下已清零、已乘 k 的最终值(数据帧第 2 个 float)
 * 数据帧另带一个不乘 k 的同单位值(第 1 个 float), 由本函数内部反推。
 * 连续发送 / 单次采集的应答都在这里按当前输出格式发出去。 */
void rs485_report(float value_final);

float value_calu(float mv);

#endif
