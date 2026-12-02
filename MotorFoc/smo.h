/**
 * @file smo.h
 * @brief 滑模观测器（SMO）的电流模型、反电动势状态和控制接口。
 *
 * SMO 依据定子电压和电机 Rs/Ls 预测 alpha/beta 电流，用预测误差产生饱和
 * 滑模信号；低通后的等效滑模信号近似反电动势，再由 PLL 提取电角度与速度。
 */

#ifndef __SMO_H
#define __SMO_H

#include "main.h"

/** @brief alpha/beta 滑模电流观测器的输入、状态和输出。 */
typedef struct
{
	float Ualpha;      /**< alpha 轴定子电压，单位 V。 */
	float Ubeta;       /**< beta 轴定子电压，单位 V。 */
	float Ialpha;      /**< alpha 轴实测电流，单位 A。 */
	float Ibeta;       /**< beta 轴实测电流，单位 A。 */
	float Est_Ialpha;  /**< alpha 轴估算电流，单位 A。 */
	float Est_Ibeta;   /**< beta 轴估算电流，单位 A。 */
	float Ialpha_Err;  /**< alpha 轴估算误差 Est-I。 */
	float Ibeta_Err;   /**< beta 轴估算误差 Est-I。 */
	float Zalpha;      /**< alpha 轴饱和滑模注入信号。 */
	float Zbeta;       /**< beta 轴饱和滑模注入信号。 */
	float Ealpha;      /**< 低通后 alpha 轴反电动势估计。 */
	float Ebeta;       /**< 低通后 beta 轴反电动势估计。 */
	float Fsmopos;     /**< 离散电流模型衰减系数，供备用实现使用。 */
	float Gsmopos;     /**< 离散电流模型输入增益，供备用实现使用。 */
	float E0;          /**< 线性饱和区半宽。 */
	float atan_theta;  /**< 反正切法角度，当前 PLL 路径未直接使用。 */
} Angle_SMO, *p_Angle_SMO;

#define Angle_SMO_DEFAULTS {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0} /**< SMO 全零初值。 */
#define PLL_DEFAULTS {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}; /**< PLL 全零初值。 */

extern Angle_SMO AngleSmoPara; /**< 全局 SMO 状态对象。 */
extern float SMO_Angle1;       /**< 保留的补偿角度调试变量。 */
extern float SMO_H;            /**< 保留的滑模增益调试变量。 */

/** @brief 执行一拍滑模电流模型、反电动势滤波和方向相关 PLL。 */
void SmoAngleCale(p_Angle_SMO pv);
/** @brief 根据当前电机参数计算备用离散 SMO 系数。 */
void SMO_Init(void);
/** @brief 运行以 SMO 角度为基准的速度环和 d/q 电流环。 */
void SmoObserver(float Id, float Iq);
/** @brief 装载 alpha/beta 电流、电压并更新一次 SMO。 */
void SmoThetaCale(float Ialpha, float Ibeta, float Ualpha, float Ubeta);

#endif
