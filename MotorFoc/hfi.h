/**
 * @file hfi.h
 * @brief 高频方波注入（HFI）、正交 PLL 和低速无感控制的数据结构与接口。
 *
 * 低速时反电动势过小，HFI 在估计 d 轴交替注入正负高频电压，利用凸极电机
 * 电感随转子方向变化的特性，从高频电流包络中估计转子轴线和速度。
 */

#ifndef __HFI_H
#define __HFI_H

#include "stdint.h"
#include "stdbool.h"

/** @brief HFI 电流分离、解调、注入和初始极性辨识状态。 */
typedef struct
{
	float theta;            /**< HFI 估计角度的保留字段。 */
	float theta_err;        /**< HFI 角度误差的保留字段。 */
	float Ialpha_last;      /**< 上一拍 alpha 轴电流。 */
	float Ibeta_last;       /**< 上一拍 beta 轴电流。 */
	float ialpha_h;         /**< alpha 轴相邻采样差得到的高频分量。 */
	float ibeta_h;          /**< beta 轴相邻采样差得到的高频分量。 */
	float ialpha_h_last;    /**< 上一拍 alpha 高频分量。 */
	float ibeta_h_last;     /**< 上一拍 beta 高频分量。 */
	float ialpha_f;         /**< alpha 轴相邻采样平均得到的低频分量。 */
	float ibeta_f;          /**< beta 轴相邻采样平均得到的低频分量。 */
	float Ialpha_h;         /**< 与注入极性同步解调后的 alpha 高频包络。 */
	float Ibeta_h;          /**< 与注入极性同步解调后的 beta 高频包络。 */
	float Idf;              /**< d 轴低频电流。 */
	float Iqf;              /**< q 轴低频电流。 */
	float Ids;              /**< 备用 d 轴滤波状态。 */
	float Iqs;              /**< 备用 q 轴滤波状态。 */
	float Iq_last;          /**< 上一拍 q 轴电流。 */
	float Id_last;          /**< 上一拍 d 轴电流。 */
	float Idh;              /**< d 轴高频响应，用于 N/S 极性辨识。 */
	int8_t Uin;             /**< 本拍 d 轴高频注入电压，单位 V 的整数存储。 */
	int8_t SIGN;            /**< 注入极性的同步解调符号。 */
	float theta_Init;       /**< 初始转子电角度，单位 rad。 */
} HFI_Cal, *p_HFI;

#define HFI_DEFAULTS {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}; /**< HFI 全零初值。 */

/** @brief 早期 HFI PLL 数据类型，保留用于兼容。 */
typedef struct
{
	float Kp;
	double Ki;
	float Theta_Err;
	float Theta_Err_last;
	float Omega;
	float Omega_F;
	float Theta;
	float Angle;
} HFI_PLL, *p_HFI_PLL;

#define HFI_PLL_DEFAULTS {0, 0, 0, 0, 0, 0, 0, 0};

/** @brief HFI、SMO 共用的正交 PLL 参数与动态状态。 */
typedef struct
{
	float Kp;             /**< PLL 比例增益。 */
	double Ki;            /**< PLL 积分增益。 */
	float Theta_Err;      /**< 当前相位鉴别误差。 */
	float Theta_Err_last; /**< 上一拍相位误差。 */
	float Omega;          /**< 估计电角速度，单位 rad/s。 */
	float Omega_F;        /**< 滤波后的电角速度，单位 rad/s。 */
	float Theta;          /**< 积分得到的原始电角度，单位 rad。 */
	float Angle;          /**< 补偿滤波滞后后的控制角度，单位 rad。 */
	float Theta_last;     /**< 上一拍角度，供备用差分测速使用。 */
	float Omega2;         /**< 备用角度差分速度。 */
	float Omega2_F;       /**< 备用角度差分速度滤波值。 */
} PLL, *p_PLL;

extern PLL PllSmoPara; /**< SMO 反电动势正交 PLL。 */
extern PLL PllHfiPara; /**< HFI 解调信号正交 PLL。 */

#define PLL_DEFAULTS {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

extern bool HfiUinFlag; /**< 高频方波注入正负半周切换标志。 */
extern HFI_Cal HFI;     /**< 全局 HFI 状态对象。 */

/** @brief 从 alpha/beta 电流提取高频包络并更新 HFI PLL。 */
void HfiAngleCale(p_HFI pv);
/** @brief HFI 注入接口声明；当前工程没有对应函数定义。 */
void HFI_Injection(void);
/** @brief 执行静止转子初始轴线收敛及 N/S 极性辨识时序。 */
void HfiInitTheta(void);
/** @brief 运行限定低速范围的 HFI 速度和电流闭环。 */
void HfiSpdCloseLoop(void);
/** @brief 运行全速域融合模式中的 HFI 速度/电流控制并叠加注入电压。 */
void HfiObserver(float Id, float Iq);
/** @brief 用相邻正负注入半周的平均值提取低频 d/q 电流。 */
void ExtractIdqF(void);
/** @brief 更新通用正交 PLL 的相位、速度和补偿角度。 */
void PllCale(p_PLL pv, float alpha, float beta);

#endif
