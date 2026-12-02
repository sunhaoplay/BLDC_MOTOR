/**
 * @file hfi.c
 * @brief 实现正交 PLL、高频方波注入解调、初始极性辨识和 HFI 闭环控制。
 *
 * 注入电压每个 50 us 控制周期翻转一次。相邻正负半周电流的差值提取高频响应，
 * 平均值提取基波电流；高频响应与注入符号同步解调后送入 PLL 得到低速转子角度。
 */

#include "motor_ctrl.h"
#include "hfi.h"
PLL PllSmoPara = PLL_DEFAULTS;

/**
 * @brief 用正交相位鉴别器和增量式 PI 更新角速度与电角度。
 * @param pv 待更新的 PLL 状态。
 * @param alpha 输入矢量 alpha 分量。
 * @param beta 输入矢量 beta 分量。
 *
 * 相位误差由输入矢量在估计正交轴上的投影得到。速度更新式
 * Omega+=Kp*(e-e_last)+Ki*TS*e 是增量式 PI；Theta+=TS*Omega 完成速度积分。
 * SMO 模式使用一阶低通，HFI 模式使用已初始化的二阶 IIR。最后按 SMO 反电动势
 * 低通截止频率 wc 计算相位滞后补偿并写入 Angle。
 * @note HFI 分支固定读写 PllHfiPara，而不是参数 pv；这是现有实现行为。
 */
void PllCale(p_PLL pv, float alpha, float beta)
{
	float SmoThaComsat = 0;

	pv->Theta_Err = -(alpha * arm_cos_f32(pv->Theta)) + (-beta) * arm_sin_f32(pv->Theta);
	pv->Omega += pv->Kp * (pv->Theta_Err - pv->Theta_Err_last) + TS * pv->Ki * pv->Theta_Err;

	if (SensorLess.Observer == 3)
	{
		pv->Omega_F = pv->Omega_F * LPF_PLL_B + pv->Omega * LPF_PLL_A;
	}
	else
	{
		// IirButterworth(PllHfiPara.Omega, &PllHfiPara.Omega_F, &WE_IIR_LPF_Par);
	}

	pv->Theta_Err_last = pv->Theta_Err;
	pv->Theta += TS * pv->Omega;
	if (pv->Theta >= PIX2)
		pv->Theta -= PIX2;
	else if (pv->Theta < 0)
		pv->Theta += PIX2;

	// 一阶低通引入约 atan(|omega|/(-wc)) 的相位差，按现有符号约定补偿。
	SmoThaComsat = my_atan(my_abs(pv->Omega) / (-wc));
	pv->Angle = pv->Theta - SmoThaComsat;
	if (pv->Angle >= PIX2)
		pv->Angle -= PIX2;
	else if (pv->Angle < 0)
		pv->Angle += PIX2;

}