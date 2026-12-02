/**
 * @file smo.c
 * @brief 实现 PMSM alpha/beta 滑模观测器及其速度、电流闭环。
 *
 * 电流预测模型来自 dI/dt=-(Rs/Ls)I+(U-E)/Ls。滑模饱和信号 Z 代替未知反电动势，
 * 低通后得到 Ealpha/Ebeta。方向迟滞避免速度换向期间 PLL 输入极性频繁翻转。
 */

#include "motor_ctrl.h"
#include "smo.h"
#include "hfi.h"
Angle_SMO AngleSmoPara = Angle_SMO_DEFAULTS;

float SMO_Angle1; /**< 保留的角度补偿调试量。 */
float SMO_H;      /**< 保留的滑模增益调试量。 */

static float Smo_Dir = 1.0f; /**< 当前 PLL 反电动势极性：+1 正转，-1 反转。 */

/**
 * @brief 更新滑模电流观测器、反电动势估计和 PLL。
 * @param pv SMO 输入输出状态对象。
 *
 * 前向欧拉电流模型：Ihat[n+1]=Ihat[n]+TS*(-Rs/Ls*Ihat+(U-Z)/Ls)。
 * 误差经 Sat(err,0.5)*SMO_KSLIDE 生成连续化滑模信号，减少 sign() 引起的抖振；
 * Z 经一阶低通后近似反电动势。换向时只有反馈速度进入 +/-50 rpm 区域才改变
 * PLL 输入极性，避免仍在反向旋转时直接切换角度定义。
 */
void SmoAngleCale(p_Angle_SMO pv)
{
	pv->Est_Ialpha += TS * (-Motor.Rs / Motor.Ls * pv->Est_Ialpha + 1 / Motor.Ls * (pv->Ualpha - pv->Zalpha));
	pv->Est_Ibeta += TS * (-Motor.Rs / Motor.Ls * pv->Est_Ibeta + 1 / Motor.Ls * (pv->Ubeta - pv->Zbeta));

	pv->Ialpha_Err = pv->Est_Ialpha - pv->Ialpha;
	pv->Ibeta_Err = pv->Est_Ibeta - pv->Ibeta;

	pv->Zalpha = SMO_KSLIDE * Sat(pv->Ialpha_Err, 0.5f);
	pv->Zbeta = SMO_KSLIDE * Sat(pv->Ibeta_Err, 0.5f);

	// y[n]=B*y[n-1]+A*x[n]，滤除滑模开关高频分量以提取等效反电动势。
	pv->Ealpha = pv->Ealpha * LPF_SMO_B + pv->Zalpha * LPF_SMO_A;
	pv->Ebeta = pv->Ebeta * LPF_SMO_B + pv->Zbeta * LPF_SMO_A;

	if (SensorLess.Speed_Ref >= 0)
	{
		// 正转指令下，实际反转基本停止后才采用正向反电动势极性。
		if (SensorLess.Speed_Fbk >= -50.0f)
			Smo_Dir = 1.0f;
	}
	else
	{
		// 反转指令下，实际正转基本停止后才采用反向反电动势极性。
		if (SensorLess.Speed_Fbk <= 50.0f)
			Smo_Dir = -1.0f;
	}

	if (Smo_Dir == 1.0f)
		PllCale((p_PLL)&PllSmoPara, pv->Ealpha, pv->Ebeta);
	else
		PllCale((p_PLL)&PllSmoPara, -pv->Ealpha, -pv->Ebeta);
}

/**
 * @brief 根据电机 Rs、Ls、基值和采样周期计算离散 SMO 模型参数。
 *
 * F=exp(-Rs/Ls*TS) 是零输入电流衰减系数；G=(Vb/Ib)/Rs*(1-F) 是标幺输入增益。
 * 当前主计算路径使用前向欧拉式，但保留这组参数供另一种离散实现使用。
 */
void SMO_Init(void)
{
	AngleSmoPara.Fsmopos = exp((-Motor.Rs / Motor.Ls) * TS);
	AngleSmoPara.Gsmopos = (Motor.Vb / Motor.Ib) * (1 / Motor.Rs) * (1 - AngleSmoPara.Fsmopos);
	AngleSmoPara.E0 = 0.5;
}

/**
 * @brief 运行 SMO 无感速度外环与 d/q 电流内环。
 * @param Id 以当前 SMO 角度变换得到的 d 轴电流，单位 A。
 * @param Iq 以当前 SMO 角度变换得到的 q 轴电流，单位 A。
 *
 * 速度 PI 按 SPD_CAL_PERIOD 分频运行并产生 IqRef；d 轴给定固定为 0。两个电流
 * PI 输出经过低通，再按 SensorLess.theta 反 Park 得到电压指令。
 */
void SmoObserver(float Id, float Iq)
{
	if (Para.SpeedCalTime == SPD_CAL_PERIOD)
	{
		pi_spd.Ref = SensorLess.Speed_Ref;
		pi_spd.Fbk = SensorLess.Speed_Fbk;
		PiController((M_PI_Control)&pi_spd);
		pi_spd.OutF = pi_spd.OutF * LPF_I_RUN_B + pi_spd.Out * LPF_I_RUN_A;
	}

	pi_id.Ref = 0;
	pi_id.Fbk = Id;
	PiController((M_PI_Control)&pi_id);
	pi_id.OutF = pi_id.OutF * LPF_I_RUN_B + pi_id.Out * LPF_I_RUN_A;

	pi_iq.Ref = pi_spd.OutF;
	pi_iq.Fbk = Iq;
	PiController((M_PI_Control)&pi_iq);
	pi_iq.OutF = pi_iq.OutF * LPF_I_RUN_B + pi_iq.Out * LPF_I_RUN_A;

	Ipark.Theta = SensorLess.theta;
	Ipark.Ds = pi_id.OutF;
	Ipark.Qs = pi_iq.OutF;
	IPARK_Cale((M_IPARK)&Ipark);
}

/**
 * @brief 把本周期 alpha/beta 测量量写入全局 SMO 并执行一次更新。
 * @param Ialpha alpha 轴实测电流，单位 A。
 * @param Ibeta beta 轴实测电流，单位 A。
 * @param Ualpha 上一控制周期实际使用的 alpha 轴电压指令，单位 V。
 * @param Ubeta 上一控制周期实际使用的 beta 轴电压指令，单位 V。
 */
void SmoThetaCale(float Ialpha, float Ibeta, float Ualpha, float Ubeta)
{
	AngleSmoPara.Ialpha = Ialpha;
	AngleSmoPara.Ibeta = Ibeta;
	AngleSmoPara.Ualpha = Ualpha;
	AngleSmoPara.Ubeta = Ubeta;
	SmoAngleCale((p_Angle_SMO)&AngleSmoPara);
}
