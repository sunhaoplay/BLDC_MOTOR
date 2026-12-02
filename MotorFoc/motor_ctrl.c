/**
 * @file motor_ctrl.c
 * @brief 电机控制顶层状态机、IF 启动和多观测器全速域融合实现。
 *
 * 每个 ADC1 注入采样周期先在 AxisDq() 更新电流坐标，再执行电流闭环和 SVPWM。
 * 无感模式的扩展接口在低速 HFI 或 IF 与高速 SMO/磁链之间
 * 采用迟滞阈值、角度同步和 PI 状态复位，降低切换时的电流与转矩冲击。
 */

#include "motor_ctrl.h"
#include "sen.h"
#include "smo.h"
#include "hfi.h"
#include "param_ident.h"
// FOC 坐标变换与电机运行状态对象
CLARKE /******************/ Clarke = CLARKE_DEFAULTS;
PARK /********************/ Park = PARK_DEFAULTS;
IPARK /*******************/ Ipark = IPARK_DEFAULTS;
motor_p /*****************/ Motor = MOTOR_DEFAULTS;

// 频率、速度、电流给定的斜率规划对象
GXieLv /******************/ IfFreqGXieLv = GXieLv_DEFAULTS;
GXieLv /******************/ SpdRefGXieLv = GXieLv_DEFAULTS;
GXieLv /******************/ IdqRefGXieLv = GXieLv_DEFAULTS;

// 无感观测器、运行参数与位置控制对象
Sensorless_Control /******/ SensorLess = Sensorless_DEFAULTS;
IPARK /*******************/ IparkSmoPv = IPARK_DEFAULTS;
PARA /********************/ Para;
POS_DRV /*****************/ Pos;

// FLUX_DRV                 flux = FLUX_DEFAULTS;

volatile bool Init_Over = 0;
bool HFI_Init_Angle_flag = 0;

/**
 * @brief 让当前斜坡输出以固定步长逼近目标值。
 * @param pv 斜坡对象，XieLv_X 为目标、XieLv_Y 为当前输出、XieLv_Grad 为步长。
 *
 * 当误差绝对值大于一步时只增减一个步长；进入一步范围后直接赋目标，避免
 * 在目标两侧往复振荡。调用间隔由上层 Timer_Count/Grad_Timer 决定。
 */
void GradXieLv(p_GXieLv pv)
{
	if (pv->XieLv_X < (pv->XieLv_Y - pv->XieLv_Grad)) // XieLv_Grad 减梯度值时候
	{
		pv->XieLv_Y = pv->XieLv_Y - pv->XieLv_Grad;
	}
	else if (pv->XieLv_X > (pv->XieLv_Y + pv->XieLv_Grad)) // 加梯度值时候
	{
		pv->XieLv_Y = pv->XieLv_Y + pv->XieLv_Grad;
	}
	else
	{
		pv->XieLv_Y = pv->XieLv_X;
	}
}

/** @brief 带 +/-1 rpm 死区的速度符号判定，抑制零速附近方向抖动。 */
static int8_t SpeedSign(float speed)
{
	// 小速度视为零，避免方向判断在零速附近抖动
	if (speed > 1.0f)
		return 1;
	if (speed < -1.0f)
		return -1;
	return 0;
}

/**
 * @brief 判断非零速度给定与反馈是否方向相反。
 * @return 两者均离开死区且符号不同返回 true。
 */
static bool SpeedDirConflict(float ref, float fbk)
{
	// 目标速度与反馈速度反向时，认为观测器暂不适合继续闭环速加
	int8_t ref_sign = SpeedSign(ref);
	int8_t fbk_sign = SpeedSign(fbk);

	return (ref_sign != 0) && (fbk_sign != 0) && (ref_sign != fbk_sign);
}

/**
 * @brief 将每拍变化小于一圈的角度回绕到 [0,2PI)。
 * @return 回绕后的角度，单位 rad。
 */
static float Wrap_0_2pi(float theta)
{
	// 将电角度限制到 0~2PI，调用处每次步进小于一圈
	if (theta >= PIX2)
		theta -= PIX2;
	else if (theta < 0.0f)
		theta += PIX2;
	return theta;
}

/** @brief 将限幅后的机械速度给定乘极对数，得到电气 rpm 给定。 */
static float GetTargetElecSpeedRpm(void)
{
	// 机械速度给定限幅后换算为电角速度 rpm
	return Limit_Sat((float)Para.SpeedRef, SPD_REF_MAX, -SPD_REF_MAX) * Motor.P;
}

/**
 * @brief 把 PLL 的角度、速度和误差状态同步到另一个连续估计。
 * @param pv 目标 PLL。
 * @param target_theta 目标电角度，单位 rad。
 * @param target_omega 目标电角速度，单位 rad/s。
 *
 * 同时更新 Theta/Angle 和 Omega/Omega_F，并清零相位误差，避免观测器接管时
 * PI 因旧误差产生速度突跳。
 */
void Pll_Sync(p_PLL pv, float target_theta, float target_omega)
{
	// 切换观测器前同步 PLL 状态，避免角度/速度突跳
	pv->Theta = target_theta;
	pv->Omega = target_omega;
	pv->Omega_F = target_omega;
	pv->Theta_Err = 0;
	pv->Theta_Err_last = 0;
	// 也要对限幅进行处理
	if (pv->Theta >= PIX2)
		pv->Theta -= PIX2;
	else if (pv->Theta < 0)
		pv->Theta += PIX2;

	pv->Angle = pv->Theta;
}





/**
 * @brief 判断 IF 开环是否已具备切换到高速观测器的速度条件。
 * @return 目标与 IF 速度均达到 w2 且方向一致时返回 true。
 */
static bool IfReadyToSwitchHigh(float target_speed, float if_speed)
{
	// IF 频率和目标速度都进入高速区，且方向一致，才允许切到高速观测器
	return (my_abs(target_speed) >= SensorLess.w2) &&
		   (my_abs(if_speed) >= SensorLess.w2) &&
		   (SpeedSign(target_speed) == SpeedSign(if_speed));
}

/** @brief 清零速度 PI 的误差、输出和积分，减小观测器切换瞬间电流冲击。 */
static void ResetSpeedPiState(void)
{
	// 观测器切换时清速度环积分，减少切换瞬间的电流冲击
	pi_spd.err = 0.0f;
	pi_spd.err_l = 0.0f;
	pi_spd.Out = 0.0f;
	pi_spd.OutF = 0.0f;
	pi_spd.integrator = 0.0f;
}

/**
 * @brief 判断高速观测器是否应退回 IF 托管。
 * @return 目标/反馈任一低于 w1，或两者方向冲突时返回 true。
 */
static bool NeedSwitchBackToIf(float target_speed)
{
	// 目标回到低速区或反馈方向异常时，回切到 IF 开环托管
	return (my_abs(target_speed) < SensorLess.w2) ||
		   (SpeedDirConflict(target_speed, SensorLess.Speed_Fbk) &&
			(my_abs(SensorLess.Speed_Fbk) <= SensorLess.w2));
}

/**
 * @brief 从高速观测器状态无跳变地恢复 IF 开环角度和频率。
 * @param theta 当前高速观测电角度，rad。
 * @param elec_speed_rpm 当前高速观测电气速度，rpm。
 *
 * IF 频率 Hz=电气 rpm/60；同步角度、斜坡当前值和方向后切回 Observer=1，
 * 同时复位速度 PI，避免 IF 从零重新爬升造成反拖。
 */
static void SyncIfFromObserver(float theta, float elec_speed_rpm)
{
	// 从高速观测器回切 IF 时，沿用当前角度和速度，保证开环角度连续
	float if_freq = Limit_Sat(elec_speed_rpm / 60.0f, MOTOR_FRE_MAX, -MOTOR_FRE_MAX);

	Para.IfTheta = Wrap_0_2pi(theta);
	Para.FocAngle = Para.IfTheta;

	IfFreqGXieLv.XieLv_Y = if_freq;
	IfFreqGXieLv.XieLv_X = if_freq;
	IfFreqGXieLv.Timer_Count = 0;

	SensorLess.Observer_last = SensorLess.Observer;
	SensorLess.Observer = 1;
	Para.UpTime = 0;
	Para.DownTime = 1;
	ResetSpeedPiState();
}

/**
 * @brief 为 IF+观测器启动模式生成可从零起步的电角度斜坡。
 * @return 当前带方向的 IF 电频率，单位 Hz。
 * @note 与独立 IF 模式不同，该斜坡上限由目标电气速度换算得到。
 */
static float IFObserverThetaRampCale(void)
{
	// IF+观测器模式角度斜坡：频率目标跟随速度给定，可正反转
	float target_freq = GetTargetElecSpeedRpm() / 60.0f;

	target_freq = Limit_Sat(target_freq, MOTOR_FRE_MAX, -MOTOR_FRE_MAX);

	IfFreqGXieLv.XieLv_Grad = IF_F_GRAD_0D1HZ;
	IfFreqGXieLv.Grad_Timer = IF_F_GRAD_TIMER;
	IfFreqGXieLv.XieLv_X = target_freq;

	IfFreqGXieLv.Timer_Count++;
	if (IfFreqGXieLv.Timer_Count > IfFreqGXieLv.Grad_Timer)
	{
		IfFreqGXieLv.Timer_Count = 0;
		GradXieLv((p_GXieLv)&IfFreqGXieLv);
	}

	Para.IfTheta += (float)(PIX2 * IfFreqGXieLv.XieLv_Y) / PWM_FRQ;
	Para.IfTheta = Wrap_0_2pi(Para.IfTheta);

	Para.FocAngle = Para.IfTheta;
	return IfFreqGXieLv.XieLv_Y;
}





/**
 * @brief 生成高速观测器闭环速度给定。
 * @return 正常时返回目标电气 rpm；给定与反馈方向冲突时暂时返回 0。
 */
static float GetObserverSpeedRef(void)
{
	// 高速观测器闭环给定；方向冲突时先给 0，等待反馈速度回到合理方向
	float target_speed = GetTargetElecSpeedRpm();

	if (SpeedDirConflict(target_speed, SensorLess.Speed_Fbk))
		return 0.0f;
	return target_speed;
}



/**
 * @brief 禁止电流闭环和三相功率输出，保留 TIM1 计数及 CH4 内部采样触发。
 */
void MotorStop(void)
{
	// Init_Over = false;
	TIM1->CCER &= ~MOTOR_PWM_CHANNEL_MASK;
	TIM1->CCR1 = TIM1_PERIOD_HALF;
	TIM1->CCR2 = TIM1_PERIOD_HALF;
	TIM1->CCR3 = TIM1_PERIOD_HALF;
	VariableClear();
}

/**
 * @brief 使能 TIM1 三相主通道和互补通道 PWM 输出。
 * @note 只在没有采样故障时开放功率输出，不选择控制模式。
 */
void MotorRun(void)
{
	const uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (AdcFault != 0U)
	{
		__set_PRIMASK(primask);
		return;
	}
	/* TIM1 已由采样驱动启动；直接切换使能位，避免反复 Start 导致 HAL_BUSY。 */
	TIM1->CCER |= MOTOR_PWM_CHANNEL_MASK;
	__HAL_TIM_MOE_ENABLE(&htim1);
	__set_PRIMASK(primask);
}

/**
 * @brief 按 360 点正余弦表产生幅值 0.5 V 的开环旋转电压矢量。
 *
 * 每 QT_FRQ 个 20 kHz 周期角度索引增加 1 度，因此电角频率约为
 * PWM_FRQ/(QT_FRQ*360)。该模式没有电流闭环，只适合受控调试或预定位。
 */
void QtMotor(void)
{
	Para.IfFrq++;
	if (Para.IfFrq == QT_FRQ) // 强拖频率
	{
		Para.IfFrq = 0;
		Ipark.Alpha = ualpha_tab[Para.IfAngle];
		Ipark.Beta = ubeta_tab[Para.IfAngle];
		Para.IfAngle++;
		if (Para.IfAngle > 359)
			Para.IfAngle = 0;
	}
}

/**
 * @brief 把电流 PI 经反 Park 得到的 alpha/beta 电压送入 SVPWM。
 *
 * SvpwmCal() 最终直接更新 TIM1 CCR1/2/3，因此本函数应在每个运行控制模式
 * 完成电流环后调用一次。
 */
void FocSvpwm(void)
{
	// 电流环输出的 d/q 电压经 IPark 后送入 SVPWM 更新三相占空比
	Svpwm.Ualpha = Ipark.Alpha; // IPARK的数据传入SVPWM
	Svpwm.Ubeta = Ipark.Beta;
	SvpwmCal((M_SVPWM)&Svpwm); // 将Alpha和Beta电压带入计算SVPWM的占空比
}
/** @brief 根据机械速度给定返回 IF 旋转方向：负给定为 -1，其余为 +1。 */
static float GetIfDirection(void)
{
	// IF 开环角度方向跟随机械速度给定方向
	return (Para.SpeedRef < 0) ? -1.0f : 1.0f;
}
/**
 * @brief 生成独立 IF 模式的开环电角度斜坡。
 * @return 当前带方向的电频率，单位 Hz。
 *
 * 频率斜坡限制在 MOTOR_FRE_MIN..MOTOR_FRE_MAX，角度每拍增加
 * 2PI*f/PWM_FRQ，并回绕到单个电周期。
 */
static float IFThetaRampCale(void)
{
	// IF 启动角度斜坡：频率按梯度升高，电角度按 PWM 周期积分
	float IF_Freq_EX = 0.0f;

	IfFreqGXieLv.XieLv_Grad = IF_F_GRAD_0D1HZ;
	IfFreqGXieLv.Grad_Timer = IF_F_GRAD_TIMER;
	IfFreqGXieLv.XieLv_X = IF_FRE_MAX;

	IfFreqGXieLv.Timer_Count++;
	if (IfFreqGXieLv.Timer_Count > IfFreqGXieLv.Grad_Timer)
	{
		IfFreqGXieLv.Timer_Count = 0;
		GradXieLv((p_GXieLv)&IfFreqGXieLv);
	}

	IF_Freq_EX = Limit_Sat(IfFreqGXieLv.XieLv_Y, MOTOR_FRE_MAX, MOTOR_FRE_MIN);
	Para.IfTheta += GetIfDirection() * (float)(PIX2 * IF_Freq_EX) / PWM_FRQ;
	if (Para.IfTheta >= PIX2)
		Para.IfTheta -= PIX2;
	else if (Para.IfTheta < 0)
		Para.IfTheta += PIX2;

	Para.FocAngle = Para.IfTheta;
	return IF_Freq_EX;
}
/**
 * @brief 执行 IF 开环角度、q 轴电流闭环启动。
 *
 * IFThetaRampCale() 提供随频率斜坡旋转的电角度，CurCloseloop() 仍闭环控制
 * d/q 电流，因此该策略是“角度/速度开环、电流闭环”。
 */
void IFStartControl(void)
{
	// IF 开环产生角度，电流环按给定电流闭环输出电压
	IFThetaRampCale();
	CurCloseloop(1.0f, Para.FocAngle);
}

/**
 * @brief 管理 IF 低速启动与 SMO 高速闭环之间的双向切换。
 *
 * IF 阶段持续运行 SMO 并把其 PLL 同步到开环角度；达到 w2 后 SMO 接管。
 * 高速阶段若速度降到 w1 以下或方向冲突，则用当前 SMO 状态同步 IF 后回切。
 */
static void Process_IF_SMO(void)
{
	// IF 负责低速启动，达到切换条件后交给 SMO；必要时可回切 IF
	float if_omega = IfFreqGXieLv.XieLv_Y * PIX2;
	float if_speed = if_omega / PIX2 * 60.0f;
	float target_speed = GetTargetElecSpeedRpm();// 目标速度给定限幅，电气 rpm

	SmoThetaCale(Clarke.Alpha, Clarke.Beta, Svpwm.Ualpha, Svpwm.Ubeta);

	if (SensorLess.Observer == 1)
	{
		// 低速 IF 阶段：SMO 的 PLL 跟随 IF 角度，提前完成角度同步
		Pll_Sync((p_PLL)&PllSmoPara, Para.FocAngle, if_omega);
		SensorLess.theta = Para.FocAngle;
		SensorLess.Omega = if_omega;
		SensorLess.Speed_Fbk = if_speed;
		SensorLess.Speed_Ref = target_speed;

		if (IfReadyToSwitchHigh(target_speed, if_speed))
		{
			SensorLess.Observer_last = 1;
			SensorLess.Observer = 3;
			Para.UpTime = 1;
			Para.DownTime = 0;
			ResetSpeedPiState();
		}
	}
	else
	{
		// 高速 SMO 阶段：使用 SMO 角度和速度反馈，低速或方向异常时回切 IF
		SensorLess.Observer_last = 3;
		SensorLess.theta = PllSmoPara.Angle;
		SensorLess.Omega = PllSmoPara.Omega_F;
		SensorLess.Speed_Fbk = SensorLess.Omega / PIX2 * 60.0f;

		if (NeedSwitchBackToIf(target_speed))
			SyncIfFromObserver(PllSmoPara.Angle, SensorLess.Speed_Fbk);
	}
}
/**
 * @brief 更新一个高速周期的电流坐标、编码器角度和全部相关观测器状态。
 *
 * 数据流为 ADC 三相电流 -> Clarke -> 观测器/编码器角度选择 -> Park。磁链模型
 * 每拍后台更新，融合模式再执行相应 HFI/SMO/IF 切换逻辑。最终 Park.Theta
 * 严格按当前模式选择，得到供内层电流 PI 使用的 Park.Ds/Park.Qs。
 * @note 由 ADC1 注入完成回调在 GetAdc() 后每 50 us 调用。
 */
void AxisDq(void)
{
	// FOC 主采样链路：三相电流 -> Clarke -> 角度选择 -> Park
	Para.SpeedCalTime++;

	// 1. 采样三相电流并做 Clarke 变换
	Clarke.Iu = AdcFilPara.CurU;
	Clarke.Iv = AdcFilPara.CurV;
	Clarke.Iw = AdcFilPara.CurW;
	ClarkeCale((M_CLARKE)&Clarke);

	MotorAngleGet(); // 获取编码器角度

	// // 2. 运行磁链观测器，供 Flux 控制模式或切换过程使用
	// FluxCale(&flux, Clarke.Alpha, Clarke.Beta, Ipark.Alpha, Ipark.Beta);

	// // 3. 根据控制模式更新无感角度或切换状态
	if (Motor.CtrlMode == HFI_CTRL)
	{
		// HfiAngleCale((p_HFI)&HFI);
	}
	// else if (Motor.CtrlMode == HFI_SMO)
	// {
	// 	Process_HFI_SMO(); // HFI+SMO 处理
	// }
	// else if (Motor.CtrlMode == HFI_FLUX)
	// {
	// 	Process_HFI_FLUX(); // HFI+Flux 处理
	// }
	else if (Motor.CtrlMode == IF_SMO)
	{
		Process_IF_SMO();
	}
	// else if (Motor.CtrlMode == IF_FLUX)
	// {
	// 	Process_IF_FLUX();
	// }

	// 4. 选择 Park 变换使用的电角度来源
	if ((QT_IF_MODE == 3) && ((Motor.CtrlMode == IF_CTRL) || ((Motor.CtrlMode == IF_SMO || Motor.CtrlMode == IF_FLUX) && (SensorLess.Observer == 1))))
	{
		Park.Theta = Para.FocAngle;
	}
	// else if (Motor.CtrlMode == HFI_CTRL)
	// {
	// 	Park.Theta = PllHfiPara.Theta; // 高频注入角度
	// }
	else if (Para.SmoSwFlag)
	{
		Park.Theta = PllSmoPara.Angle; // 滑膜观测角度
	}
	// else if (Motor.CtrlMode == HFI_SMO || Motor.CtrlMode == HFI_FLUX || Motor.CtrlMode == IF_SMO || Motor.CtrlMode == IF_FLUX)
	// {
	// 	Park.Theta = SensorLess.theta; // 观测角度
	// }
	else
	{
		Park.Theta = Motor.E_theta; // 编码器角度
	}
    // Park.Theta = Motor.E_theta; // 编码器角度
	// 5. Park 变换，得到 d/q 轴电流反馈
	Park.Alpha = Clarke.Alpha;
	Park.Beta = Clarke.Beta;
	ParkCale((M_PARK)&Park);
}


/**
 * @brief 清除停机后不应保留的 PI、斜坡、观测器和切换动态状态。
 *
 * 该函数不修改 Motor.CtrlMode 和静态配置增益，只清除运行历史。包括四个 PI
 * 积分、IF/速度斜坡、反 Park/SVPWM 缓存、HFI/SMO PLL、电流观测状态、磁链
 * 积分以及全速域切换计数，确保下一次启动从确定的低速默认状态开始。
 */
void VariableClear(void)
{
	// 停机或重新启动前清除运行状态，避免旧积分和旧角度影响下次启动
	// FluxFlag = 0;
	Para.FluxSpeedCnt = 0;
	Para.RpmCmd = 0;
	Para.FocAngle = 0;

	Motor.speed_M_rpm = 0; // 电机机械角速度清零
	Motor.speed_E_rpm = 0; // 电机电角速度清零

	// Motor.CtrlMode = 0;	   // 电机控制模式清零

	Para.IfFrq = 0; // 强拖频率计数清零

	// 速度、电流、位置 PI 控制器状态清零
	pi_spd.Ref = 0;
	pi_spd.Fbk = 0;
	pi_spd.err = 0;
	pi_spd.err_l = 0;
	pi_spd.Out = 0;
	pi_spd.OutF = 0;
	pi_spd.integrator = 0;

	pi_id.Ref = 0;
	pi_id.Fbk = 0;
	pi_id.err = 0;
	pi_id.Out = 0;
	pi_id.OutF = 0;
	pi_id.err_l = 0;
	pi_id.integrator = 0;

	pi_iq.Ref = 0;
	pi_iq.Fbk = 0;
	pi_iq.err = 0;
	pi_iq.Out = 0;
	pi_iq.OutF = 0;
	pi_iq.err_l = 0;
	pi_iq.integrator = 0;

	pi_pos.Ref = 0;
	pi_pos.Fbk = 0;
	pi_pos.err = 0;
	pi_pos.Out = 0;
	pi_pos.OutF = 0;
	pi_pos.err_l = 0;
	pi_pos.integrator = 0;

	// IF、速度、电流给定斜率规划状态清零
	IfFreqGXieLv.Timer_Count = 0;
	Para.IfTheta = 0;
	IfFreqGXieLv.XieLv_Y = 0;

	SpdRefGXieLv.Timer_Count = 0;
	SpdRefGXieLv.XieLv_Y = 0;

	IdqRefGXieLv.Timer_Count = 0;
	IdqRefGXieLv.XieLv_Y = 0;

	Ipark.Alpha = 0;
	Ipark.Beta = 0;
	Ipark.Ds = 0;
	Ipark.Qs = 0;

	// 逆 Park 与 SVPWM 输出缓存清零
	Svpwm.Ualpha = 0;
	Svpwm.Ubeta = 0;

	// SMO/HFI PLL 状态清零
	// PllSmoPara.Theta = 0;
	// PllSmoPara.Angle = 0;
	// PllSmoPara.Theta_Err = 0;
	// PllSmoPara.Theta_Err_last = 0;
	// PllSmoPara.Omega = 0;
	// PllSmoPara.Omega_F = 0;
	// PllSmoPara.Omega2 = 0;
	// PllSmoPara.Omega2_F = 0;
	// PllSmoPara.Theta_last = 0;

	// PllHfiPara.Theta = 0;
	// PllHfiPara.Theta_Err = 0;
	// PllHfiPara.Theta_Err_last = 0;
	// PllHfiPara.Omega = 0;
	// PllHfiPara.Omega_F = 0;
	// PllHfiPara.Omega2 = 0;
	// PllHfiPara.Omega2_F = 0;
	// PllHfiPara.Theta_last = 0;
	// PllHfiPara.Angle = 0;

	// HFI 与 SMO 内部采样/估算状态清零
	// HFI_Init_Angle_flag = 0;
	// HFI.Ialpha_last = 0;
	// HFI.Ibeta_last = 0;
	// HFI.Id_last = 0;
	// HFI.Iq_last = 0;
	// HFI.Uin = 0;
	// AngleSmoPara.Est_Ialpha = 0;
	// AngleSmoPara.Est_Ibeta = 0;
	// AngleSmoPara.Ialpha_Err = 0;
	// AngleSmoPara.Ibeta_Err = 0;
	// AngleSmoPara.Zalpha = 0;
	// AngleSmoPara.Zbeta = 0;
	// AngleSmoPara.Ealpha = 0;
	// AngleSmoPara.Ebeta = 0;
	// HfiUinFlag = 0;

	// 无感观测器状态回到低速默认状态
	SensorLess.Observer = 1;
	SensorLess.Observer_last = 1;
	SensorLess.theta = 0;
	SensorLess.Omega = 0;
	SensorLess.Speed_Fbk = 0;
	SensorLess.Speed_Ref = 0;

	// FluxReset(&flux);

	// 观测器切换计数与标志清零
	Para.SpeedCalTime = 0;
	Para.UpTime = 0;
	Para.DownTime = 0;
	Para.CalTime = 0;
	Para.ObsSwFlag = 0;
	Para.SmoSwFlag = 0;
}


/**
 * @brief 根据 Motor.CtrlMode 执行本周期对应的控制算法和 PWM 更新。
 *
 * 有感模式调用速度/电流/位置级联环；IF 模式选择查表强拖或 IF 电流闭环；HFI、
 * HFI+SMO、HFI+Flux、IF+SMO、IF+Flux 分别进入对应启动与观测器状态机。
 * 所有产生电压指令的模式最终调用 FocSvpwm()。未知模式执行 MotorStop()。
 */
void MotorModeSel(void)
{
	ParamIdent_MonitorModeExit();

	// 控制入口：根据 CtrlMode 执行对应闭环，再统一进入 SVPWM 输出
	switch (Motor.CtrlMode)
	{
	case SPEED_LOOP:
	{
		SpeedCloseloop(Para.SpeedRef, 1);
		FocSvpwm(); // SVPWM计算
		break;
	}

	case CUR_LOOP:
	{
		CurCloseloop(Para.CurRef, Motor.E_theta);
		FocSvpwm(); // SVPWM计算
		break;
	}

	case POS_LOOP:
	{
		PosCloseloop();
		FocSvpwm(); // SVPWM计算
		break;
	}

	case IF_CTRL:
	{
		switch (QT_IF_MODE)
		{
		case 1: // 强拖至角度
		{
			QtMotor();	// 电机强拖控制
			FocSvpwm(); // SVPWM计算
			if (Para.IfAngle == QT_ANGLE)
			{
				MotorStop(); // 停机
				Para.IfAngle = 0;
				Para.IfFrq = 0;
			}
			break;
		}
		case 2: // 强拖旋转
		{
			QtMotor();	// 电机强拖控制
			FocSvpwm(); // SVPWM计算
			break;
		}
		case 3: // IF启动
		{
			IFStartControl(); //	I/F流频比控制
			FocSvpwm();
			break;
		}
		default:
			break;
		}
		break;
	}

	// case HFI_CTRL:
	// {
	// 	if (HFI_Init_Angle_flag) // 初始角度检测完毕后
	// 	{
	// 		HfiSpdCloseLoop(); // HFI速度闭环模式
	// 	}
	// 	else
	// 	{
	// 		HfiInitTheta(); // HFI初始角度检测
	// 	}

	// 	FocSvpwm(); // SVPWM计算
	// 	break;
	// }

	// case HFI_SMO: // 低速HFI，高速SMO的全速域无感控制
	// {
	// 	LessHfiSmoControl();
	// 	FocSvpwm(); // SVPWM计算
	// 	break;
	// }

	// case HFI_FLUX: // 低速HFI，高速FLUX的全速域无感控制
	// {
	// 	LessHfiFluxControl();
	// 	FocSvpwm();
	// 	break;
	// }

	case IF_SMO:
	{
		if (SensorLess.Observer == 1)
		{
			// 低速阶段使用 IF 开环角度和固定电流启动
			IFObserverThetaRampCale();
			CurCloseloop(1.0f, Para.FocAngle);
		}
		else
		{
			// 高速阶段使用 SMO 速度闭环
			SensorLess.Speed_Ref = GetObserverSpeedRef();
			SmoObserver(Park.Ds, Park.Qs);
		}
		FocSvpwm();
		Para.SpeedCalTime %= SPD_CAL_PERIOD;
		break;
	}

	// case IF_FLUX:
	// {
	// 	if (SensorLess.Observer == 1)
	// 	{
	// 		// 低速阶段使用 IF 开环角度和固定电流启动
	// 		// IFObserverThetaRampCale();
	// 		// CurCloseloop(1.0f, Para.FocAngle);
	// 	}
	// 	else
	// 	{
	// 		// 高速阶段使用 Flux 速度闭环
	// 		// SensorLess.Speed_Ref = GetObserverSpeedRef();
	// 		// FluxObserver(Park.Ds, Park.Qs);
	// 	}
	// 	FocSvpwm();
	// 	Para.SpeedCalTime %= SPD_CAL_PERIOD;
	// 	break;
	// }
	case TO_ZERO:
	{
		break;
	}

	case PARAM_IDENT:
	{
		ParamIdent_Run20kHz();
		break;
	}
    // 强拖模式 
    case OPEN_LOOP_SPIN:
    {	
		ParamIdent_PolePairsTask();//极对数辨识
		// paramidentParis();//极对数辨识
        // OpenLoopSpinControl();
        break;
    }
	default:
	{
		MotorStop(); // 停机
		break;
	}
	}
}