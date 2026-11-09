/****************************************************************************
 *
 *   Copyright (c) 2026 Gerardo Flores. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file MulticopterQuatFTSMCAtt.hpp
 *
 * Quaternion fixed-time sliding-mode attitude controller baseline (raw). MC_ATT_CTRL_SEL = 3.
 */

#pragma once

#include <lib/quat_attitude_control/QuatAttitudeModuleBase.hpp>
#include <lib/quat_attitude_control/QuatFTSMCAttitudeControl.hpp>
#include <px4_platform_common/module.h>

class MulticopterQuatFTSMCAtt : public ModuleBase<MulticopterQuatFTSMCAtt>, public QuatAttitudeModuleBase
{
public:
	MulticopterQuatFTSMCAtt();
	~MulticopterQuatFTSMCAtt() override = default;

	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);

	bool init() { return QuatAttitudeModuleBase::init(); }

protected:
	matrix::Vector3f computeTorqueNm(const matrix::Quatf &q, const matrix::Vector3f &omega,
					 const matrix::Quatf &q_d, const matrix::Vector3f &omega_d, const matrix::Vector3f &omega_d_dot,
					 quat_att_control_status_s &status) override;

	void updateControllerParams() override;

private:
	quat_ctrl::FTSMCGains<float> _gains{};

	DEFINE_PARAMETERS(
		(ParamFloat<px4::params::MC_QSM_A1>) _param_a1,
		(ParamFloat<px4::params::MC_QSM_A2>) _param_a2,
		(ParamFloat<px4::params::MC_QSM_P>) _param_p,
		(ParamFloat<px4::params::MC_QSM_Q>) _param_q,
		(ParamFloat<px4::params::MC_QSM_B1>) _param_b1,
		(ParamFloat<px4::params::MC_QSM_B2>) _param_b2,
		(ParamFloat<px4::params::MC_QSM_P1>) _param_p1,
		(ParamFloat<px4::params::MC_QSM_Q1>) _param_q1,
		(ParamFloat<px4::params::MC_QSM_UPS>) _param_ups,
		(ParamFloat<px4::params::MC_QSM_PHI>) _param_phi,
		(ParamFloat<px4::params::MC_QSM_TAU_MAX>) _param_tau_max
	)
};
