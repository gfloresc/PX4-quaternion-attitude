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

#include "MulticopterQuatFTSMCAtt.hpp"

using namespace matrix;

MulticopterQuatFTSMCAtt::MulticopterQuatFTSMCAtt() :
	QuatAttitudeModuleBase(MODULE_NAME, quat_att_control_status_s::CONTROLLER_FTSMC)
{
}

void MulticopterQuatFTSMCAtt::updateControllerParams()
{
	_gains.alpha1 = _param_a1.get();
	_gains.alpha2 = _param_a2.get();
	_gains.p = _param_p.get();
	_gains.q = _param_q.get();
	_gains.beta1 = _param_b1.get();
	_gains.beta2 = _param_b2.get();
	_gains.p1 = _param_p1.get();
	_gains.q1 = _param_q1.get();
	_gains.upsilon = _param_ups.get();
	_gains.phi = _param_phi.get();
	_gains.tau_max = _param_tau_max.get();
}

Vector3f MulticopterQuatFTSMCAtt::computeTorqueNm(const Quatf &q, const Vector3f &omega,
		const Quatf &q_d, const Vector3f &omega_d, const Vector3f &omega_d_dot,
		quat_att_control_status_s &status)
{
	const auto out = quat_ctrl::ftsmc_control<float>(q, omega, q_d, omega_d, _J, _gains, /*shortest_path=*/true);

	out.err.Qe.copyTo(status.q_e);
	out.err.omega_tilde.copyTo(status.omega_tilde);
	out.tau_unsat.copyTo(status.torque_unsat_nm);
	out.S.copyTo(status.sliding);
	status.saturated = out.saturated;
	return out.tau;
}

int MulticopterQuatFTSMCAtt::task_spawn(int argc, char *argv[])
{
	MulticopterQuatFTSMCAtt *instance = new MulticopterQuatFTSMCAtt();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) {
			return PX4_OK;
		}

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;

	return PX4_ERROR;
}

int MulticopterQuatFTSMCAtt::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int MulticopterQuatFTSMCAtt::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Quaternion fixed-time sliding-mode attitude controller baseline (raw, no
boundary layer unless MC_QSM_PHI > 0), replacing the mc_att_control +
mc_rate_control cascade when MC_ATT_CTRL_SEL is 3.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("mc_quat_ftsmc_att", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int mc_quat_ftsmc_att_main(int argc, char *argv[])
{
	return MulticopterQuatFTSMCAtt::main(argc, argv);
}
