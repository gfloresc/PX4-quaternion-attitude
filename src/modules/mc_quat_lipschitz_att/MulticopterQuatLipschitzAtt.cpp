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

#include "MulticopterQuatLipschitzAtt.hpp"

using namespace matrix;

MulticopterQuatLipschitzAtt::MulticopterQuatLipschitzAtt() :
	QuatAttitudeModuleBase(MODULE_NAME, quat_att_control_status_s::CONTROLLER_LIPSCHITZ)
{
}

void MulticopterQuatLipschitzAtt::updateControllerParams()
{
	_gains.k1 = _param_k1.get();
	_gains.k3 = _param_k3.get();
	_gains.k4 = _param_k4.get();
	_gains.kappa = _param_kappa.get();
	_gains.b = _param_b.get();
	_gains.tau_max = _param_tau_max.get();
}

Vector3f MulticopterQuatLipschitzAtt::computeTorqueNm(const Quatf &q, const Vector3f &omega,
		const Quatf &q_d, const Vector3f &omega_d, const Vector3f &omega_d_dot,
		quat_att_control_status_s &status)
{
	const auto out = quat_ctrl::lipschitz_control<float>(q, omega, q_d, omega_d, omega_d_dot, _J, _gains,
			 /*shortest_path=*/true);

	out.err.Qe.copyTo(status.q_e);
	out.err.omega_tilde.copyTo(status.omega_tilde);
	out.tau_unsat.copyTo(status.torque_unsat_nm);
	status.saturated = out.saturated;
	status.lyapunov = out.V;
	return out.tau;
}

int MulticopterQuatLipschitzAtt::task_spawn(int argc, char *argv[])
{
	MulticopterQuatLipschitzAtt *instance = new MulticopterQuatLipschitzAtt();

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

int MulticopterQuatLipschitzAtt::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int MulticopterQuatLipschitzAtt::print_usage(const char *reason)
{
	if (reason) {
		PX4_WARN("%s\n", reason);
	}

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Lipschitz quaternion attitude controller (Flores & Torres, tracking law): static
full-state feedback of the quaternion and rate errors that replaces the
mc_att_control + mc_rate_control cascade when MC_ATT_CTRL_SEL is 1.
It subscribes to vehicle_attitude, vehicle_angular_velocity and
vehicle_attitude_setpoint and publishes vehicle_torque_setpoint and
vehicle_thrust_setpoint. Torques are computed in N m with the MC_QL_* gains and
MC_QA_J** inertia and converted to the normalized setpoint with MC_QA_TRQ_*.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("mc_quat_lipschitz_att", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();

	return 0;
}

extern "C" __EXPORT int mc_quat_lipschitz_att_main(int argc, char *argv[])
{
	return MulticopterQuatLipschitzAtt::main(argc, argv);
}
