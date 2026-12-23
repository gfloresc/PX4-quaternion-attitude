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

#include "QuatAttitudeModuleBase.hpp"

#include <px4_platform_common/log.h>
#include <drivers/drv_hrt.h>

using namespace matrix;

QuatAttitudeModuleBase::QuatAttitudeModuleBase(const char *name, uint8_t controller_id) :
	ModuleParams(nullptr),
	WorkItem(name, px4::wq_configurations::rate_ctrl),
	_controller_id(controller_id),
	_loop_perf(perf_alloc(PC_ELAPSED, name))
{
	_J.setIdentity();
}

QuatAttitudeModuleBase::~QuatAttitudeModuleBase()
{
	perf_free(_loop_perf);
}

bool QuatAttitudeModuleBase::init()
{
	if (!_vehicle_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	updateParams();
	parametersUpdated();
	return true;
}

void QuatAttitudeModuleBase::parametersUpdated()
{
	_J.setZero();
	_J(0, 0) = _common.jxx.get();
	_J(1, 1) = _common.jyy.get();
	_J(2, 2) = _common.jzz.get();

	_omega_d_filter.setCutoffFreq(_common.wd_cut.get());
	_omega_d_dot_filter.setCutoffFreq(_common.wdd_cut.get());

	updateControllerParams();
}

/*
 * Reference generator.  Omega_d is the body-frame angular velocity of the
 * desired attitude: Q_d(k-1)^-1 * Q_d(k) = exp(1/2 theta) with theta the
 * rotation vector in the desired body frame, Omega_d ~ theta / dt.  Both
 * Omega_d and its derivative are low-pass filtered (first order, cutoffs
 * MC_QA_WD_CUT / MC_QA_WDD_CUT) and held between setpoint updates.
 */
void QuatAttitudeModuleBase::updateReference(const vehicle_attitude_setpoint_s &sp)
{
	Quatf q_d(sp.q_d);

	if (!q_d.isAllFinite() || q_d.norm() < 0.5f) {
		return;
	}

	q_d.normalize();

	if (_have_setpoint) {
		const float dt = (sp.timestamp - _sp_timestamp) * 1e-6f;

		Quatf dq = _q_d.inversed() * q_d;
		dq.canonicalize();
		const Vector3f theta = AxisAnglef(dq);   // rotation vector, desired body frame
		const bool jump = (dt > 0.0005f) && (theta.norm() / dt > _common.wd_max.get());

		if (dt > 0.0005f && dt < 0.2f && !jump) {
			const Vector3f omega_raw = theta / dt;
			const Vector3f omega_filt = _omega_d_filter.update(omega_raw, dt);

			const Vector3f omega_dot_raw = (omega_filt - _omega_d_prev_filt) / dt;
			_omega_d_prev_filt = omega_filt;
			const Vector3f omega_dot_filt = _omega_d_dot_filter.update(omega_dot_raw, dt);

			const int mode = _common.ff_mode.get();
			_omega_d = (mode >= 1) ? omega_filt : Vector3f{};
			_omega_d_dot = (mode >= 2) ? omega_dot_filt : Vector3f{};

		} else if (dt >= 0.2f || jump) {
			// gap in the setpoint stream, or a setpoint *step* (rotation faster than MC_QA_WD_MAX,
			// e.g. the S2 attitude step): a discontinuity is not a velocity -> restart the
			// differentiator so the law runs as pure regulation towards the new setpoint
			_omega_d.setZero();
			_omega_d_dot.setZero();
			_omega_d_prev_filt.setZero();
			_omega_d_filter.reset(Vector3f{});
			_omega_d_dot_filter.reset(Vector3f{});
		}
	}

	_q_d_prev = _q_d;
	_q_d = q_d;
	_thrust_body = Vector3f(sp.thrust_body);
	_sp_prev_timestamp = _sp_timestamp;
	_sp_timestamp = sp.timestamp;
	_have_setpoint = true;
}

/*
 * Analytic tracking reference of the paper (Sec. V, tracking case): yaw
 * psi = A sin(om t) followed by pitch theta = A/2 sin(2 om t), applied on top of
 * the attitude setpoint at the start instant, with the exact desired body rate
 * and its exact derivative (desired body frame):
 *   Q_d = Q_0 * Qz(psi) * Qy(theta)
 *   Omega_d = (-psi' sin(theta), theta', psi' cos(theta))
 */
void QuatAttitudeModuleBase::analyticReference(float t, Quatf &q_d, Vector3f &omega_d, Vector3f &omega_d_dot) const
{
	const float A = _common.ref_a.get();
	const float om = _common.ref_om.get();

	const float pz = A * sinf(om * t);
	const float py = 0.5f * A * sinf(2.f * om * t);
	const float pz_d = A * om * cosf(om * t);
	const float py_d = A * om * cosf(2.f * om * t);
	const float pz_dd = -A * om * om * sinf(om * t);
	const float py_dd = -2.f * A * om * om * sinf(2.f * om * t);

	const Quatf qz(cosf(pz / 2.f), 0.f, 0.f, sinf(pz / 2.f));
	const Quatf qy(cosf(py / 2.f), 0.f, sinf(py / 2.f), 0.f);
	q_d = _ref_q0 * qz * qy;
	q_d.normalize();

	omega_d = Vector3f(-pz_d * sinf(py), py_d, pz_d * cosf(py));
	omega_d_dot = Vector3f(-pz_dd * sinf(py) - pz_d * cosf(py) * py_d,
			       py_dd,
			       pz_dd * cosf(py) - pz_d * sinf(py) * py_d);
}

void QuatAttitudeModuleBase::publishTorqueThrust(const Vector3f &torque_norm, const Vector3f &thrust_body,
		const hrt_abstime &timestamp_sample)
{
	vehicle_torque_setpoint_s torque{};
	vehicle_thrust_setpoint_s thrust{};

	for (int i = 0; i < 3; i++) {
		torque.xyz[i] = PX4_ISFINITE(torque_norm(i)) ? math::constrain(torque_norm(i), -1.f, 1.f) : 0.f;
		thrust.xyz[i] = PX4_ISFINITE(thrust_body(i)) ? math::constrain(thrust_body(i), -1.f, 1.f) : 0.f;
	}

	torque.timestamp_sample = timestamp_sample;
	thrust.timestamp_sample = timestamp_sample;
	torque.timestamp = hrt_absolute_time();
	thrust.timestamp = torque.timestamp;
	_vehicle_thrust_setpoint_pub.publish(thrust);
	_vehicle_torque_setpoint_pub.publish(torque);
}

void QuatAttitudeModuleBase::Run()
{
	if (_parameter_update_sub.updated()) {
		parameter_update_s pupdate;
		_parameter_update_sub.copy(&pupdate);
		updateParams();
		parametersUpdated();
	}

	vehicle_angular_velocity_s angular_velocity;

	if (!_vehicle_angular_velocity_sub.update(&angular_velocity)) {
		return;
	}

	perf_begin(_loop_perf);

	const hrt_abstime now = angular_velocity.timestamp_sample;
	const float dt = math::constrain((now - _last_run) * 1e-6f, 0.000125f, 0.02f);
	_last_run = now;

	// state
	vehicle_attitude_s att;

	if (_vehicle_attitude_sub.update(&att)) {
		_q = Quatf(att.q);
		_have_attitude = true;
	}

	const Vector3f omega(angular_velocity.xyz);

	// reference
	vehicle_attitude_setpoint_s sp;

	if (_vehicle_attitude_setpoint_sub.update(&sp)) {
		updateReference(sp);
	}

	// mode
	_vehicle_control_mode_sub.update(&_vehicle_control_mode);

	if (_vehicle_status_sub.updated()) {
		vehicle_status_s status;

		if (_vehicle_status_sub.copy(&status)) {
			_rotary_wing = (status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING) && !status.is_vtol;
		}
	}

	const bool selected = (_common.sel.get() == _controller_id);
	const bool setpoint_fresh = _have_setpoint && (now - _sp_timestamp) < 500_ms;
	const bool run = selected && _rotary_wing && _have_attitude && setpoint_fresh
			 && _vehicle_control_mode.flag_control_attitude_enabled
			 && _vehicle_control_mode.flag_control_rates_enabled;

	if (!selected) {
		if (_was_selected) {
			// release the torque to mc_rate_control right away (it would otherwise wait for its watchdog)
			quat_att_control_status_s released{};
			released.controller = _controller_id;
			released.active = false;
			released.ref_time = -1.f;
			released.timestamp_sample = now;
			released.timestamp = hrt_absolute_time();
			_status_pub.publish(released);
			_was_selected = false;
			_ref_active = false;
		}

		perf_end(_loop_perf);
		return;
	}

	_was_selected = true;

	// reference actually used by the law: the setpoint stream, or the analytic reference
	Quatf q_d = _q_d;
	Vector3f omega_d = _omega_d;
	Vector3f omega_d_dot = _omega_d_dot;
	float ref_time = -1.f;

	if (_common.ref_mode.get() == 1 && _have_setpoint) {
		if (!_ref_active) {
			_ref_active = true;
			_ref_t0 = now;
			_ref_q0 = _q_d;
		}

		ref_time = (now - _ref_t0) * 1e-6f;
		analyticReference(ref_time, q_d, omega_d, omega_d_dot);
		const int mode = _common.ff_mode.get();

		if (mode < 1) { omega_d.setZero(); }

		if (mode < 2) { omega_d_dot.setZero(); }

	} else {
		_ref_active = false;
	}

	quat_att_control_status_s st{};
	st.controller = _controller_id;
	st.dt = dt;
	st.ff_mode = (uint8_t)_common.ff_mode.get();
	st.ref_time = ref_time;
	q_d.copyTo(st.q_d);
	omega_d.copyTo(st.omega_d);
	omega_d_dot.copyTo(st.omega_d_dot);

	if (run) {
		Vector3f tau_nm = computeTorqueNm(_q, omega, q_d, omega_d, omega_d_dot, st);

		// yaw has ~10x less authority than roll/pitch on the x500: component-wise
		// saturation of the yaw torque (SPEC Sec. 3 allows component-wise saturation;
		// it is reported through status.saturated)
		const float ty = _common.tau_max_y.get();

		if (ty > 0.f && fabsf(tau_nm(2)) > ty) {
			tau_nm(2) = (tau_nm(2) > 0.f) ? ty : -ty;
			st.saturated = true;
		}

		// N m -> normalized through the measured allocator mapping
		Vector3f tau_norm(tau_nm(0) / _common.trq_r.get(), tau_nm(1) / _common.trq_p.get(),
				  tau_nm(2) / _common.trq_y.get());

		tau_nm.copyTo(st.torque_nm);
		tau_norm.copyTo(st.torque_norm);
		st.active = true;
		publishTorqueThrust(tau_norm, _thrust_body, now);

	} else {
		st.active = false;
	}

	st.timestamp_sample = now;
	st.timestamp = hrt_absolute_time();
	_status_pub.publish(st);

	perf_end(_loop_perf);
}
