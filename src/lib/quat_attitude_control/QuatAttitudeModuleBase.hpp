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
 * @file QuatAttitudeModuleBase.hpp
 *
 * Common PX4 wrapper for the quaternion attitude controllers that replace the
 * mc_att_control + mc_rate_control cascade (selected with MC_ATT_CTRL_SEL).
 *
 * The wrapper owns everything that is *not* the control law:
 *  - subscriptions: vehicle_attitude, vehicle_angular_velocity (callback),
 *    vehicle_attitude_setpoint, vehicle_control_mode, vehicle_status
 *  - the reference generator: Omega_d and dOmega_d/dt from the attitude
 *    setpoint stream by filtered differentiation (MC_QA_FF_MODE, MC_QA_WD_CUT,
 *    MC_QA_WDD_CUT).  This is the only stateful part and it belongs to the
 *    reference, not to the law.
 *  - conversion of the physical torque [N m] to the normalized
 *    vehicle_torque_setpoint through the measured allocator mapping
 *    (MC_QA_TRQ_R/P/Y, N m per unit normalized torque)
 *  - thrust pass-through (vehicle_attitude_setpoint.thrust_body ->
 *    vehicle_thrust_setpoint) and the quat_att_control_status log topic.
 *
 * Derived modules implement computeTorqueNm() with their core header.
 */

#pragma once

#include <lib/mathlib/math/filter/AlphaFilter.hpp>
#include <lib/matrix/matrix/math.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/quat_att_control_status.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_attitude_setpoint.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>
#include <uORB/topics/vehicle_torque_setpoint.h>

using namespace time_literals;

class QuatAttitudeModuleBase : public ModuleParams, public px4::WorkItem
{
public:
	QuatAttitudeModuleBase(const char *name, uint8_t controller_id);
	~QuatAttitudeModuleBase() override;

	bool init();

protected:
	/**
	 * Control law.  All inputs in SPEC conventions: scalar-first unit quaternions,
	 * body rates [rad/s], Omega_d and dOmega_d in the desired body frame.
	 * Must fill status.q_e, omega_tilde, torque_unsat_nm, saturated (+ lyapunov /
	 * sliding where applicable) and return the saturated torque in N m.
	 */
	virtual matrix::Vector3f computeTorqueNm(const matrix::Quatf &q, const matrix::Vector3f &omega,
			const matrix::Quatf &q_d, const matrix::Vector3f &omega_d, const matrix::Vector3f &omega_d_dot,
			quat_att_control_status_s &status) = 0;

	/** called after a parameter update; derived classes refresh their gains */
	virtual void updateControllerParams() = 0;

	/** body inertia (MC_QA_JXX/JYY/JZZ) */
	matrix::SquareMatrix<float, 3> _J;

	void Run() override;

private:
	void parametersUpdated();
	void updateReference(const vehicle_attitude_setpoint_s &sp);
	void analyticReference(float t, matrix::Quatf &q_d, matrix::Vector3f &omega_d, matrix::Vector3f &omega_d_dot) const;
	void publishTorqueThrust(const matrix::Vector3f &torque_norm, const matrix::Vector3f &thrust_body,
				 const hrt_abstime &timestamp_sample);

	const uint8_t _controller_id;

	uORB::SubscriptionCallbackWorkItem _vehicle_angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};
	uORB::Subscription _vehicle_attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _vehicle_attitude_setpoint_sub{ORB_ID(vehicle_attitude_setpoint)};
	uORB::Subscription _vehicle_control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _vehicle_status_sub{ORB_ID(vehicle_status)};
	// no interval: MC_ATT_CTRL_SEL changes must take effect immediately (controller hand-over)
	uORB::Subscription _parameter_update_sub{ORB_ID(parameter_update)};

	uORB::Publication<vehicle_torque_setpoint_s> _vehicle_torque_setpoint_pub{ORB_ID(vehicle_torque_setpoint)};
	uORB::Publication<vehicle_thrust_setpoint_s> _vehicle_thrust_setpoint_pub{ORB_ID(vehicle_thrust_setpoint)};
	uORB::Publication<quat_att_control_status_s> _status_pub{ORB_ID(quat_att_control_status)};

	vehicle_control_mode_s _vehicle_control_mode{};
	bool _rotary_wing{true};
	bool _was_selected{false};

	// latest attitude estimate
	matrix::Quatf _q{};
	bool _have_attitude{false};

	// reference (desired attitude, desired body rate and acceleration, thrust)
	matrix::Quatf _q_d{};
	matrix::Vector3f _thrust_body{};
	hrt_abstime _sp_timestamp{0};
	hrt_abstime _sp_prev_timestamp{0};
	matrix::Quatf _q_d_prev{};
	bool _have_setpoint{false};
	matrix::Vector3f _omega_d{};
	matrix::Vector3f _omega_d_dot{};
	matrix::Vector3f _omega_d_prev_filt{};
	AlphaFilter<matrix::Vector3f> _omega_d_filter;
	AlphaFilter<matrix::Vector3f> _omega_d_dot_filter;

	// analytic reference (MC_QA_REF_MODE = 1): start instant and the attitude setpoint at the start
	bool _ref_active{false};
	hrt_abstime _ref_t0{0};
	matrix::Quatf _ref_q0{};

	hrt_abstime _last_run{0};
	perf_counter_t _loop_perf;

	// Common parameters: a child ModuleParams so that derived modules can use
	// DEFINE_PARAMETERS for their own gains.
	class CommonParams : public ModuleParams
	{
	public:
		explicit CommonParams(ModuleParams *parent) : ModuleParams(parent) {}
		DEFINE_PARAMETERS(
			(ParamInt<px4::params::MC_ATT_CTRL_SEL>) sel,
			(ParamFloat<px4::params::MC_QA_JXX>) jxx,
			(ParamFloat<px4::params::MC_QA_JYY>) jyy,
			(ParamFloat<px4::params::MC_QA_JZZ>) jzz,
			(ParamFloat<px4::params::MC_QA_TRQ_R>) trq_r,
			(ParamFloat<px4::params::MC_QA_TRQ_P>) trq_p,
			(ParamFloat<px4::params::MC_QA_TRQ_Y>) trq_y,
			(ParamInt<px4::params::MC_QA_FF_MODE>) ff_mode,
			(ParamFloat<px4::params::MC_QA_WD_CUT>) wd_cut,
			(ParamFloat<px4::params::MC_QA_WDD_CUT>) wdd_cut,
			(ParamFloat<px4::params::MC_QA_WD_MAX>) wd_max,
			(ParamFloat<px4::params::MC_QA_TAU_MAX_Y>) tau_max_y,
			(ParamInt<px4::params::MC_QA_REF_MODE>) ref_mode,
			(ParamFloat<px4::params::MC_QA_REF_A>) ref_a,
			(ParamFloat<px4::params::MC_QA_REF_OM>) ref_om
		)
	} _common{this};
};
