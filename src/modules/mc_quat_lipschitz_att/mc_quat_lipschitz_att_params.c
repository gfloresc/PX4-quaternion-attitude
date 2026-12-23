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
 * @file mc_quat_lipschitz_att_params.c
 *
 * Parameters of the Lipschitz quaternion attitude controller (MC_QL_*) and the
 * common parameters of the quaternion attitude controller modules (MC_QA_*).
 * Defaults: x500 candidate gains of SPEC Sec. 6 and the x500 inertia / allocator
 * mapping measured in SITL (see report.md).
 */

/**
 * Nonlinear coupling gain k1
 *
 * Term -k1 diag(|Omega~|) q_e of the control law. Must satisfy the gain conditions beta_q, beta_omega > 0.
 *
 * @min 0.0
 * @max 10.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QL_K1, 0.05f);

/**
 * Restoring gain k3
 *
 * Term -k3 q_e of the control law [N m per unit quaternion vector]. Must satisfy beta_q > 0 and the barrier condition.
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QL_K3, 2.0f);

/**
 * Linear damping gain k4
 *
 * Term -k4 Omega~ of the control law [N m s/rad]. Must satisfy beta_omega > 0.
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QL_K4, 0.35f);

/**
 * Vanishing damping gain kappa
 *
 * Term -kappa Omega~ sqrt(1 - q0e) of the control law [N m s/rad].
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QL_KAPPA, 0.3f);

/**
 * Lyapunov cross-term constant b
 *
 * Only used to log V; it does not enter the control law.
 *
 * @min 0.0
 * @max 10.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QL_B, 0.05f);

/**
 * Component-wise torque saturation tau_max
 *
 * Each component of the torque is clipped to [-tau_max, tau_max] N m. 0 disables.
 *
 * @unit Nm
 * @min 0.0
 * @max 100.0
 * @decimal 3
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QL_TAU_MAX, 1.3f);

/**
 * Body inertia Jxx
 *
 * @unit kg m^2
 * @min 0.0
 * @decimal 6
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_JXX, 0.021667f);

/**
 * Body inertia Jyy
 *
 * @unit kg m^2
 * @min 0.0
 * @decimal 6
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_JYY, 0.021667f);

/**
 * Body inertia Jzz
 *
 * @unit kg m^2
 * @min 0.0
 * @decimal 6
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_JZZ, 0.040f);

/**
 * Allocator mapping, roll: N m per unit normalized torque
 *
 * Physical roll torque produced by vehicle_torque_setpoint.xyz[0] = 1 (linearized at hover),
 * measured from the control allocator effectiveness and the Gazebo motor model.
 *
 * @unit Nm
 * @min 0.001
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_TRQ_R, 3.3538f);

/**
 * Allocator mapping, pitch: N m per unit normalized torque
 *
 * @unit Nm
 * @min 0.001
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_TRQ_P, 5.4176f);

/**
 * Allocator mapping, yaw: N m per unit normalized torque
 *
 * @unit Nm
 * @min 0.001
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_TRQ_Y, 0.6725f);

/**
 * Feedforward mode of the quaternion attitude controllers
 *
 * Omega_d and dOmega_d/dt are obtained by filtered differentiation of the attitude
 * setpoint stream (vehicle_attitude_setpoint.q_d).
 *
 * @value 0 No feedforward (Omega_d = dOmega_d = 0)
 * @value 1 Omega_d from the setpoint derivative, dOmega_d = 0
 * @value 2 Omega_d and dOmega_d from the setpoint derivatives
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_INT32(MC_QA_FF_MODE, 2);

/**
 * Cutoff of the Omega_d differentiator filter
 *
 * First-order low-pass applied to the finite-difference desired body rate.
 *
 * @unit Hz
 * @min 1.0
 * @max 200.0
 * @decimal 1
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_WD_CUT, 20.0f);

/**
 * Cutoff of the dOmega_d/dt differentiator filter
 *
 * @unit Hz
 * @min 1.0
 * @max 200.0
 * @decimal 1
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_WDD_CUT, 20.0f);

/**
 * Maximum plausible desired body rate for the setpoint differentiator
 *
 * If two consecutive attitude setpoints differ by a rotation faster than this, the
 * change is treated as a step (not a velocity): Omega_d and dOmega_d are reset to zero
 * and the controller regulates towards the new setpoint.
 *
 * @unit rad/s
 * @min 0.5
 * @max 50.0
 * @decimal 2
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_WD_MAX, 6.0f);

/**
 * Yaw torque saturation of the quaternion attitude controllers
 *
 * Component-wise saturation of the yaw torque [N m] applied after the control law by all
 * three modules. The x500 yaw authority at hover is about 0.19 N m (one motor saturates),
 * ten times less than roll/pitch, while the laws are isotropic. 0 disables.
 *
 * @unit Nm
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_TAU_MAX_Y, 0.19f);

/**
 * Reference source of the quaternion attitude controllers
 *
 * 0: attitude setpoint stream (Omega_d by filtered differentiation, see MC_QA_FF_MODE).
 * 1: analytic tracking reference of the paper, yaw A sin(om t) then pitch A/2 sin(2 om t)
 * on top of the attitude setpoint at the instant the parameter is set, with the exact
 * Omega_d and dOmega_d/dt. The thrust is still taken from the attitude setpoint.
 *
 * @value 0 Setpoint stream
 * @value 1 Analytic reference
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_INT32(MC_QA_REF_MODE, 0);

/**
 * Analytic reference amplitude A
 *
 * @unit rad
 * @min 0.0
 * @max 3.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_REF_A, 1.5708f);

/**
 * Analytic reference angular frequency om
 *
 * @unit rad/s
 * @min 0.0
 * @max 10.0
 * @decimal 3
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QA_REF_OM, 1.6f);
