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
 * @file mc_quat_ftsmc_att_params.c
 *
 * Parameters of the quaternion fixed-time sliding-mode baseline (MC_QSM_*).
 * Sliding surface S = Omega~ + a1 sig(q_e)^p + a2 sig(q_e)^q,
 * reaching law -ups S/|S| - b1 sig(S)^p1 - b2 sig(S)^q1.
 * Defaults are the x500 tuning of report.md (S2 at 90 deg: same settling time as the
 * proposed controller within the same torque budget).
 */

/**
 * QFTSMC sliding-surface gain alpha1
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_A1, 3.0f);

/**
 * QFTSMC sliding-surface gain alpha2
 *
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_A2, 1.5f);

/**
 * QFTSMC sliding-surface exponent p (< 1)
 *
 * @min 0.1
 * @max 1.0
 * @decimal 3
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_P, 0.6f);

/**
 * QFTSMC sliding-surface exponent q (> 1)
 *
 * @min 1.0
 * @max 3.0
 * @decimal 3
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_Q, 1.4f);

/**
 * QFTSMC reaching gain beta1
 *
 * @unit Nm
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_B1, 0.2f);

/**
 * QFTSMC reaching gain beta2
 *
 * @unit Nm
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_B2, 0.08f);

/**
 * QFTSMC reaching exponent p1 (< 1)
 *
 * @min 0.1
 * @max 1.0
 * @decimal 3
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_P1, 0.5f);

/**
 * QFTSMC reaching exponent q1 (> 1)
 *
 * @min 1.0
 * @max 3.0
 * @decimal 3
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_Q1, 1.5f);

/**
 * QFTSMC switching gain upsilon
 *
 * Amplitude of the discontinuous term -upsilon S/|S| [N m].
 *
 * @unit Nm
 * @min 0.0
 * @max 100.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_UPS, 0.15f);

/**
 * QFTSMC boundary layer phi
 *
 * 0 keeps the raw sign function (the baseline as specified). phi > 0 replaces S/|S| by
 * S/max(|S|, phi): the boundary-layer variant, reported as an extra row.
 *
 * @min 0.0
 * @max 10.0
 * @decimal 4
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_PHI, 0.0f);

/**
 * QFTSMC component-wise torque saturation
 *
 * @unit Nm
 * @min 0.0
 * @max 100.0
 * @decimal 3
 * @group Quaternion Attitude Control
 */
PARAM_DEFINE_FLOAT(MC_QSM_TAU_MAX, 1.3f);
