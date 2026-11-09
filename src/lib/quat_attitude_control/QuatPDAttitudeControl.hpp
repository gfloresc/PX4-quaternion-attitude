/****************************************************************************
 * Quaternion/geometric PD baseline (reference/controller_pd.py::ctrl_pd).
 *
 *   e_R = 1/2 vee(R_d^T R - R^T R_d),   e_O = Omega - R^T R_d Omega_d
 *   tau = -Kq e_R - Kw e_O + Omega x J Omega
 *
 * The Python baseline is regulation-only (R_d = I, Omega_d = 0).  For the
 * tracking scenario the same formulas are evaluated with R_d = R(Q_d) and
 * Omega_d from the setpoint, which is the standard geometric PD; no
 * feedforward of dOmega_d is added (the baseline has none).  Static, no state.
 ****************************************************************************/
#pragma once

#include "QuatLipschitzAttitudeControl.hpp"

namespace quat_ctrl
{

template<typename T>
struct PDGains {
	T Kq{1.0};
	T Kw{0.2};
	T tau_max{1.3};
};

template<typename T>
struct PDOutput {
	Vec3<T> tau;
	Vec3<T> tau_unsat;
	bool saturated{false};
	Vec3<T> e_R;
	Vec3<T> e_O;
};

template<typename T>
inline Vec3<T> vee(const Mat3<T> &S)
{
	return Vec3<T>(S(2, 1), S(0, 2), S(1, 0));
}

template<typename T>
inline PDOutput<T> pd_control(const Quat<T> &Q, const Vec3<T> &Omega,
			      const Quat<T> &Qd, const Vec3<T> &Omega_d,
			      const Mat3<T> &J, const PDGains<T> &g)
{
	PDOutput<T> out;
	const Mat3<T> R = rotation(Q);
	const Mat3<T> Rd = rotation(Qd);
	const Mat3<T> RdTR = Rd.transpose() * R;
	out.e_R = vee<T>((RdTR - RdTR.transpose()) * T(0.5));
	out.e_O = Omega - RdTR.transpose() * Omega_d;
	out.tau_unsat = out.e_R * (-g.Kq) - out.e_O * g.Kw + Omega.cross(J * Omega);
	out.tau = out.tau_unsat;

	if (g.tau_max > T(0)) {
		for (int i = 0; i < 3; i++) {
			if (out.tau(i) > g.tau_max) { out.tau(i) = g.tau_max; out.saturated = true; }

			if (out.tau(i) < -g.tau_max) { out.tau(i) = -g.tau_max; out.saturated = true; }
		}
	}

	return out;
}

} // namespace quat_ctrl
