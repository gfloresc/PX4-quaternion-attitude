/****************************************************************************
 * Quaternion fixed-time sliding-mode baseline, raw version
 * (reference/controller_qftsmc_raw.py::ctrl_reg_qftsmc).
 *
 *   S   = Omega~ + a1 sig(qe)^p + a2 sig(qe)^q
 *   D   = diag(a1 p |qe|^(p-1) + a2 q |qe|^(q-1))
 *   tau = Omega x J Omega - upsilon S/|S| - 1/2 J D (q0e I + [qe]x) Omega~
 *         - b1 sig(S)^p1 - b2 sig(S)^q1
 *
 * Deliberately *raw*: no boundary layer, no regularisation of |qe|^(p-1)
 * (singular at qe_i = 0, p < 1) -- the Python baseline is identical and the
 * SPEC asks for it to be kept as is.  A boundary-layer variant is provided as
 * an option (phi > 0 replaces S/|S| by S/max(|S|, phi)); it is an *extra* row
 * in the tables, never a replacement.  Regulation in the Python baseline
 * (Q_e = Q, Omega~ = Omega); the tracking scenario substitutes the error
 * coordinates (20), (25).  Static, no state.
 ****************************************************************************/
#pragma once

#include "QuatLipschitzAttitudeControl.hpp"

namespace quat_ctrl
{

template<typename T>
struct FTSMCGains {
	T alpha1{4.0};
	T alpha2{1.5};
	T p{0.6};
	T q{1.4};
	T beta1{8.0};
	T beta2{4.0};
	T p1{0.5};
	T q1{1.5};
	T upsilon{8.0};
	T phi{0.0};     /* boundary layer; 0 = raw sign */
	T tau_max{1.3};
};

template<typename T>
struct FTSMCOutput {
	Vec3<T> tau;
	Vec3<T> tau_unsat;
	bool saturated{false};
	Vec3<T> S;
	AttitudeError<T> err;
};

template<typename T>
inline T sig_pow(T x, T power)
{
	const T a = std::pow(std::fabs(x), power);
	return x > T(0) ? a : (x < T(0) ? -a : T(0));
}

template<typename T>
inline FTSMCOutput<T> ftsmc_control(const Quat<T> &Q, const Vec3<T> &Omega,
				    const Quat<T> &Qd, const Vec3<T> &Omega_d,
				    const Mat3<T> &J, const FTSMCGains<T> &g, bool shortest_path = true)
{
	FTSMCOutput<T> out;
	out.err = attitude_error(Q, Qd, Omega, Omega_d, shortest_path);
	const Vec3<T> qe = vec(out.err.Qe);
	const T q0e = out.err.Qe(0);
	const Vec3<T> &Ot = out.err.omega_tilde;

	Vec3<T> S, dvec;

	for (int i = 0; i < 3; i++) {
		S(i) = Ot(i) + g.alpha1 * sig_pow(qe(i), g.p) + g.alpha2 * sig_pow(qe(i), g.q);
		const T a = std::fabs(qe(i));
		dvec(i) = g.alpha1 * g.p * std::pow(a, g.p - T(1)) + g.alpha2 * g.q * std::pow(a, g.q - T(1));
	}

	out.S = S;
	Mat3<T> I3;
	I3.setIdentity();
	const Vec3<T> kin = (I3 * q0e + hat(qe)) * Ot;
	const Vec3<T> Dkin(dvec(0) * kin(0), dvec(1) * kin(1), dvec(2) * kin(2));

	const T Sn = S.norm();
	Vec3<T> sgnS;
	sgnS.setZero();

	if (g.phi > T(0)) {
		if (Sn > T(0)) { sgnS = S / ((Sn > g.phi) ? Sn : g.phi); }

	} else if (Sn > T(0)) {
		sgnS = S / Sn;
	}

	Vec3<T> reach;

	for (int i = 0; i < 3; i++) {
		reach(i) = g.beta1 * sig_pow(S(i), g.p1) + g.beta2 * sig_pow(S(i), g.q1);
	}

	out.tau_unsat = Omega.cross(J * Omega) - sgnS * g.upsilon - (J * Dkin) * T(0.5) - reach;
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
