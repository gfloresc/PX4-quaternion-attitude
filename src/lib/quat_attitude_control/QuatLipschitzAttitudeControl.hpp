/****************************************************************************
 * Lipschitz quaternion attitude controller (Flores & Torres, regulation and tracking laws).
 *
 * Static full-state feedback: no observer, no integrator, no switching, no
 * memory between samples.  Header-only, templated on the scalar type so the
 * same code is unit-tested in float and double against
 * reference/reference/law_check.csv and compiled into the PX4 module
 * mc_quat_lipschitz_att.  Depends only on the PX4 matrix library.
 *
 * Conventions (SPEC Sec. 1): unit quaternions scalar-first (Hamilton),
 * Q = (q0, q), body-to-reference; Omega body rates [rad/s]; torques [N m].
 ****************************************************************************/
#pragma once

#include <matrix/math.hpp>
#include <cmath>

namespace quat_ctrl
{

template<typename T> using Vec3 = matrix::Vector3<T>;
template<typename T> using Mat3 = matrix::SquareMatrix<T, 3>;
template<typename T> using Quat = matrix::Quaternion<T>;

/* Hat map [v]x */
template<typename T>
inline Mat3<T> hat(const Vec3<T> &v)
{
	Mat3<T> m;
	m.setZero();
	m(0, 1) = -v(2); m(0, 2) =  v(1);
	m(1, 0) =  v(2); m(1, 2) = -v(0);
	m(2, 0) = -v(1); m(2, 1) =  v(0);
	return m;
}

/* Quaternion product (1): Q * P = (q0 p0 - q.p, q0 p + p0 q + q x p) */
template<typename T>
inline Quat<T> qprod(const Quat<T> &a, const Quat<T> &b)
{
	const Vec3<T> av(a(1), a(2), a(3)), bv(b(1), b(2), b(3));
	const Vec3<T> v = av * b(0) + bv * a(0) + av.cross(bv);
	return Quat<T>(a(0) * b(0) - av.dot(bv), v(0), v(1), v(2));
}

/* Inverse of a unit quaternion */
template<typename T>
inline Quat<T> qinv(const Quat<T> &q)
{
	return Quat<T>(q(0), -q(1), -q(2), -q(3));
}

/* Rotation matrix (6): R(Q) = I + 2 q0 [q]x + 2 [q]x^2 */
template<typename T>
inline Mat3<T> rotation(const Quat<T> &Q)
{
	const Vec3<T> q(Q(1), Q(2), Q(3));
	const Mat3<T> qx = hat(q);
	Mat3<T> R;
	R.setIdentity();
	return R + qx * (T(2) * Q(0)) + (qx * qx) * T(2);
}

template<typename T>
inline Vec3<T> vec(const Quat<T> &Q) { return Vec3<T>(Q(1), Q(2), Q(3)); }

/* Error coordinates (20), (25) */
template<typename T>
struct AttitudeError {
	Quat<T> Qe;          /* Q_d^{-1} * Q, normalised */
	Mat3<T> Re;          /* R(Q_e) */
	Vec3<T> omega_tilde; /* Omega - Re^T Omega_d */
	Vec3<T> omega_d_b;   /* Re^T Omega_d (desired rate seen in the body frame) */
};

/*
 * shortest_path = true flips Q_e so that q0e >= 0 (SPEC Sec. 1, the theorem's
 * hemisphere).  The open-loop law_check.csv was generated without the flip, so
 * the unit test passes false; the flight module passes true.
 */
template<typename T>
inline AttitudeError<T> attitude_error(const Quat<T> &Q, const Quat<T> &Qd,
				       const Vec3<T> &Omega, const Vec3<T> &Omega_d,
				       bool shortest_path = true)
{
	AttitudeError<T> e;
	e.Qe = qprod(qinv(Qd), Q);
	e.Qe.normalize();

	if (shortest_path && e.Qe(0) < T(0)) {
		e.Qe = -e.Qe;
	}

	e.Re = rotation(e.Qe);
	e.omega_d_b = e.Re.transpose() * Omega_d;
	e.omega_tilde = Omega - e.omega_d_b;
	return e;
}

template<typename T>
struct LipschitzGains {
	T k1{0.05};   /* nonlinear coupling   k1 diag(|Omega~|) qe */
	T kappa{0.3}; /* vanishing damping    kappa Omega~ sqrt(1-q0e) */
	T k3{2.0};    /* restoring            k3 qe */
	T k4{0.35};   /* linear damping       k4 Omega~ */
	T tau_max{1.3}; /* component-wise saturation [N m]; <= 0 disables */
	T b{0.05};    /* Lyapunov cross term, only used for V */
};

template<typename T>
struct LipschitzOutput {
	Vec3<T> tau;        /* control torque [N m], after saturation */
	Vec3<T> tau_unsat;  /* before saturation */
	bool saturated{false};
	AttitudeError<T> err;
	T V{0};             /* Lyapunov function */
};

/*
 * Tracking law.  Regulation is obtained with Qd = (1,0,0,0),
 * Omega_d = dOmega_d = 0 (then Q_e = Q, Omega~ = Omega and the feedforward
 * terms vanish identically).
 */
template<typename T>
inline LipschitzOutput<T> lipschitz_control(const Quat<T> &Q, const Vec3<T> &Omega,
		const Quat<T> &Qd, const Vec3<T> &Omega_d, const Vec3<T> &dOmega_d,
		const Mat3<T> &J, const LipschitzGains<T> &g, bool shortest_path = true)
{
	LipschitzOutput<T> out;
	out.err = attitude_error(Q, Qd, Omega, Omega_d, shortest_path);
	const AttitudeError<T> &e = out.err;
	const Vec3<T> qe = vec(e.Qe);
	const T q0e = e.Qe(0);
	const Vec3<T> &Ot = e.omega_tilde;
	const Vec3<T> JO = J * Omega;

	const Vec3<T> abs_Ot(std::fabs(Ot(0)), std::fabs(Ot(1)), std::fabs(Ot(2)));
	const Vec3<T> coupling(abs_Ot(0) * qe(0), abs_Ot(1) * qe(1), abs_Ot(2) * qe(2)); /* diag(|Omega~|) qe */
	const T one_minus_q0e = T(1) - q0e;
	const T root = (one_minus_q0e > T(0)) ? T(std::sqrt(one_minus_q0e)) : T(0);

	out.tau_unsat = Omega.cross(JO)                          /* gyroscopic */
			- J * (hat(Omega) * e.omega_d_b)          /* - J [Omega]x Re^T Omega_d */
			+ J * (e.Re.transpose() * dOmega_d)        /* + J Re^T dOmega_d */
			- coupling * g.k1                          /* nonlinear coupling */
			- Ot * (g.kappa * root)                    /* vanishing damping */
			- qe * g.k3                                /* restoring */
			- Ot * g.k4;                               /* linear damping */

	out.tau = out.tau_unsat;
	out.saturated = false;

	if (g.tau_max > T(0)) {
		for (int i = 0; i < 3; i++) {
			if (out.tau(i) > g.tau_max) { out.tau(i) = g.tau_max; out.saturated = true; }

			if (out.tau(i) < -g.tau_max) { out.tau(i) = -g.tau_max; out.saturated = true; }
		}
	}

	/* V = 2 k3 (1 - q0e) + 1/2 Omega~^T J Omega~ + b qe^T J Omega~ */
	const Vec3<T> JOt = J * Ot;
	out.V = T(2) * g.k3 * (T(1) - q0e) + T(0.5) * Ot.dot(JOt) + g.b * qe.dot(JOt);
	return out;
}

} // namespace quat_ctrl
