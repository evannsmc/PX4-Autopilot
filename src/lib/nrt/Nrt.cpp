/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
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
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 * LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file Nrt.cpp
 *
 * An attitude error d in the body frame obeys d' = -w x d + dw, so the sensitivity to the input needs three columns for
 * BodyRates. Torques add the columns of the initial body rates. The other sensitivities have a closed form:
 *   - initial position and velocity: I and T * I
 *   - initial attitude: it turns the predicted thrust path rigidly about the initial position
 */

#include "Nrt.hpp"

#include <mathlib/mathlib.h>

using matrix::Vector3f;

namespace nrt
{

namespace
{

static constexpr int MAX_COLUMNS = 6;   // inputs 1 to 3, then the initial body rates

struct Flow {                           // the part of the prediction that is a differential equation
	float q[4];
	float w[3];
	float dq[MAX_COLUMNS][3];           // attitude error
	float dw[MAX_COLUMNS][3];           // error of the body rates
};

struct Rate {
	Flow x;
	float b[3];                         // thrust axis of the body in NED
	float db[MAX_COLUMNS][3];           // and its derivatives
};

template<int N, bool TORQUES>
inline void rates(const Params &par, const float c[3], const float torque_acc[3], const float inv_inertia[3],
		  const Flow &s, Rate &k)
{
	const float q0 = s.q[0], q1 = s.q[1], q2 = s.q[2], q3 = s.q[3];
	const float wx = s.w[0], wy = s.w[1], wz = s.w[2];
	const float damping_yaw = par.dampingOf(2);

	k.x.q[0] = .5f * (-q1 * wx - q2 * wy - q3 * wz);
	k.x.q[1] = .5f * (q0 * wx + q2 * wz - q3 * wy);
	k.x.q[2] = .5f * (q0 * wy - q1 * wz + q3 * wx);
	k.x.q[3] = .5f * (q0 * wz + q1 * wy - q2 * wx);

	const float x0 = 1.f - 2.f * (q2 * q2 + q3 * q3), x1 = 2.f * (q1 * q2 + q0 * q3), x2 = 2.f * (q1 * q3 - q0 * q2);
	const float y0 = 2.f * (q1 * q2 - q0 * q3), y1 = 1.f - 2.f * (q1 * q1 + q3 * q3), y2 = 2.f * (q2 * q3 + q0 * q1);
	k.b[0] = 2.f * (q1 * q3 + q0 * q2);
	k.b[1] = 2.f * (q2 * q3 - q0 * q1);
	k.b[2] = 1.f - 2.f * (q1 * q1 + q2 * q2);

	if (TORQUES) {
		k.x.w[0] = torque_acc[0] - c[0] * wy * wz - par.damping * wx;
		k.x.w[1] = torque_acc[1] - c[1] * wz * wx - par.damping * wy;
		k.x.w[2] = torque_acc[2] - c[2] * wx * wy - damping_yaw * wz;
	}

	for (int j = 0; j < N; j++) {
		const float *d = s.dq[j];
		const float *e = s.dw[j];

		k.x.dq[j][0] = e[0] - (wy * d[2] - wz * d[1]);
		k.x.dq[j][1] = e[1] - (wz * d[0] - wx * d[2]);
		k.x.dq[j][2] = e[2] - (wx * d[1] - wy * d[0]);

		k.db[j][0] = x0 * d[1] - y0 * d[0];
		k.db[j][1] = x1 * d[1] - y1 * d[0];
		k.db[j][2] = x2 * d[1] - y2 * d[0];

		if (TORQUES) {
			k.x.dw[j][0] = -c[0] * (e[1] * wz + wy * e[2]) - par.damping * e[0];
			k.x.dw[j][1] = -c[1] * (e[2] * wx + wz * e[0]) - par.damping * e[1];
			k.x.dw[j][2] = -c[2] * (e[0] * wy + wx * e[1]) - damping_yaw * e[2];

			if (j < 3) { k.x.dw[j][j] += inv_inertia[j]; }
		}
	}
}

template<int N, bool TORQUES>
inline void advance(const Flow &s, float h, const Flow &k, Flow &out)
{
	for (int i = 0; i < 4; i++) { out.q[i] = s.q[i] + h * k.q[i]; }

	for (int i = 0; i < 3; i++) { out.w[i] = TORQUES ? s.w[i] + h * k.w[i] : s.w[i]; }

	for (int j = 0; j < N; j++) {
		for (int i = 0; i < 3; i++) {
			out.dq[j][i] = s.dq[j][i] + h * k.dq[j][i];
			out.dw[j][i] = TORQUES ? s.dw[j][i] + h * k.dw[j][i] : s.dw[j][i];
		}
	}
}

/** Integrates the thrust axis twice over T: s = int int b, and ds likewise. */
template<int N, bool TORQUES>
void integrate(const Params &par, const Vector4f &u, float T, int steps, Flow &x, float s[3], float ds[MAX_COLUMNS][3])
{
	const Vector3f &J = par.inertia;
	const float c[3] = {(J(2) - J(1)) / J(0), (J(0) - J(2)) / J(1), (J(1) - J(0)) / J(2)};
	const float inv_inertia[3] = {1.f / J(0), 1.f / J(1), 1.f / J(2)};
	const float torque_acc[3] = {u(1) *inv_inertia[0], u(2) *inv_inertia[1], u(3) *inv_inertia[2]};
	const float h = T / steps;

	float sv[3] {};
	float dsv[MAX_COLUMNS][3] {};
	Rate k1, k2, k3, k4;
	Flow m;

	for (int n = 0; n < steps; n++) {
		rates<N, TORQUES>(par, c, torque_acc, inv_inertia, x, k1);
		advance<N, TORQUES>(x, h / 2.f, k1.x, m);
		rates<N, TORQUES>(par, c, torque_acc, inv_inertia, m, k2);
		advance<N, TORQUES>(x, h / 2.f, k2.x, m);
		rates<N, TORQUES>(par, c, torque_acc, inv_inertia, m, k3);
		advance<N, TORQUES>(x, h, k3.x, m);
		rates<N, TORQUES>(par, c, torque_acc, inv_inertia, m, k4);

		const float h6 = h / 6.f;
		const float hh6 = h * h6;

		for (int i = 0; i < 3; i++) {
			s[i] += h * sv[i] + hh6 * (k1.b[i] + k2.b[i] + k3.b[i]);
			sv[i] += h6 * (k1.b[i] + 2.f * (k2.b[i] + k3.b[i]) + k4.b[i]);

			if (TORQUES) { x.w[i] += h6 * (k1.x.w[i] + 2.f * (k2.x.w[i] + k3.x.w[i]) + k4.x.w[i]); }
		}

		float norm2 = 0.f;

		for (int i = 0; i < 4; i++) {
			x.q[i] += h6 * (k1.x.q[i] + 2.f * (k2.x.q[i] + k3.x.q[i]) + k4.x.q[i]);
			norm2 += x.q[i] * x.q[i];
		}

		const float inv_norm = 1.f / sqrtf(norm2);

		for (int i = 0; i < 4; i++) { x.q[i] *= inv_norm; }

		for (int j = 0; j < N; j++) {
			for (int i = 0; i < 3; i++) {
				ds[j][i] += h * dsv[j][i] + hh6 * (k1.db[j][i] + k2.db[j][i] + k3.db[j][i]);
				dsv[j][i] += h6 * (k1.db[j][i] + 2.f * (k2.db[j][i] + k3.db[j][i]) + k4.db[j][i]);
				x.dq[j][i] += h6 * (k1.x.dq[j][i] + 2.f * (k2.x.dq[j][i] + k3.x.dq[j][i]) + k4.x.dq[j][i]);

				if (TORQUES) {
					x.dw[j][i] += h6 * (k1.x.dw[j][i] + 2.f * (k2.x.dw[j][i] + k3.x.dw[j][i]) + k4.x.dw[j][i]);
				}
			}
		}
	}
}

float normInf(const matrix::SquareMatrix<float, 4> &m)
{
	float largest = 0.f;

	for (int i = 0; i < 4; i++) {
		largest = math::max(largest, fabsf(m(i, 0)) + fabsf(m(i, 1)) + fabsf(m(i, 2)) + fabsf(m(i, 3)));
	}

	return largest;
}

/**
 * Gauss-Jordan with row pivoting. matrix::inv() swaps rows only if a pivot is below FLT_EPSILON. G_u(0, 0) is small but
 * larger than that close to hover, which costs several digits.
 */
bool invert(matrix::SquareMatrix<float, 4> a, matrix::SquareMatrix<float, 4> &out)
{
	out.setIdentity();

	for (int c = 0; c < 4; c++) {
		int pivot = c;

		for (int r = c + 1; r < 4; r++) {
			if (fabsf(a(r, c)) > fabsf(a(pivot, c))) { pivot = r; }
		}

		if (!(fabsf(a(pivot, c)) > 1e-9f)) { return false; }

		if (pivot != c) {
			a.swapRows(pivot, c);
			out.swapRows(pivot, c);
		}

		const float scale = 1.f / a(c, c);

		for (int i = 0; i < 4; i++) {
			a(c, i) *= scale;
			out(c, i) *= scale;
		}

		for (int r = 0; r < 4; r++) {
			const float factor = a(r, c);

			if (r != c) {
				for (int i = 0; i < 4; i++) {
					a(r, i) -= factor * a(c, i);
					out(r, i) -= factor * out(c, i);
				}
			}
		}
	}

	return true;
}

} // namespace

bool linearize(Input input, const Params &par, const State &x, const Vector4f &u, float T, int rk4_steps,
	       Linearization &out)
{
	const bool torques = input == Input::Torques;
	const int columns = torques ? 6 : 3;

	Flow end{};
	float s[3] {};
	float ds[MAX_COLUMNS][3] {};

	for (int i = 0; i < 4; i++) { end.q[i] = x.q(i); }

	for (int i = 0; i < 3; i++) {
		end.w[i] = torques ? x.w(i) : u(1 + i);
		end.dw[torques ? 3 + i : i][i] = 1.f;
	}

	if (torques) {
		integrate<6, true>(par, u, T, rk4_steps, end, s, ds);

	} else {
		integrate<3, false>(par, u, T, rk4_steps, end, s, ds);
	}

	const matrix::Dcmf R0(x.q);
	out.x = x;
	out.u = u;
	out.T = T;
	out.lift = R0.transpose() * Vector3f(s);
	out.turn = x.q.inversed() * matrix::Quatf(end.q[0], end.q[1], end.q[2], end.q[3]);
	out.lift_in.setZero();
	out.turn_in.setZero();

	for (int j = 0; j < columns; j++) {
		const Vector3f column = R0.transpose() * Vector3f(ds[j]);

		for (int i = 0; i < 3; i++) { out.lift_in(i, j) = column(i); out.turn_in(i, j) = end.dq[j][i]; }
	}

	const matrix::Dcmf RT(matrix::Quatf(end.q[0], end.q[1], end.q[2], end.q[3]));
	const float cos2_pitch = RT(0, 0) * RT(0, 0) + RT(1, 0) * RT(1, 0);

	if (!(cos2_pitch > 1e-3f)) { return false; }   // yaw undefined, or not finite

	const Vector3f yaw_row(0.f, RT(2, 1) / cos2_pitch, RT(2, 2) / cos2_pitch);   // d yaw / d attitude error at T
	const Vector3f yaw_row0 = R0.transpose() * (RT * yaw_row);                   // carried back to the start
	const float acc = -u(0) / par.mass;
	const Vector3f path = Vector3f(s) * acc;

	out.yw.setZero();

	for (int i = 0; i < 3; i++) {
		out.y(i) = x.p(i) + T * x.v(i) + path(i) + (i == 2 ? .5f * T * T * par.gravity : 0.f);
		out.gu(i, 0) = -s[i] / par.mass;
	}

	out.y(3) = atan2f(RT(1, 0), RT(0, 0));
	out.gu(3, 0) = 0.f;

	for (int j = 0; j < 3; j++) {
		const Vector3f turned = Vector3f(R0(0, j), R0(1, j), R0(2, j)).cross(path);

		for (int i = 0; i < 3; i++) { out.yq(i, j) = turned(i); }

		out.yq(3, j) = yaw_row0(j);
	}

	for (int j = 0; j < columns; j++) {
		float column[4];

		for (int i = 0; i < 3; i++) { column[i] = acc * ds[j][i]; }

		column[3] = yaw_row(1) * end.dq[j][1] + yaw_row(2) * end.dq[j][2];

		for (int i = 0; i < 4; i++) {
			if (j < 3) { out.gu(i, 1 + j) = column[i]; } else { out.yw(i, j - 3) = column[i]; }
		}
	}

	if (!invert(out.gu, out.gu_inv)) { return false; }

	out.cond = normInf(out.gu) * normInf(out.gu_inv);
	return PX4_ISFINITE(out.cond);
}

Vector4f newton(const Linearization &lin, const State &x, const Vector4f &u, const Vector4f &target)
{
	const Vector3f dp = x.p - lin.x.p;
	const Vector3f dv = x.v - lin.x.v;
	const matrix::Quatf dq = lin.x.q.inversed() * x.q;
	const Vector3f attitude = Vector3f(dq(1), dq(2), dq(3)) * (dq(0) < 0.f ? -2.f : 2.f);

	const Vector4f moved(lin.yq * attitude + lin.yw * (x.w - lin.x.w));
	Vector4f e = target - lin.y - moved;

	for (int i = 0; i < 3; i++) { e(i) -= dp(i) + lin.T * dv(i); }

	e(3) = matrix::wrap_pi(e(3));
	return Vector4f(lin.gu_inv * e) - (u - lin.u);      // the change of the input enters through G_u^-1 G_u = I
}

Vector4f newtonInHeadingFrame(const Linearization &lin, const State &x, const Vector4f &u, const Vector4f &target)
{
	const float yaw = matrix::Eulerf(x.q).psi() - matrix::Eulerf(lin.x.q).psi();
	const matrix::Quatf back(matrix::Eulerf(0.f, 0.f, -yaw));
	State turned = x;
	turned.p = back.rotateVector(x.p);
	turned.v = back.rotateVector(x.v);
	turned.q = back * x.q;
	const Vector3f position = back.rotateVector(Vector3f(target(0), target(1), target(2)));
	Vector4f turned_target;

	for (int i = 0; i < 3; i++) { turned_target(i) = position(i); }

	turned_target(3) = target(3) - yaw;      // newton() wraps the difference
	return newton(lin, turned, u, turned_target);
}

bool linearizeInBodyFrame(Input input, const Params &par, const State &x, const Vector4f &u, float T, int rk4_steps, Linearization &out)
{
	linearize(input, par, x, u, T, rk4_steps, out);      // false only says that G_u cannot be inverted
	return out.lift.isAllFinite() && out.turn.isAllFinite() && out.lift_in.isAllFinite() && out.turn_in.isAllFinite();
}

bool newtonInBodyFrame(const Params &par, const Linearization &lin, const State &x, const Vector4f &u, const Vector4f &target, Vector4f &out)
{
	static constexpr float MIN_VERTICAL = .2f;
	Vector3f lift = lin.lift;
	Vector3f rotation;

	for (int i = 0; i < 3; i++) {
		for (int j = 0; j < 3; j++) {
			const float d_input = u(1 + j) - lin.u(1 + j);
			const float d_rate = x.w(j) - lin.x.w(j);
			lift(i) += lin.lift_in(i, j) * d_input + lin.lift_in(i, 3 + j) * d_rate;
			rotation(i) += lin.turn_in(i, j) * d_input + lin.turn_in(i, 3 + j) * d_rate;
		}
	}

	const float acc = u(0) / par.mass;
	const matrix::Dcmf R(x.q);
	const Vector3f path = R * lift * -acc;
	const matrix::Quatf end = x.q * lin.turn * matrix::Quatf(matrix::AxisAnglef(rotation));
	const matrix::Dcmf RT(end);
	Vector4f e;
	matrix::SquareMatrix<float, 4> gu;

	for (int i = 0; i < 3; i++) {
		e(i) = target(i) - x.p(i) - lin.T * x.v(i) - path(i) - (i == 2 ? .5f * lin.T * lin.T * par.gravity : 0.f);
		gu(i, 0) = path(i) / u(0);

		for (int j = 0; j < 3; j++) {
			for (int k = 0; k < 3; k++) { gu(i, 1 + j) -= acc * R(i, k) * lin.lift_in(k, j); }
		}
	}

	const float cos2_pitch = RT(0, 0) * RT(0, 0) + RT(1, 0) * RT(1, 0);

	if (RT(2, 2) > MIN_VERTICAL) {     // implies cos2_pitch > 0.04
		e(3) = matrix::wrap_pi(target(3) - atan2f(RT(1, 0), RT(0, 0)));

		for (int j = 0; j < 3; j++) { gu(3, 1 + j) = (RT(2, 1) * lin.turn_in(1, j) + RT(2, 2) * lin.turn_in(2, j)) / cos2_pitch; }

	} else {
		e(3) = -u(3);
		gu(3, 3) = 1.f;
	}

	matrix::SquareMatrix<float, 4> inverse;

	if (!(u(0) > 0.f) || !invert(gu, inverse)) { return false; }

	out = inverse * e;
	return PX4_ISFINITE(out.norm_squared());
}

// Rotation over T in the body frame, with the rates (BodyRates) or with the torques against the damping (Torques)
static Vector3f predictedRotation(Input input, const Params &par, const State &x, const Vector4f &u, float T)
{
	const Vector3f in(u(1), u(2), u(3));

	if (input == Input::BodyRates) { return in * T; }

	Vector3f out;

	for (int i = 0; i < 3; i++) {
		const float damping = par.dampingOf(i);
		const float d = damping * T;
		const float from_rate = d > 1e-2f ? -expm1f(-d) / damping : T;
		const float from_torque = d > 1e-2f ? (T - from_rate) / damping : .5f * T * T;
		out(i) = x.w(i) * from_rate + in(i) / par.inertia(i) * from_torque;
	}

	return out;
}

float distance2(Input input, const Params &par, const Linearization &lin, const State &x, const Vector4f &u)
{
	const Vector3f down(0.f, 0.f, 1.f);
	// Seen in the frame of each heading, so that a turn about the vertical does not count
	const Vector3f axis = matrix::Quatf(matrix::Eulerf(0.f, 0.f, -matrix::Eulerf(x.q).psi())).rotateVector(x.q.rotateVector(down));
	const Vector3f axis_lin = matrix::Quatf(matrix::Eulerf(0.f, 0.f, -matrix::Eulerf(lin.x.q).psi())).rotateVector(lin.x.q.rotateVector(down));
	const float tilt = atan2f(axis.cross(axis_lin).norm(), axis.dot(axis_lin));
	const Vector3f rotation = predictedRotation(input, par, x, u, lin.T) - predictedRotation(input, par, lin.x, lin.u, lin.T);
	const float thrust = (u(0) - lin.u(0)) / (par.mass * par.gravity);
	return tilt * tilt + rotation.norm_squared() + thrust * thrust;
}

Vector4f step(const Vector4f &u, const Vector4f &direction, const Vector4f &alpha, float dt)
{
	Vector4f out;

	for (int i = 0; i < 4; i++) { out(i) = u(i) - expm1f(-alpha(i) * dt) * direction(i); }

	return out;
}

Vector4f step(const Vector4f &u, const Vector4f &direction, const matrix::SquareMatrix<float, 4> &alpha, float dt)
{
	// (I - exp(-A dt)) d from the series, over parts short enough that ten terms are exact in float
	float size = 0.f;

	for (int i = 0; i < 4; i++) { for (int j = 0; j < 4; j++) { size += alpha(i, j) * alpha(i, j); } }

	const int parts = math::constrain(static_cast<int>(ceilf(sqrtf(size) * dt)), 1, 50);
	Vector4f left = direction;     // what remains of the error

	for (int k = 0; k < parts; k++) {
		Vector4f term = left;

		for (int n = 1; n <= 10; n++) {
			term = Vector4f(alpha * term) * (-dt / parts / n);
			left += term;
		}
	}

	return u + direction - left;
}

void DisturbanceObserver::update(const Params &par, const State &x, float thrust, float bandwidth, float dt)
{
	const Vector3f model = Vector3f(0.f, 0.f, par.gravity) + x.q.rotateVector(Vector3f(0.f, 0.f, -thrust / par.mass));
	const Vector3f error = x.v - _v;
	_v += (model + _d + error * (2.f * bandwidth)) * dt;
	_d += error * (bandwidth * bandwidth * dt);
}

bool Mixer::configure(const float pos_x[4], const float pos_y[4], const float yaw_arm[4], float min, float max)
{
	for (int i = 0; i < 4; i++) {
		_mix(0, i) = 1.f;
		_mix(1, i) = -pos_y[i];
		_mix(2, i) = pos_x[i];
		_mix(3, i) = yaw_arm[i];
	}

	_min = min;
	_max = max;
	return min < max && invert(_mix, _unmix);
}

Vector4f Mixer::limit(const Vector4f &wrench) const
{
	Vector4f base;
	Vector4f yaw;
	float top = 1.f;        // largest share of the yaw torque that every rotor allows
	float bottom = 0.f;
	bool feasible = true;

	for (int i = 0; i < 4; i++) {
		yaw(i) = _unmix(i, 3) * wrench(3);
		base(i) = _unmix(i, 0) * wrench(0) + _unmix(i, 1) * wrench(1) + _unmix(i, 2) * wrench(2);
		const float full = base(i) + yaw(i);
		feasible = feasible && full >= _min && full <= _max;

		const float slope = fabsf(yaw(i)) < 1e-9f ? 1e-9f : yaw(i);
		const float s1 = (_min - base(i)) / slope;
		const float s2 = (_max - base(i)) / slope;
		top = math::min(top, math::max(s1, s2));
		bottom = math::max(bottom, math::min(s1, s2));
	}

	if (feasible) { return wrench; }

	const float share = top >= bottom ? top : 0.f;
	Vector4f rotors;

	for (int i = 0; i < 4; i++) { rotors(i) = math::constrain(base(i) + share * yaw(i), _min, _max); }

	return toWrench(rotors);
}

} // namespace nrt
