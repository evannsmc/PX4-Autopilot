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
 * @file NrtTest.cpp
 *
 * Checks the C++ against the Python simulation, which uses Euler angles and automatic differentiation.
 */

#include <gtest/gtest.h>

#include "Nrt.hpp"
#include "NrtTestVectors.hpp"

using namespace nrt;
using namespace nrt_test_vectors;

namespace
{

State toState(const float v[13])
{
	return {matrix::Vector3f(v), matrix::Vector3f(v + 3), matrix::Quatf(v + 6), matrix::Vector3f(v + 10)};
}

Params params(bool torques)
{
	Params p;
	p.mass = kMass;
	p.gravity = kGravity;
	p.inertia = matrix::Vector3f(kInertia);
	p.damping = torques ? kDamping : 0.f;
	return p;
}

float distance(const Vector4f &a, const Vector4f &b) { return Vector4f(a - b).norm(); }

template<int N>
float worst(const matrix::Matrix<float, 4, N> &m, const float *expected)
{
	float error = 0.f;

	for (int i = 0; i < 4; i++) {
		for (int j = 0; j < N; j++) {
			// The columns of G_u differ in size by a factor of 1000: relative to the largest entry of the column
			float size = 1e-3f;

			for (int k = 0; k < 4; k++) { size = fmaxf(size, fabsf(expected[k * N + j])); }

			error = fmaxf(error, fabsf(m(i, j) - expected[i * N + j]) / size);
		}
	}

	return error;
}

Mixer mixer()
{
	Mixer m;
	EXPECT_TRUE(m.configure(kPosX, kPosY, kYawArm, kMin, kMax));
	return m;
}

} // namespace

TEST(NrtTest, MatchesPython)
{
	for (const int steps : {8, 10, 16, 32}) {
		float ey[2] {}, eg[2] {}, ex[2] {}, en[2] {};

		for (const Case &c : kCases) {
			Linearization lin;
			ASSERT_TRUE(linearize(c.torques ? Input::Torques : Input::BodyRates, params(c.torques), toState(c.x),
					      Vector4f(c.u), c.T[0], steps, lin));
			const int t = c.torques;

			for (int i = 0; i < 3; i++) { ey[t] = fmaxf(ey[t], fabsf(lin.y(i) - c.y[i])); }

			ey[t] = fmaxf(ey[t], fabsf(matrix::wrap_pi(lin.y(3) - c.y[3])));   // Python does not wrap the yaw

			eg[t] = fmaxf(eg[t], worst<4>(lin.gu, c.gu));
			ex[t] = fmaxf(ex[t], fmaxf(worst<3>(lin.yq, c.yq), worst<3>(lin.yw, c.yw)));

			const Vector4f d = newton(lin, toState(c.x2), Vector4f(c.u2), Vector4f(c.target));
			en[t] = fmaxf(en[t], distance(d, Vector4f(c.newton)) / Vector4f(c.newton).norm());
		}

		printf("%2d steps, largest error   body rates: y %.1e G_u %.1e G_x %.1e direction %.1e   torques: %.1e %.1e %.1e %.1e\n",
		       steps, (double)ey[0], (double)eg[0], (double)ex[0], (double)en[0],
		       (double)ey[1], (double)eg[1], (double)ex[1], (double)en[1]);

		if (steps == 32) {
			for (int t = 0; t < 2; t++) {
				EXPECT_LT(ey[t], 2e-5f);
				EXPECT_LT(eg[t], 2e-4f);
				EXPECT_LT(ex[t], 2e-4f);
				EXPECT_LT(en[t], 2e-3f);
			}
		}
	}
}

TEST(NrtTest, RefreshWithoutChangeIsTheNewtonStep)
{
	const Case &c = kCases[0];
	Linearization lin;
	ASSERT_TRUE(linearize(Input::BodyRates, params(false), toState(c.x), Vector4f(c.u), c.T[0], 8, lin));
	EXPECT_LT(newton(lin, lin.x, lin.u, lin.y).norm(), 1e-4f);
}

TEST(NrtTest, HeadingFrameEqualsLinearizationAtThatYaw)
{
	for (const Input input : {Input::BodyRates, Input::Torques}) {
		const Params par = params(input == Input::Torques);
		Vector4f u;
		u(0) = par.mass * par.gravity;
		Linearization north;
		State hover{};
		ASSERT_TRUE(linearize(input, par, hover, u, .3f, 10, north));

		for (const float yaw : {0.f, .7f, 2.5f, -3.1f}) {
			State x{};
			x.p = matrix::Vector3f(.4f, -.3f, -1.f);
			x.v = matrix::Vector3f(-.5f, 1.f, .2f);
			x.q = matrix::Quatf(matrix::Eulerf(.15f, -.2f, yaw));
			x.w = matrix::Vector3f(.3f, -.2f, .4f);
			const float r[4] = {.6f, -.1f, -1.1f, matrix::wrap_pi(yaw + .2f)};
			const float du[4] = {1.f, .02f, -.03f, .01f};
			const Vector4f now = u + Vector4f(du);

			State turned{};
			turned.q = matrix::Quatf(matrix::Eulerf(0.f, 0.f, matrix::Eulerf(x.q).psi()));
			Linearization there;
			ASSERT_TRUE(linearize(input, par, turned, u, .3f, 10, there));
			const Vector4f want = newton(there, x, now, Vector4f(r));
			EXPECT_LT(distance(newtonInHeadingFrame(north, x, now, Vector4f(r)), want), 2e-3f * want.norm()) << yaw;
		}
	}
}

// Turning an old linearization by d gives what the same flight, turned as a whole by d, had given
TEST(NrtTest, OldLinearizationTurnsWithTheHeading)
{
	for (const Input input : {Input::BodyRates, Input::Torques}) {
		const Params par = params(input == Input::Torques);
		const float du[4] = {par.mass * par.gravity + 2.f, .1f, -.05f, .02f};
		const Vector4f u(du);
		State old{};
		old.p = matrix::Vector3f(1.f, 2.f, -1.f);
		old.v = matrix::Vector3f(1.5f, -.5f, .3f);
		old.q = matrix::Quatf(matrix::Eulerf(.3f, -.4f, .5f));
		old.w = matrix::Vector3f(.5f, .4f, .3f);
		const float d = 1.2f;
		const matrix::Quatf turn(matrix::Eulerf(0.f, 0.f, d));
		State old_turned = old;
		old_turned.p = turn.rotateVector(old.p);
		old_turned.v = turn.rotateVector(old.v);
		old_turned.q = turn * old.q;
		Linearization a, b;
		ASSERT_TRUE(linearize(input, par, old, u, .3f, 10, a));
		ASSERT_TRUE(linearize(input, par, old_turned, u, .3f, 10, b));

		State now = old_turned;     // the same heading as old_turned, everything else has moved
		now.p += matrix::Vector3f(.1f, -.2f, .05f);
		now.v += matrix::Vector3f(-.3f, .2f, .1f);
		const float r[4] = {-1.f, 2.f, -1.2f, 1.9f};
		const Vector4f want = newton(b, now, u, Vector4f(r));
		EXPECT_LT(distance(newtonInHeadingFrame(a, now, u, Vector4f(r)), want), 2e-3f * want.norm());
	}
}

// Attitude, thrust, position and velocity enter exactly: an old linearization gives what a new one gives, if only the rates are the same
TEST(NrtTest, OldUpdateIsExactInTheBodyFrame)
{
	for (const Input input : {Input::BodyRates, Input::Torques}) {
		const Params par = params(input == Input::Torques);
		const float in_old[4] = {15.f, .4f, -.3f, .2f};
		const float in_now[4] = {30.f, .4f, -.3f, .2f};
		State old{};
		old.w = matrix::Vector3f(.6f, -.8f, .4f);
		State now{};
		now.p = matrix::Vector3f(1.f, 2.f, -3.f);
		now.v = matrix::Vector3f(-2.f, 1.f, .5f);
		now.q = matrix::Quatf(matrix::Eulerf(.8f, -.6f, 2.f));
		now.w = old.w;
		Linearization a, b;
		ASSERT_TRUE(linearizeInBodyFrame(input, par, old, Vector4f(in_old), .3f, 16, a));
		ASSERT_TRUE(linearize(input, par, now, Vector4f(in_now), .3f, 16, b));
		const float r[4] = {1.2f, 1.7f, -2.8f, 2.2f};
		const Vector4f want = newton(b, now, Vector4f(in_now), Vector4f(r));
		Vector4f got;
		ASSERT_TRUE(newtonInBodyFrame(par, a, now, Vector4f(in_now), Vector4f(r), got));
		EXPECT_LT(distance(got, want), 3e-3f * want.norm());
	}
}

// Its derivative by the rates agrees with a new prediction for a small change, and it stays finite at any attitude
TEST(NrtTest, BodyFrameWithOtherRatesAndUpsideDown)
{
	for (const Input input : {Input::BodyRates, Input::Torques}) {
		const Params par = params(input == Input::Torques);
		const float du[4] = {0.f, .02f, -.03f, .02f};
		Vector4f u;
		u(0) = 25.f;
		State old{}, now{};
		now.q = matrix::Quatf(matrix::Eulerf(.4f, .3f, -1.f));
		now.w = matrix::Vector3f(.05f, -.04f, .03f);
		Linearization a, b;
		ASSERT_TRUE(linearizeInBodyFrame(input, par, old, u, .3f, 16, a));
		u += Vector4f(du);
		ASSERT_TRUE(linearize(input, par, now, u, .3f, 16, b));
		const float r[4] = {.3f, .2f, -.2f, -.8f};
		const Vector4f want = newton(b, now, u, Vector4f(r));
		Vector4f got;
		ASSERT_TRUE(newtonInBodyFrame(par, a, now, u, Vector4f(r), got));
		EXPECT_LT(distance(got, want), 3e-2f * want.norm());

		for (float roll = 0.f; roll < 6.3f; roll += .1f) {
			now.q = matrix::Quatf(matrix::Eulerf(roll, 0.f, 0.f));
			ASSERT_TRUE(newtonInBodyFrame(par, a, now, u, Vector4f(r), got)) << roll;
		}
	}
}

TEST(NrtTest, DistanceToALinearization)
{
	for (const Input input : {Input::BodyRates, Input::Torques}) {
		const Params par = params(input == Input::Torques);
		Vector4f u;
		u(0) = par.mass * par.gravity;
		State hover{};
		State tilted{};
		tilted.q = matrix::Quatf(matrix::Eulerf(.5f, 0.f, 0.f));
		Linearization at_hover, at_tilt;
		ASSERT_TRUE(linearize(input, par, hover, u, .3f, 10, at_hover));
		ASSERT_TRUE(linearize(input, par, tilted, u, .3f, 10, at_tilt));

		EXPECT_LT(distance2(input, par, at_tilt, tilted, u), 1e-6f);
		EXPECT_NEAR(distance2(input, par, at_hover, tilted, u), .25f, 1e-4f);

		State elsewhere = tilted;     // position, velocity and heading do not count
		elsewhere.p = matrix::Vector3f(5.f, 1.f, -2.f);
		elsewhere.v = matrix::Vector3f(2.f, 3.f, 0.f);
		elsewhere.q = matrix::Quatf(matrix::Eulerf(.5f, 0.f, 2.f));
		EXPECT_LT(distance2(input, par, at_tilt, elsewhere, u), 1e-5f);

		// A constant rate of 2 rad/s turns the vehicle by 0.6 rad over T, with rates or with the torques that hold it against the damping
		State turning{};
		Vector4f in = u;

		if (input == Input::BodyRates) { in(1) = 2.f; } else { turning.w(0) = 2.f; in(1) = 2.f * par.damping * par.inertia(0); }

		EXPECT_NEAR(distance2(input, par, at_hover, turning, in), .36f, 1e-3f);
	}
}

// A steady turn needs a large input against the damping, but almost no torque from the rotors
TEST(NrtTest, SteadyTurnIsNotLimited)
{
	const Mixer m = mixer();
	const float hover[4] = {20.f, 0.f, 0.f, 0.f};
	const float damping[4] = {0.f, 0.f, 0.f, 1.5f};
	const Vector4f in = Vector4f(hover) + Vector4f(damping);
	EXPECT_GT(distance(m.limit(in), in), .1f);
	EXPECT_LT(distance(m.limit(in, Vector4f(damping)), in), 1e-5f);

	const float more[4] = {0.f, 0.f, 0.f, 5.f};
	const Vector4f applied = m.limit(in + Vector4f(more), Vector4f(damping)) - Vector4f(damping);
	EXPECT_LT(distance(m.limit(applied), applied), 1e-3f);      // what is left for the rotors is feasible
}

TEST(NrtTest, StepNeverOvershoots)
{
	const float d_data[4] = {1.f, -2.f, 3.f, -4.f};
	const float alpha_data[4] = {50.f, 60.f, 60.f, 60.f};
	const Vector4f u(kCases[0].u), d(d_data), alpha(alpha_data);

	for (const float dt : {1e-4f, .0025f, .1f, 10.f}) {
		const Vector4f moved = step(u, d, alpha, dt) - u;

		for (int i = 0; i < 4; i++) {
			const float share = moved(i) / d(i);
			EXPECT_GT(share, 0.f);
			EXPECT_LE(share, 1.0001f);
		}
	}
}

TEST(NrtTest, FullMatrixStep)
{
	const float u_[4] = {20.f, .1f, -.2f, .3f};
	const Vector4f u(u_);
	const float d_[4] = {1.f, -.5f, .25f, 2.f};
	const Vector4f d(d_);
	matrix::SquareMatrix<float, 4> diagonal;
	const float alpha_[4] = {400.f, 100.f, 30.f, 2.f};
	const Vector4f alpha(alpha_);

	for (int i = 0; i < 4; i++) { diagonal(i, i) = alpha(i); }

	for (float dt : {.0005f, .004f, .05f}) {
		EXPECT_LT(Vector4f(nrt::step(u, d, diagonal, dt) - nrt::step(u, d, alpha, dt)).norm(), 2e-4f);
	}

	// A decaying rotation of inputs 0 and 2, whose solution is known
	matrix::SquareMatrix<float, 4> A = diagonal;
	A(0, 0) = A(2, 2) = 50.f;
	A(0, 2) = 120.f;
	A(2, 0) = -120.f;
	const float dt = .01f, c = expf(-.5f) * cosf(1.2f), s = expf(-.5f) * sinf(1.2f);
	const Vector4f out = nrt::step(u, d, A, dt);
	EXPECT_NEAR(out(0), u(0) + d(0) - (c * d(0) - s * d(2)), 1e-4f);
	EXPECT_NEAR(out(2), u(2) + d(2) - (s * d(0) + c * d(2)), 1e-4f);
}

TEST(NrtTest, TorqueModelIsALagOfTheRates)
{
	// Body rates that follow a command with a lag, integrated here in small steps, against the model that NRT_LAG uses
	const float lag = .071f, T = .25f;
	nrt::Params model{};
	model.mass = 2.f;
	model.damping = 1.f / lag;
	nrt::State x{};
	x.v = matrix::Vector3f(1.f, -2.f, .5f);
	x.q = matrix::Quatf(matrix::Eulerf(.3f, -.5f, .8f));
	x.w = matrix::Vector3f(1.5f, -1.f, .7f);
	const matrix::Vector3f command(-2.f, 1.f, .4f);
	const float u_[4] = {22.f, command(0) / lag, command(1) / lag, command(2) / lag};
	const Vector4f u(u_);
	nrt::Linearization lin;
	ASSERT_TRUE(nrt::linearize(nrt::Input::Torques, model, x, u, T, 20, lin));

	matrix::Vector3<double> p, v(1., -2., .5), w(1.5, -1., .7);
	const matrix::Vector3<double> wc(-2., 1., .4);
	matrix::Quaternion<double> q(matrix::Euler<double>(.3, -.5, .8));
	const int n = 5000;
	const double h = .25 / n;

	for (int k = 0; k < n; k++) {
		const matrix::Vector3<double> mid = wc + (w - wc) * exp(-h / 2 / .071);
		const matrix::Quaternion<double> half = q * matrix::Quaternion<double>(matrix::AxisAngle<double>(mid * (h / 2)));
		const matrix::Vector3<double> a = matrix::Vector3<double>(0., 0., model.gravity) + half.rotateVector(matrix::Vector3<double>(0., 0., -11.));
		p += v * h + a * (h * h / 2);
		v += a * h;
		q = q * matrix::Quaternion<double>(matrix::AxisAngle<double>(mid * h));
		w = wc + (w - wc) * exp(-h / .071);
	}

	for (int i = 0; i < 3; i++) { EXPECT_NEAR(lin.y(i), p(i), 1e-4); }

	EXPECT_NEAR(lin.y(3), matrix::Euler<double>(q).psi(), 1e-3);
}

TEST(NrtTest, YawMayHaveItsOwnLag)
{
	// The same with the yaw rate five times slower, for NRT_LAG_Y. The derivatives are checked by differences
	const float lag = .071f, lag_yaw = .35f, T = .25f;
	nrt::Params model{};
	model.mass = 2.f;
	model.damping = 1.f / lag;
	model.damping_yaw = 1.f / lag_yaw;
	nrt::State x{};
	x.v = matrix::Vector3f(1.f, -2.f, .5f);
	x.q = matrix::Quatf(matrix::Eulerf(.3f, -.5f, .8f));
	x.w = matrix::Vector3f(1.5f, -1.f, .7f);
	const matrix::Vector3f command(-2.f, 1.f, .4f);
	const float u_[4] = {22.f, command(0) / lag, command(1) / lag, command(2) / lag_yaw};
	const Vector4f u(u_);
	nrt::Linearization lin;
	ASSERT_TRUE(nrt::linearize(nrt::Input::Torques, model, x, u, T, 20, lin));

	matrix::Vector3<double> p, v(1., -2., .5), w(1.5, -1., .7);
	const matrix::Vector3<double> wc(-2., 1., .4);
	matrix::Quaternion<double> q(matrix::Euler<double>(.3, -.5, .8));
	const int n = 5000;
	const matrix::Vector3<double> lags(.071, .071, .35);
	const auto after = [&](const matrix::Vector3<double> &rate, double s) {
		matrix::Vector3<double> out;

		for (int i = 0; i < 3; i++) { out(i) = wc(i) + (rate(i) - wc(i)) * exp(-s / lags(i)); }

		return out;
	};
	const double h = .25 / n;

	for (int k = 0; k < n; k++) {
		const matrix::Vector3<double> mid = after(w, h / 2);
		const matrix::Quaternion<double> half = q * matrix::Quaternion<double>(matrix::AxisAngle<double>(mid * (h / 2)));
		const matrix::Vector3<double> a = matrix::Vector3<double>(0., 0., model.gravity) + half.rotateVector(matrix::Vector3<double>(0., 0., -11.));
		p += v * h + a * (h * h / 2);
		v += a * h;
		q = q * matrix::Quaternion<double>(matrix::AxisAngle<double>(mid * h));
		w = after(w, h);
	}

	for (int i = 0; i < 3; i++) { EXPECT_NEAR(lin.y(i), p(i), 1e-4); }

	EXPECT_NEAR(lin.y(3), matrix::Euler<double>(q).psi(), 1e-3);

	for (int j = 0; j < 4; j++) {
		const float d = j == 0 ? .05f : .2f;
		Vector4f more = u, less = u;
		more(j) += d;
		less(j) -= d;
		nrt::Linearization a, b;
		ASSERT_TRUE(nrt::linearize(nrt::Input::Torques, model, x, more, T, 20, a));
		ASSERT_TRUE(nrt::linearize(nrt::Input::Torques, model, x, less, T, 20, b));

		for (int i = 0; i < 4; i++) { EXPECT_NEAR(lin.gu(i, j), (a.y(i) - b.y(i)) / (2.f * d), 2e-4f) << i << ' ' << j; }
	}
}

TEST(NrtTest, YawFlipIsRejected)
{
	State x{};
	x.q = matrix::Quatf(matrix::Eulerf(0.f, M_PI_F / 2.f, 0.f));
	Linearization lin;
	EXPECT_FALSE(linearize(Input::BodyRates, params(false), x, Vector4f(kCases[0].u) * 0.f, .4f, 8, lin));
	x.q = matrix::Quatf(NAN, 0.f, 0.f, 0.f);
	EXPECT_FALSE(linearize(Input::BodyRates, params(false), x, Vector4f(kCases[0].u), .4f, 8, lin));
}

TEST(NrtTest, LimiterMatchesPython)
{
	const Mixer m = mixer();

	for (const auto &pair : kLimit) {
		const Vector4f out = m.limit(Vector4f(pair[0]));
		EXPECT_LT(distance(out, Vector4f(pair[1])), 1e-4f);
		const Vector4f rotors = m.toRotors(out);

		for (int i = 0; i < 4; i++) {
			EXPECT_GE(rotors(i), kMin - 1e-4f);
			EXPECT_LE(rotors(i), kMax + 1e-4f);
		}
	}
}

TEST(NrtTest, ObserverFindsWrongMass)
{
	const Params par = params(false);
	State x{};
	x.q = matrix::Quatf(matrix::Eulerf(.2f, -.1f, 1.f));
	const float thrust = 25.f;
	const matrix::Vector3f push(1.f, -.5f, .7f);
	DisturbanceObserver observer;
	observer.reset(x.v);

	for (int i = 0; i < 800; i++) {     // 2 s at 400 Hz
		observer.update(par, x, thrust, 6.f, .0025f);
		x.v += (matrix::Vector3f(0.f, 0.f, par.gravity) + x.q.rotateVector(matrix::Vector3f(0.f, 0.f, -thrust / par.mass)) + push) * .0025f;
	}

	EXPECT_LT((observer.disturbance() - push).norm(), .01f);
}
