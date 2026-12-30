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


/** INDI around a simulated rigid body whose rotors lag, with a torque the controller does not know. */

#include <gtest/gtest.h>

#include "Indi.hpp"

using namespace pgf;
using matrix::Vector3f;

namespace
{

constexpr float kFs = 250.f;
const Vector3f kJ(0.0245f, 0.0228f, 0.0439f);

Model makeModel()
{
	const float x[NU] = {0.13f, -0.13f, 0.13f, -0.13f};
	const float y[NU] = {0.22f, -0.20f, -0.22f, 0.20f};
	const float spin[NU] = {1.f, 1.f, -1.f, -1.f};
	Model m;
	m.setParameters(2.0643f, kJ, x, y, spin, 0.016f);
	return m;
}

Indi makeIndi(const Model &m, float k)
{
	IndiConfig cfg;
	cfg.k_xy = cfg.k_z = k;
	cfg.u_min = 0.2f;
	cfg.u_max = 8.5f;
	Indi indi;
	indi.configure(m, cfg, kFs);
	return indi;
}

InputVector hover(const Model &m)
{
	InputVector u;
	u.setAll(m.hoverThrust());
	return u;
}

/** The body rates after `seconds`; `indi` = nullptr holds the planned thrusts. */
Vector3f simulate(const Model &m, Indi *indi, const Vector3f &w_plan, const Vector3f &unknown, float seconds)
{
	const float dt = 1.f / kFs;
	Vector3f w{};
	InputVector rotors = hover(m);
	const InputVector u_plan = hover(m);

	for (int i = 0; i < seconds * kFs; i++) {
		InputVector command = u_plan;

		if (indi) {
			indi->measure(w, rotors, dt);
			command = indi->update(u_plan, w_plan, w);
		}

		rotors += (command - rotors) * (dt / 0.02f);     // rotor lag of 20 ms
		w += (m.torque(rotors) + unknown - w.cross(kJ.emult(w))).edivide(kJ) * dt;
	}

	return w;
}

} // namespace

TEST(IndiTest, AllocationInvertsTheModel)
{
	const Model m = makeModel();
	const Vector3f torque(0.1f, -0.2f, 0.03f);
	const InputVector u = makeIndi(m, 0.f).allocate(20.f, torque);
	EXPECT_NEAR(u(0) + u(1) + u(2) + u(3), 20.f, 1e-3f);
	EXPECT_LT((m.torque(u) - torque).norm(), 1e-4f);
}

TEST(IndiTest, AtTheLimitsRollAndPitchKeepTheirTorque)
{
	const Model m = makeModel();
	const InputVector u = makeIndi(m, 0.f).allocate(33.f, Vector3f(0.8f, 0.f, 0.3f));
	EXPECT_LE(u.max(), 8.5f + 1e-4f);
	EXPECT_GE(u.min(), 0.2f - 1e-4f);
	EXPECT_NEAR(m.torque(u)(0), 0.8f, 1e-3f);
	EXPECT_NEAR(m.torque(u)(1), 0.f, 1e-3f);
}

TEST(IndiTest, WithoutDisturbanceItReturnsThePlan)
{
	const Model m = makeModel();
	Indi indi = makeIndi(m, 10.f);
	const InputVector u = hover(m);

	for (int i = 0; i < 100; i++) { indi.measure(Vector3f{}, u, 1.f / kFs); }

	const InputVector difference = indi.update(u, Vector3f{}, Vector3f{}) - u;
	EXPECT_LT(difference.abs().max(), 1e-3f);
}

TEST(IndiTest, AKnownTorqueIsNotCorrectedTwice)
{
	// The plan of an offset-free MPC already balances the torque: INDI must leave it alone
	const Model m = makeModel();
	Indi indi = makeIndi(m, 10.f);
	const Vector3f unknown(0.05f, -0.03f, 0.01f);
	const InputVector u = indi.allocate(4.f * m.hoverThrust(), -unknown);

	for (int i = 0; i < 100; i++) { indi.measure(Vector3f{}, u, 1.f / kFs); }

	const InputVector with = indi.update(u, Vector3f{}, Vector3f{}, unknown.edivide(kJ)) - u;
	const InputVector without = indi.update(u, Vector3f{}, Vector3f{}) - u;
	EXPECT_LT(with.abs().max(), 1e-3f);
	EXPECT_GT(without.abs().max(), 0.05f);
}

TEST(IndiTest, RejectsAnUnknownTorque)
{
	const Model m = makeModel();
	const Vector3f unknown(0.05f, -0.03f, 0.01f);
	Indi open = makeIndi(m, 0.f), closed = makeIndi(m, 10.f);
	const float held = simulate(m, nullptr, Vector3f{}, unknown, 1.f).norm();
	const float k0 = simulate(m, &open, Vector3f{}, unknown, 1.f).norm();
	const float k10 = simulate(m, &closed, Vector3f{}, unknown, 1.f).norm();
	EXPECT_LT(k0, 0.1f * held);       // as in the paper: only the first 50 ms remain
	EXPECT_LT(k10, 0.01f);            // with feedback, the rates return to the plan
}

TEST(IndiTest, ADelayMustBeMatched)
{
	// As in Gazebo: the reported rotor thrusts are the commands, the rotors and the gyro lag
	const Model m = makeModel();
	const float dt = 1.f / kFs;
	float worst[2] {};

	for (int matched = 0; matched < 2; matched++) {
		IndiConfig cfg;
		cfg.k_xy = cfg.k_z = 10.f;
		cfg.u_min = 0.2f;
		cfg.u_max = 8.5f;
		cfg.delay_s = matched ? 0.024f : 0.f;
		Indi indi;
		indi.configure(m, cfg, kFs);
		constexpr int kDelay = 6;                   // 24 ms
		InputVector sent[kDelay];
		const InputVector u_plan = hover(m);

		for (auto &u : sent) { u = u_plan; }

		Vector3f w(0.2f, 0.2f, 0.f);

		for (int i = 0; i < 3 * kFs; i++) {
			const InputVector acting = sent[i % kDelay];
			indi.measure(w, sent[(i + kDelay - 1) % kDelay], dt);
			sent[i % kDelay] = indi.update(u_plan, Vector3f{}, w);
			w += (m.torque(acting) - w.cross(kJ.emult(w))).edivide(kJ) * dt;

			if (i > 2 * kFs) { worst[matched] = fmaxf(worst[matched], w.norm()); }
		}
	}

	EXPECT_LT(worst[1], 0.01f);
	EXPECT_GT(worst[0], 0.5f);
}

TEST(IndiTest, TheLagTurnsCommandsIntoRotorSpeeds)
{
	// Knowing the lag, the commands must be as good as measured rotor speeds
	const Model m = makeModel();
	const float dt = 1.f / kFs, up = 0.0125f, down = 0.025f;
	IndiConfig cfg;
	cfg.k_xy = cfg.k_z = 10.f;
	cfg.u_min = 0.2f;
	cfg.u_max = 8.5f;
	Indi measured, commanded, ignorant;
	measured.configure(m, cfg, kFs);
	ignorant.configure(m, cfg, kFs);
	cfg.tau_up_s = up;
	cfg.tau_down_s = down;
	commanded.configure(m, cfg, kFs);
	const InputVector u_plan = hover(m);
	InputVector speed;
	float worst = 0.f, worst_ignorant = 0.f;

	for (int i = 0; i < NU; i++) { speed(i) = sqrtf(u_plan(i)); }

	for (int k = 0; k < kFs; k++) {
		InputVector command = u_plan, acting;

		for (int i = 0; i < NU; i++) {
			command(i) += (k > 0) ? sinf(0.2f * k + i) : 0.f;
			const float target = sqrtf(command(i));
			speed(i) += (target - speed(i)) * (1.f - expf(-dt / (target > speed(i) ? up : down)));
			acting(i) = speed(i) * speed(i);
		}

		measured.measure(Vector3f{}, acting, dt);
		commanded.measure(Vector3f{}, command, dt);
		ignorant.measure(Vector3f{}, command, dt);
		const InputVector truth = measured.update(u_plan, Vector3f{}, Vector3f{});
		worst = fmaxf(worst, (commanded.update(u_plan, Vector3f{}, Vector3f{}) - truth).abs().max());
		worst_ignorant = fmaxf(worst_ignorant, (ignorant.update(u_plan, Vector3f{}, Vector3f{}) - truth).abs().max());
	}

	EXPECT_LT(worst, 1e-3f);
	EXPECT_GT(worst_ignorant, 0.1f);
}

TEST(IndiTest, TracksThePlannedRates)
{
	const Model m = makeModel();
	Indi indi = makeIndi(m, 10.f);
	const Vector3f plan(0.5f, -0.3f, 0.2f);
	EXPECT_LT((simulate(m, &indi, plan, Vector3f(0.02f, 0.f, 0.f), 1.5f) - plan).norm(), 0.02f);
}
