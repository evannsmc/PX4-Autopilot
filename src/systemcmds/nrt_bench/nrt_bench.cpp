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
 * @file nrt_bench.cpp
 *
 * Times the parts of NRT and NRT+ on this board. Commands nothing: safe on the bench, without propellers or battery.
 *
 *   full update   linearize() + newton() + step(): NRT at its update rate, or NRT+ without slow updates
 *   refresh       newton() + step(): what NRT+ does between two updates
 *
 * "best" is the time of the computation itself. "mean" and "worst" include whatever interrupted it, and this command
 * runs at the low priority of the shell, so they are pessimistic for a controller. In SITL every time is 0, because the
 * lockstep clock stands still.
 */

#include <drivers/drv_hrt.h>
#include <mathlib/mathlib.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/posix.h>

#include <lib/nrt/Nrt.hpp>

using namespace nrt;

namespace
{

static constexpr int SAMPLES = 200;
static constexpr int STEPS[] = {4, 8, 10, 16, 32};   // RK4 steps of the prediction
static constexpr int REPEATS = 10;       // calls per sample, since the clock counts whole microseconds

// Every call gets another state and every result is used, so that the compiler cannot skip the work
State stateAt(int i)
{
	State x;
	const float s = sinf(.37f * i);
	x.p = matrix::Vector3f(.6f * s, .3f, -1.f);
	x.v = matrix::Vector3f(.5f, -.8f * s, .1f);
	x.q = matrix::Quatf(matrix::Eulerf(.3f * s, -.2f, 1.f + s));
	x.w = matrix::Vector3f(s, -.5f, .2f);
	return x;
}

template<typename F>
void measure(const char *name, int steps, F &&call)
{
	hrt_abstime best = UINT32_MAX;
	hrt_abstime worst = 0;
	hrt_abstime total = 0;
	float sum = 0.f;

	for (int n = 0; n < SAMPLES; n++) {
		State x[2] {stateAt(n), stateAt(n + 1)};
		const hrt_abstime start = hrt_absolute_time();

		for (int i = 0; i < REPEATS; i++) { sum += call(x[i % 2]); }

		const hrt_abstime elapsed = hrt_elapsed_time(&start);
		best = math::min(best, elapsed);
		worst = math::max(worst, elapsed);
		total += elapsed;
		px4_usleep(1000);        // let the rest of the system run
	}

	const double per_call = 1.0 / REPEATS;
	PX4_INFO_RAW("%-28s %5d %8.1f %8.1f %8.1f %9.1f%s\n", name, steps, (double)best * per_call,
		     (double)total * per_call / SAMPLES, (double)worst * per_call, (double)best * per_call * 0.04,
		     PX4_ISFINITE(sum) ? "" : "   NOT FINITE");
}

void run(const char *update, const char *refresh, Input input)
{
	Params par;
	par.mass = 2.0643f;
	par.inertia = matrix::Vector3f(.0216f, .0216f, .04f);
	par.damping = input == Input::Torques ? 20.f : 0.f;

	const float u_data[4] = {21.f, .02f, -.01f, .005f};
	const float target_data[4] = {.5f, -.2f, -1.f, 1.f};
	const float alpha_data[4] = {50.f, 60.f, 60.f, 60.f};
	const Vector4f u(u_data), target(target_data), alpha(alpha_data);
	Linearization lin;

	for (const int steps : STEPS) {
		measure(update, steps, [&](const State & x) {
			if (!linearize(input, par, x, u, .3f, steps, lin)) { return (float)NAN; }

			return step(u, newton(lin, x, u, target), alpha, .0025f)(0);
		});
	}

	measure(refresh, 0, [&](const State & x) { return step(u, newton(lin, x, u, target), alpha, .0025f)(0); });
}

} // namespace

extern "C" __EXPORT int nrt_bench_main(int argc, char *argv[])
{
	if (argc > 1) {
		PRINT_MODULE_DESCRIPTION("Times one update of Newton-Raphson tracking (NRT and NRT+). Commands nothing.");
		PRINT_MODULE_USAGE_NAME_SIMPLE("nrt_bench", "command");
		return 0;
	}

	PX4_INFO_RAW("Microseconds per call, and the share of one core at 400 Hz\n");
	PX4_INFO_RAW("%-28s %5s %8s %8s %8s %9s\n", "", "steps", "best", "mean", "worst", "best, %");
	run("body rates, full update", "body rates, refresh", Input::BodyRates);
	run("rotor thrusts, full update", "rotor thrusts, refresh", Input::Torques);

	const float x[4] = {.17f, -.17f, .17f, -.17f}, y[4] = {.17f, -.17f, -.17f, .17f}, k[4] = {.016f, .016f, -.016f, -.016f};
	Mixer mixer;

	if (!mixer.configure(x, y, k, .3f, 8.5f)) { return 1; }

	measure("rotor limits", 0, [&](const State & s) {
		const float w[4] = {20.f, s.w(0), s.w(1), .5f};
		return mixer.limit(Vector4f(w))(0);
	});
	return 0;
}
