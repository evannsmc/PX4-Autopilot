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

#include <gtest/gtest.h>
#include <float.h>
#include "Trajectory.hpp"
#include "TrajectoryTestVectors.hpp"

// The baselines in ROS 2 fly the same ten paths
TEST(NrtTrajectory, SamePathsAsRos)
{
	for (const auto &v : PATH_VECTORS) {
		const nrt::Vector4f r = nrt::trajectory(static_cast<nrt::Path>(static_cast<int>(v[0])), v[1], v[2]);

		for (int i = 0; i < 4; i++) { EXPECT_NEAR(r(i), v[3 + i], 2e-5f) << "path " << v[0] << " speed " << v[1] << " t " << v[2] << " axis " << i; }
	}
}

static float size(const nrt::Vector4f &v) { return sqrtf(v(0) * v(0) + v(1) * v(1) + v(2) * v(2) + v(3) * v(3)); }

// The tilt that the reference asks for on the large circle is the one in the comment of large_path()
TEST(NrtTrajectory, LargeCircleHasConstantTilt)
{
	const float h = .02f;

	for (float t = 8.f; t < 20.f; t += .7f) {
		const nrt::Vector4f a = (nrt::trajectory(nrt::Path::LargeCircle, 1.683f, t + h) - nrt::trajectory(nrt::Path::LargeCircle, 1.683f, t) * 2.f
					 + nrt::trajectory(nrt::Path::LargeCircle, 1.683f, t - h)) / (h * h);
		EXPECT_NEAR(atanf(sqrtf(a(0) * a(0) + a(1) * a(1)) / 9.81f), math::radians(30.f), .01f);
	}
}

// The flips need a thrust between half and one and a half times the weight, point it down once per flip, and return to the start
TEST(NrtTrajectory, FlipIsFeasible)
{
	const float h = .01f;

	for (const nrt::Path path : {nrt::Path::Flip, nrt::Path::FlipFast}) {
		float lowest = 1.f;
		nrt::Vector4f last = nrt::trajectory(path, 1.f, 0.f);

		for (float t = 1.f; t < 24.f; t += h) {
			const nrt::Vector4f r = nrt::trajectory(path, 1.f, t);
			const nrt::Vector4f a = (nrt::trajectory(path, 1.f, t + h) - r * 2.f + nrt::trajectory(path, 1.f, t - h)) / (h * h);
			const float thrust = sqrtf(a(1) * a(1) + (a(2) - 9.81f) * (a(2) - 9.81f)) / 9.81f;
			EXPECT_GT(thrust, .4f) << t;
			EXPECT_LT(thrust, 1.6f) << t;
			lowest = fminf(lowest, (9.81f - a(2)) / (9.81f * thrust));
			EXPECT_LT(r(2), .02f);
			EXPECT_LT(size(r - last), t < 1.5f ? 1.f : .1f);
			last = r;
		}

		EXPECT_LT(lowest, -.95f);
		EXPECT_LT(size(nrt::trajectory(path, 1.f, 23.5f)), .01f);
	}
}

// Every path leaves the hover position at rest, does not jump, and never goes more than 0.35 m below the start
TEST(NrtTrajectory, StartsAtRestWithoutJumps)
{
	for (int path : {0, 1, 2, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22}) {
		nrt::Vector4f last = nrt::trajectory(static_cast<nrt::Path>(path), 2.f, 0.f);
		EXPECT_LT(size(last), FLT_EPSILON);
		EXPECT_LT(size(nrt::trajectory(static_cast<nrt::Path>(path), 2.f, .05f)), .002f);

		for (float t = 0.f; t < 130.f; t += .01f) {
			const nrt::Vector4f r = nrt::trajectory(static_cast<nrt::Path>(path), 2.f, t);
			EXPECT_LT(size(r - last), path < 20 ? .03f : .08f) << "path " << path << " t " << t;
			EXPECT_LT(r(2), .36f);
			last = r;
		}
	}
}
