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

// Every path leaves the hover position at rest, does not jump, and never goes more than 0.35 m below the start
TEST(NrtTrajectory, StartsAtRestWithoutJumps)
{
	for (int path : {0, 1, 2, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19}) {
		nrt::Vector4f last = nrt::trajectory(static_cast<nrt::Path>(path), 2.f, 0.f);
		EXPECT_LT(size(last), FLT_EPSILON);
		EXPECT_LT(size(nrt::trajectory(static_cast<nrt::Path>(path), 2.f, .05f)), .002f);

		for (float t = 0.f; t < 130.f; t += .01f) {
			const nrt::Vector4f r = nrt::trajectory(static_cast<nrt::Path>(path), 2.f, t);
			EXPECT_LT(size(r - last), .03f) << "path " << path << " t " << t;
			EXPECT_LT(r(2), .36f);
			last = r;
		}
	}
}
