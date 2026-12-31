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
 * @file Trajectory.hpp
 *
 * References that need no companion computer. Offsets from the position at which the controller took over, the same
 * paths as in sim/stories.py of the NRT+ project. The time eases in, so that every path starts at rest.
 */

#pragma once

#include <math.h>
#include <lib/nrt/Nrt.hpp>

namespace nrt
{

enum class Path : int32_t { Hover = 0, Circle = 1, FigureEight = 2 };

static constexpr float EASE_IN = 3.f;   ///< [s] until full speed

/** Offset [position NED, yaw] at time t after the start. Before the start: the start. */
inline Vector4f trajectory(Path path, float speed, float t)
{
	Vector4f out;
	out.setZero();

	if (t <= 0.f) { return out; }

	const float s = speed * (t < EASE_IN ? t * t / (2.f * EASE_IN) : t - EASE_IN / 2.f);

	if (path == Path::Circle) {
		out(0) = .6f * (cosf(.97f * s) - 1.f);
		out(1) = .6f * sinf(.97f * s);

	} else if (path == Path::FigureEight) {
		out(0) = .9f * sinf(.8f * s);
		out(1) = .45f * sinf(1.6f * s);
	}

	return out;
}

} // namespace nrt
