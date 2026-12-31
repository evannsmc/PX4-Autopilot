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
 * References that need no companion computer, as offsets from the position and yaw at which the controller took over.
 *
 * The first three are the paths of sim/stories.py of the NRT+ project, whose time eases in. The ten from CircleA on are
 * those of the TCST paper on NRT, as quad_trajectories flies them for the baselines in ROS 2: the same shape, the same
 * clock and the same smooth entry of 3 s from the hover position (checked in TrajectoryTest.cpp). The one difference is
 * the height of the helix. It climbs from the hover position here, and starts one metre below it there.
 */

#pragma once

#include <math.h>
#include <mathlib/mathlib.h>
#include <lib/nrt/Nrt.hpp>
#include "FlipReference.hpp"

namespace nrt
{

enum class Path : int32_t {
	Hover = 0, Circle = 1, FigureEight = 2,
	CircleA = 10, CircleB = 11, LemniscateA = 12, LemniscateB = 13, LemniscateC = 14,
	HelixA = 15, HelixB = 16, CircleC = 17, Sawtooth = 18, Triangle = 19,
	LargeCircle = 20, LargeCircleTurning = 21, LargeLemniscate = 22,
	Flip = 23, FlipFast = 24
};

static constexpr float EASE_IN = 3.f;   ///< [s] until full speed, or until the vehicle is on the path
static constexpr float EASE_IN_LARGE = 5.f;

/** Point of a closed polygon, s in corners */
template<int N>
inline void polygon(const float(&corners)[N][2], float s, float &x, float &y)
{
	s = fmodf(s, N);
	const int i = math::constrain(static_cast<int>(s), 0, N - 1);
	const int j = (i + 1) % N;
	x = corners[i][0] + (corners[j][0] - corners[i][0]) * (s - i);
	y = corners[i][1] + (corners[j][1] - corners[i][1]) * (s - i);
}

/** The paths of the TCST paper around the hover position, without the entry. The yaw does not speed up with the path. */
inline Vector4f tcst_path(Path path, float speed, float t)
{
	static constexpr float TWO_PI = 6.28318530718f;
	const float s = speed * t;
	const float w = TWO_PI / 13.f * s;
	Vector4f out;
	out.setZero();

	switch (path) {
	case Path::CircleC:
		out(3) = TWO_PI / 20.f * t;

	// FALLTHROUGH
	case Path::CircleA:
		out(0) = .6f * cosf(w);
		out(1) = .6f * sinf(w);
		break;

	case Path::CircleB:
		out(0) = .35f * cosf(w);
		out(2) = -.35f * sinf(w);
		break;

	case Path::LemniscateA:
		out(0) = .35f * sinf(2.f * w);
		out(1) = .35f * sinf(w);
		break;

	case Path::LemniscateB:
		out(1) = .35f * sinf(w);
		out(2) = -.35f * sinf(2.f * w);
		break;

	case Path::LemniscateC:
		out(1) = .35f * sinf(2.f * w);
		out(2) = -.35f * sinf(w);
		break;

	case Path::HelixB:
		out(3) = TWO_PI / 35.f * t;

	// FALLTHROUGH
	case Path::HelixA: {
			const float c = fmodf(s, 50.f) / 25.f;
			const float progress = c <= 1.f ? c : 2.f - c;      // up, then the same way down
			out(0) = .6f * cosf(3.f * TWO_PI * progress);
			out(1) = .6f * sinf(3.f * TWO_PI * progress);
			out(2) = -progress;
			break;
		}

	case Path::Sawtooth: {
			static constexpr float P[11][2] = {{0.f, 0.f}, {0.f, .4f}, {.4f, -.4f}, {.4f, .4f}, {.4f, -.4f}, {0.f, .4f},
				{0.f, -.4f}, {-.4f, .4f}, {-.4f, -.4f}, {-.4f, .4f}, {0.f, -.4f}
			};
			polygon(P, s * 11.f / 120.f, out(0), out(1));
			break;
		}

	case Path::Triangle: {
			static constexpr float H = .34641016f;              // half the height, side 0.8 m
			static constexpr float P[3][2] = {{0.f, H}, {.4f, -H}, {-.4f, -H}};
			polygon(P, s / 20.f, out(0), out(1));
			break;
		}

	default:
		break;
	}

	return out;
}

/**
 * Level paths for large tilt angles, without the entry. The circle keeps the tilt constant: tan(tilt) = 2 speed^2 / g, 30 deg at
 * speed 1.68 and 45 deg at 2.21. The lemniscate reaches 30 deg at speed 1.88 and 45 deg at 2.5.
 */
inline Vector4f large_path(Path path, float speed, float t)
{
	const float s = speed * t;
	Vector4f out;
	out.setZero();

	if (path == Path::LargeLemniscate) {
		out(0) = 1.5f * sinf(s);
		out(1) = 3.f * sinf(.5f * s);

	} else {
		out(0) = 2.f * cosf(s);
		out(1) = 2.f * sinf(s);
		out(3) = path == Path::LargeCircleTurning ? s : 0.f;     // the same side always points outwards
	}

	return out;
}

/** One flip of a table: cubic between the rows, at rest after the end. */
template<int N>
inline void flip(const float(&table)[N][4], float t, float &east, float &down)
{
	const float s = math::constrain(t / FLIP_STEP, 0.f, static_cast<float>(N - 1));
	const int i = math::min(static_cast<int>(s), N - 2);
	const float x = s - i;
	const float *a = table[i];
	const float *b = table[i + 1];
	const float h01 = x * x * (3.f - 2.f * x);
	const float h10 = x * (1.f - x) * (1.f - x) * FLIP_STEP;
	const float h11 = x * x * (x - 1.f) * FLIP_STEP;
	east = a[0] + (b[0] - a[0]) * h01 + a[2] * h10 + b[2] * h11;
	down = a[1] + (b[1] - a[1]) * h01 + a[3] * h10 + b[3] * h11;
}

static constexpr float FLIP_FIRST = 4.f;     ///< [s] start of the first flip
static constexpr float FLIP_PERIOD = 10.f;   ///< [s] from one flip to the next, to the right and back to the left in turn

/** Offset [position NED, yaw] at time t after the start. Before the start: the start. */
inline Vector4f trajectory(Path path, float speed, float t)
{
	Vector4f out;
	out.setZero();

	if (t <= 0.f) { return out; }

	if (path == Path::Flip || path == Path::FlipFast) {
		if (t < FLIP_FIRST) { return out; }

		const int count = static_cast<int>((t - FLIP_FIRST) / FLIP_PERIOD);
		const float s = t - FLIP_FIRST - count * FLIP_PERIOD;
		float side;     // where the flip ends
		float ignored;

		if (path == Path::Flip) { flip(FLIP, s, out(1), out(2)); flip(FLIP, FLIP_PERIOD, side, ignored); }

		else { flip(FLIP_FAST, s, out(1), out(2)); flip(FLIP_FAST, FLIP_PERIOD, side, ignored); }

		if (count % 2 == 1) { out(1) = side - out(1); }

		return out;
	}

	if (path >= Path::CircleA) {
		const bool large = path >= Path::LargeCircle;
		const float s = math::min(t / (large ? EASE_IN_LARGE : EASE_IN), 1.f);
		const float weight = s * s * s * s * s * (126.f + s * (-420.f + s * (540.f + s * (-315.f + s * 70.f))));
		return (large ? large_path(path, speed, t) : tcst_path(path, speed, t)) * weight;
	}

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
