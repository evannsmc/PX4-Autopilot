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
 * @file Nrt.hpp
 *
 * Newton-Raphson tracking (NRT) and NRT+ for a quadrotor.
 *
 * The predictor holds the input u for the look-ahead time T and returns y = [position NED, yaw]. NRT drives
 * the predicted error e = r(t+T) - y to zero with the flow udot = alpha .* (G_u^-1 e).
 *
 *   NRT   linearize() at every update, one step with newton(), then hold u.
 *   NRT+  linearize() at every update, however late, and newton() + step() with the newest state at every control
 *         sample in between.
 *
 * Input u (4): total thrust [N], then the three body rates [rad/s] (BodyRates) or body torques [N m] (Torques).
 * Rotor thrusts are the Torques version followed by Mixer. The two are the same law as long as alpha is one number.
 */

#pragma once

#include <matrix/math.hpp>

namespace nrt
{

using Vector4f = matrix::Vector<float, 4>;

enum class Input { BodyRates, Torques };

struct State {
	matrix::Vector3f p;      ///< position, NED [m]
	matrix::Vector3f v;      ///< velocity, NED [m/s]
	matrix::Quatf q;         ///< attitude, body FRD to NED
	matrix::Vector3f w;      ///< body rates, FRD [rad/s], used by Torques only
};

struct Params {
	float mass{1.f};                          ///< [kg]
	float gravity{9.81f};                     ///< [m/s^2]
	matrix::Vector3f inertia{1.f, 1.f, 1.f};  ///< [kg m^2]
	float damping{0.f};                       ///< [1/s] the vehicle subtracts the torque damping * J * w, Torques only
	float damping_yaw{0.f};                   ///< [1/s] the same for the third axis. 0: equal to damping

	float dampingOf(int axis) const { return axis == 2 && damping_yaw > 0.f ? damping_yaw : damping; }
};

/** Prediction and its derivatives at the state and input of one update. Everything NRT+ needs until the next one. */
struct Linearization {
	State x;
	Vector4f u;
	float T{0.f};
	Vector4f y;                      ///< predicted output
	matrix::Matrix<float, 4, 3> yq;  ///< dy / d(attitude error in the body frame)
	matrix::Matrix<float, 4, 3> yw;  ///< dy / d(body rates), zero for BodyRates
	matrix::SquareMatrix<float, 4> gu;      ///< dy / du
	matrix::SquareMatrix<float, 4> gu_inv;
	float cond{0.f};                 ///< condition number of gu in the infinity norm

	// The same prediction seen from the body at the start. It depends on the body rates and torques only, see newtonInBodyFrame().
	matrix::Vector3f lift;           ///< double integral of the thrust axis over T [s^2]
	matrix::Matrix<float, 3, 6> lift_in;    ///< its derivative by the input (columns 0 to 2) and by the body rates (3 to 5, Torques only)
	matrix::Quatf turn;              ///< rotation over T
	matrix::Matrix<float, 3, 6> turn_in;    ///< derivative of that rotation, in the body frame at T
};

/** Predicts over T with RK4. Returns false, and leaves out unusable, if G_u cannot be inverted. */
bool linearize(Input input, const Params &params, const State &x, const Vector4f &u, float T, int rk4_steps,
	       Linearization &out);

/**
 * Newton direction G_u^-1 e for the newest state x and input u.
 * @param target target r(t+T), minus the displacement T^2/2 * d of an estimated acceleration disturbance d
 */
Vector4f newton(const Linearization &lin, const State &x, const Vector4f &u, const Vector4f &target);

/**
 * The same with the linearization turned by the change of heading since it was made. The equations of motion do not depend on the
 * heading, so the turn is exact. With the hover at zero yaw this is a constant gain in the frame of the current heading.
 */
Vector4f newtonInHeadingFrame(const Linearization &lin, const State &x, const Vector4f &u, const Vector4f &target);

/**
 * NRT direction that uses the present attitude, thrust, position and velocity exactly, and the linearization only for the body rates and
 * torques. The displacement over T is T v + g T^2/2 - F/m R lift, and lift does not depend on R or F. An old update can therefore be
 * wrong only through the rates. Leaves out the yaw, and brings the third rate (or torque) to zero, while the thrust axis at T is more
 * than 78 deg from the vertical, where the yaw does not react to it.
 */
bool newtonInBodyFrame(const Params &params, const Linearization &lin, const State &x, const Vector4f &u, const Vector4f &target, Vector4f &out);

/** linearize() for newtonInBodyFrame(), which does not need an invertible G_u. */
bool linearizeInBodyFrame(Input input, const Params &params, const State &x, const Vector4f &u, float T, int rk4_steps, Linearization &out);

/**
 * How far the vehicle is from the point of a linearization, squared: the angle between the thrust axes [rad], the difference of the
 * rotations predicted over T [rad] and the relative difference of the thrusts. Position, velocity and heading do not count, because
 * the equations of motion do not depend on them (use newtonInHeadingFrame()).
 */
float distance2(Input input, const Params &params, const Linearization &lin, const State &x, const Vector4f &u);

/** Exact solution of the flow over dt for a frozen target. Does not overshoot for any dt. */
Vector4f step(const Vector4f &u, const Vector4f &direction, const Vector4f &alpha, float dt);

/** The same for a full matrix of speedups, udot = A (G_u^-1 e). */
Vector4f step(const Vector4f &u, const Vector4f &direction, const matrix::SquareMatrix<float, 4> &alpha, float dt);

/**
 * Observer for a constant acceleration disturbance: a wrong mass, wind or a push. Both poles at -bandwidth.
 * The predicted position shifts by T^2/2 times the estimate, see newton().
 */
class DisturbanceObserver
{
public:
	void reset(const matrix::Vector3f &v) { _v = v; _d.setZero(); }

	/** @param thrust total thrust command [N] */
	void update(const Params &params, const State &x, float thrust, float bandwidth, float dt);

	const matrix::Vector3f &disturbance() const { return _d; }

private:
	matrix::Vector3f _v;
	matrix::Vector3f _d;
};

/** Maps [thrust, torques] to four rotor thrusts. Yaw torque gives way first when a rotor saturates. */
class Mixer
{
public:
	/** Rotor positions in the body frame [m]. yaw_arm: yaw torque per Newton with its sign [m]. */
	bool configure(const float pos_x[4], const float pos_y[4], const float yaw_arm[4], float min, float max);

	Vector4f toRotors(const Vector4f &wrench) const { return Vector4f(_unmix * wrench); }
	Vector4f toWrench(const Vector4f &rotors) const { return Vector4f(_mix * rotors); }

	/** Closest wrench by the rule above. A feasible wrench is returned unchanged. */
	Vector4f limit(const Vector4f &wrench) const;

	/** The same for an input of which the vehicle subtracts `internal` (the damping torque) before the rotors: only the rest is limited. */
	Vector4f limit(const Vector4f &input, const Vector4f &internal) const { return limit(Vector4f(input - internal)) + internal; }

private:
	matrix::SquareMatrix<float, 4> _mix;
	matrix::SquareMatrix<float, 4> _unmix;
	float _min{0.f};
	float _max{0.f};
};

} // namespace nrt
