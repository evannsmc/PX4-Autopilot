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
 * @file Indi.hpp
 *
 * Incremental nonlinear dynamic inversion (INDI) as the inner loop of the MPC, to compare the
 * flow with. After Sun et al., "A Comparative Study of Nonlinear MPC and Differential-Flatness-
 * Based Control for Quadrotor Agile Flight", IEEE T-RO 2022, eqs. (32) to (35):
 *
 *   T, alpha  = collective thrust and angular acceleration of the planned rotor thrusts
 *   tau       = tau_f + J (alpha + K (w_plan - w) - wdot_f)
 *   u         = the rotor thrusts that produce T and tau
 *
 * tau_f is the torque of the measured rotor speeds and wdot_f the measured angular acceleration,
 * both behind the same second-order Butterworth filter, so that their delays match. Torques the
 * model does not know are in wdot_f but not in tau_f, and thus cancel. What the filters cannot
 * match is a delay before them, e.g. if the rotor speeds are reported before the rotors reach them,
 * as in Gazebo: delay_s holds tau back by it. Without this, the loop oscillates.
 *
 * Two differences from the paper: K = 0 there, as its MPC runs at 100 Hz; with rare solves, the
 * planned rates need feedback. And the torque from accelerating the rotors is neglected.
 */

#pragma once

#include "PgfModel.hpp"

#include <lib/mathlib/math/filter/LowPassFilter2p.hpp>

namespace pgf
{

struct IndiConfig {
	float cutoff_hz{12.f};     ///< of the filters
	float delay_s{0.f};        ///< of the angular acceleration behind the reported rotor speeds
	float tau_up_s{0.f};       ///< lag of the rotors behind the reported speeds, when these are commands
	float tau_down_s{0.f};     ///< likewise, while slowing down
	float k_xy{0.f};           ///< [1/s] feedback on the roll and pitch rate
	float k_z{0.f};            ///< [1/s] feedback on the yaw rate
	float u_min{0.f};          ///< [N] per rotor
	float u_max{0.f};
};

class Indi
{
public:
	/** Resets the filters, so not for every step. */
	void configure(const Model &model, const IndiConfig &cfg, float sample_hz);

	/** Every gyro sample, also while another controller flies, so that the filters are settled. */
	void measure(const matrix::Vector3f &w, const InputVector &u_measured, float dt);

	/** The rotor thrusts, for the newest measurement. d_w: disturbance in the model of the MPC. */
	InputVector update(const InputVector &u_plan, const matrix::Vector3f &w_plan, const matrix::Vector3f &w,
			   const matrix::Vector3f &d_w = {}) const;

	/** Rotor thrusts for a collective thrust and torque. At the limits, yaw torque is given up
	 *  first, then the collective thrust, so that roll and pitch keep their torque. */
	InputVector allocate(float thrust, const matrix::Vector3f &torque) const;

	const matrix::Vector3f &angularAcceleration() const { return _wdot_f; }

private:
	Model _model{};
	IndiConfig _cfg{};
	matrix::SquareMatrix<float, NU> _alloc_inv{};
	math::LowPassFilter2p<matrix::Vector3f> _w_filter{};
	math::LowPassFilter2p<matrix::Vector3f> _torque_filter{};
	static constexpr int kMaxDelay = 32;
	matrix::Vector3f _delayed[kMaxDelay] {};   ///< the newest torques, a ring
	int _newest{0};
	int _delay{0};                             ///< [samples]
	matrix::Vector3f _w_f{};
	matrix::Vector3f _wdot_f{};
	matrix::Vector3f _torque_f{};
	InputVector _speed{};                      ///< [sqrt(N)] rotor speeds with the lag
	bool _first{true};
};

} // namespace pgf
