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


#include "Indi.hpp"

#include <mathlib/mathlib.h>

namespace pgf
{

void Indi::configure(const Model &model, const IndiConfig &cfg, float sample_hz)
{
	_model = model;
	_cfg = cfg;
	matrix::SquareMatrix<float, NU> alloc;

	for (int i = 0; i < NU; i++) {
		InputVector unit{};
		unit(i) = 1.f;
		const matrix::Vector3f t = model.torque(unit);
		alloc(0, i) = 1.f;

		for (int k = 0; k < 3; k++) {
			alloc(k + 1, i) = t(k);
		}
	}

	_alloc_inv = matrix::inv(alloc);
	_w_filter.set_cutoff_frequency(sample_hz, cfg.cutoff_hz);
	_torque_filter.set_cutoff_frequency(sample_hz, cfg.cutoff_hz);
	_delay = math::constrain(static_cast<int>(lroundf(cfg.delay_s * sample_hz)), 0, kMaxDelay - 1);
	_first = true;
}

void Indi::measure(const matrix::Vector3f &w, const InputVector &u_measured, float dt)
{
	InputVector acting;

	for (int i = 0; i < NU; i++) {      // the speed lags, and the thrust is its square
		const float reported = sqrtf(math::max(u_measured(i), 0.f));
		const float tau = (reported > _speed(i)) ? _cfg.tau_up_s : _cfg.tau_down_s;
		_speed(i) = (_first || tau < 1e-4f) ? reported : _speed(i) + (reported - _speed(i)) * (1.f - expf(-dt / tau));
		acting(i) = _speed(i) * _speed(i);
	}

	const matrix::Vector3f newest = _model.torque(acting);

	if (_first) {
		for (auto &t : _delayed) { t = newest; }
	}

	_newest = (_newest + 1) % kMaxDelay;
	_delayed[_newest] = newest;
	const matrix::Vector3f torque = _delayed[(_newest + kMaxDelay - _delay) % kMaxDelay];

	if (_first) {
		_w_f = _w_filter.reset(w);
		_torque_f = _torque_filter.reset(torque);
		_wdot_f.setZero();
		_first = false;
		return;
	}

	const matrix::Vector3f previous = _w_f;
	_w_f = _w_filter.apply(w);
	_torque_f = _torque_filter.apply(torque);

	if (dt > 0.f) {
		_wdot_f = (_w_f - previous) / dt;
	}
}

InputVector Indi::update(const InputVector &u_plan, const matrix::Vector3f &w_plan, const matrix::Vector3f &w,
			 const matrix::Vector3f &d_w) const
{
	const matrix::Vector3f J = _model.inertia();
	const matrix::Vector3f alpha = (_model.torque(u_plan) - w.cross(J.emult(w))).edivide(J) + d_w;
	const matrix::Vector3f k(_cfg.k_xy, _cfg.k_xy, _cfg.k_z);
	const matrix::Vector3f torque = _torque_f + J.emult(alpha + k.emult(w_plan - w) - _wdot_f);
	return allocate(u_plan(0) + u_plan(1) + u_plan(2) + u_plan(3), torque);
}

InputVector Indi::allocate(float thrust, const matrix::Vector3f &torque) const
{
	auto rotors = [this](float t, float x, float y, float z) {
		const float v[NU] = {t, x, y, z};
		return InputVector(_alloc_inv * InputVector(v));
	};
	const InputVector base = rotors(thrust, torque(0), torque(1), 0.f);
	const InputVector yaw = rotors(0.f, 0.f, 0.f, torque(2));

	// The largest part of the yaw torque that fits
	float part = 1.f;

	for (int i = 0; i < NU; i++) {
		if (yaw(i) > FLT_EPSILON) {
			part = math::min(part, (_cfg.u_max - base(i)) / yaw(i));

		} else if (yaw(i) < -FLT_EPSILON) {
			part = math::min(part, (_cfg.u_min - base(i)) / yaw(i));
		}
	}

	InputVector u = base + yaw * math::max(part, 0.f);

	// Move all rotors together into the limits
	const float above = u.max() - _cfg.u_max;
	const float below = _cfg.u_min - u.min();
	const float shift = (above > 0.f && below > 0.f) ? 0.5f * (below - above)
			    : (above > 0.f) ? -math::min(above, u.min() - _cfg.u_min)
			    : (below > 0.f) ? math::min(below, _cfg.u_max - u.max()) : 0.f;

	for (int i = 0; i < NU; i++) {
		u(i) = math::constrain(u(i) + shift, _cfg.u_min, _cfg.u_max);
	}

	return u;
}

} // namespace pgf
