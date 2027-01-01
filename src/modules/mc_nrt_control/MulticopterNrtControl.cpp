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

#include "MulticopterNrtControl.hpp"

#include <drivers/drv_hrt.h>
#include <lib/pgf/PgfModel.hpp>
#include <mathlib/mathlib.h>

using matrix::Vector3f;
using nrt::Vector4f;

static constexpr float MIN_DT = 2e-4f;
static constexpr float MAX_DT = 2e-2f;
static constexpr float LEVEL_GAIN = 4.f;      ///< [1/s] without a position: turn the thrust upright

MulticopterNrtControl::MulticopterNrtControl() :
	ModuleParams(nullptr),
	px4::WorkItem(MODULE_NAME, px4::wq_configurations::rate_ctrl),
	_loop_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": cycle")),
	_update_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": update")),
	_refresh_perf(perf_alloc(PC_ELAPSED, MODULE_NAME": refresh"))
{
	updateParameters();
}

MulticopterNrtControl::~MulticopterNrtControl()
{
	perf_free(_loop_perf);
	perf_free(_update_perf);
	perf_free(_refresh_perf);
}

bool MulticopterNrtControl::init()
{
	_status_pub.advertise();     // the logger records only topics that exist when it starts

	if (!_angular_velocity_sub.registerCallback()) {
		PX4_ERR("callback registration failed");
		return false;
	}

	return true;
}

void MulticopterNrtControl::updateParameters()
{
	updateParams();
	_model.mass = _param_nrt_mass.get();

	if (!_engaged) {
		_input = _param_nrt_input.get() == 1 ? nrt::Input::Torques : nrt::Input::BodyRates;
		_lag = rotors() ? 0.f : _param_nrt_lag.get();
		_lag_yaw = _param_nrt_lag_y.get() > 0.f ? _param_nrt_lag_y.get() : _lag;
	}

	if (_lag > 0.f) {
		// w' = (w_command - w) / lag is the model with torques, for a unit inertia, the damping 1 / lag and the torque w_command / lag
		_model.inertia = Vector3f(1.f, 1.f, 1.f);
		_model.damping = 1.f / _lag;
		_model.damping_yaw = 1.f / _lag_yaw;

	} else {
		_model.inertia = Vector3f(_param_nrt_ixx.get(), _param_nrt_iyy.get(), _param_nrt_izz.get());
		_model.damping = _param_nrt_damp.get();
		_model.damping_yaw = 0.f;
	}

	_alpha(0) = rotors() ? _param_nrt_alpha.get() : _param_nrt_alpha_f.get();
	_alpha(1) = _alpha(2) = _alpha(3) = _param_nrt_alpha.get();

	// Given for thrust [N] and commanded rates [rad/s] or angular accelerations [rad/s^2], used in the units of _u
	const float entries[16] = {
		_param_nrt_a00.get(), _param_nrt_a01.get(), _param_nrt_a02.get(), _param_nrt_a03.get(),
		_param_nrt_a10.get(), _param_nrt_a11.get(), _param_nrt_a12.get(), _param_nrt_a13.get(),
		_param_nrt_a20.get(), _param_nrt_a21.get(), _param_nrt_a22.get(), _param_nrt_a23.get(),
		_param_nrt_a30.get(), _param_nrt_a31.get(), _param_nrt_a32.get(), _param_nrt_a33.get()
	};
	float unit[4] = {1.f, 1.f, 1.f, 1.f};

	if (rotors()) { for (int i = 0; i < 3; i++) { unit[1 + i] = _model.inertia(i); } }

	if (_lag > 0.f) { for (int i = 0; i < 3; i++) { unit[1 + i] = 1.f / lagOf(i); } }

	for (int i = 0; i < 4; i++) { for (int j = 0; j < 4; j++) { _full(i, j) = entries[4 * i + j] * unit[i] / unit[j]; } }

	const float x[4] = {_param_ca_rotor0_px.get(), _param_ca_rotor1_px.get(), _param_ca_rotor2_px.get(), _param_ca_rotor3_px.get()};
	const float y[4] = {_param_ca_rotor0_py.get(), _param_ca_rotor1_py.get(), _param_ca_rotor2_py.get(), _param_ca_rotor3_py.get()};
	const float spin[4] = {_param_ca_rotor0_km.get(), _param_ca_rotor1_km.get(), _param_ca_rotor2_km.get(), _param_ca_rotor3_km.get()};
	float yaw_arm[4];

	bool metres = true;     // many airframes of PX4 give only the directions, as +-1

	for (int i = 0; i < 4; i++) {
		yaw_arm[i] = spin[i] > 0.f ? _param_nrt_km.get() : -_param_nrt_km.get();
		metres = metres && fabsf(x[i]) < .95f && fabsf(y[i]) < .95f;
	}

	_mixer_ok = metres && _mixer.configure(x, y, yaw_arm, _param_nrt_umin.get(), _param_nrt_umax.get())
		    && _model.inertia.min() > 0.f;
}

bool MulticopterNrtControl::assembleState(nrt::State &x)
{
	vehicle_attitude_s att;
	vehicle_angular_velocity_s rates;
	vehicle_local_position_s pos;

	if (!_attitude_sub.copy(&att) || !_angular_velocity_sub.copy(&rates)) { return false; }

	x.q = matrix::Quatf(att.q);
	x.q.normalize();
	x.w = Vector3f(rates.xyz);
	_timestamp_sample = rates.timestamp_sample;

	if (!_local_position_sub.copy(&pos) || !pos.xy_valid || !pos.z_valid || !pos.v_xy_valid || !pos.v_z_valid) {
		return false;
	}

	x.p = Vector3f(pos.x, pos.y, pos.z);
	x.v = Vector3f(pos.vx, pos.vy, pos.vz);
	return x.p.isAllFinite() && x.v.isAllFinite() && x.q.isAllFinite();
}

void MulticopterNrtControl::engage(const nrt::State &x, hrt_abstime now)
{
	for (int i = 0; i < 3; i++) { _origin(i) = x.p(i); }

	_origin(3) = matrix::Eulerf(x.q).psi();
	_start = now;
	_next_sample = now;
	_seed = 1u + static_cast<uint32_t>(_param_nrt_seed.get()) * 7919u;
	_have_update = false;
	_direction.setZero();
	_u.setZero();
	_u(0) = _model.mass * _model.gravity;
	_command = _u;
	_observer.reset(x.v);

	for (Update &update : _link) { update.arrives = 0; }

	if (constantGain()) {
		// The hover, whose prediction is exact for ever, with the yaw of the start or, for a gain that turns with the vehicle, at zero yaw
		nrt::State hover{};
		hover.q = matrix::Quatf(matrix::Eulerf(0.f, 0.f, _param_nrt_mode.get() == TurningGain ? 0.f : _origin(3)));
		_have_update = (bodyFrame() ? nrt::linearizeInBodyFrame : nrt::linearize)(model(), _model, hover, _u, _param_nrt_t.get(), _param_nrt_steps.get(),
					      _update.lin);
		_update.sampled = now;
	}

	if (nearest()) { nrt::linearize(model(), _model, nrt::State{}, _u, _param_nrt_t.get(), _param_nrt_steps.get(), _hover); }
}

Vector4f MulticopterNrtControl::reference(hrt_abstime now, float ahead) const
{
	return _origin + nrt::trajectory(static_cast<nrt::Path>(_param_nrt_path.get()), _param_nrt_speed.get(),
					 (now - _start) * 1e-6f + ahead);
}

Vector4f MulticopterNrtControl::target(hrt_abstime now) const
{
	const float T = _param_nrt_t.get();
	Vector4f out = reference(now, T);

	if (_param_nrt_est.get() > 0.f) {
		for (int i = 0; i < 3; i++) { out(i) -= .5f * T * T * _observer.disturbance()(i); }
	}

	return out;
}

float MulticopterNrtControl::random()
{
	_seed = _seed * 1664525u + 1013904223u;     // repeatable, see NRT_SEED
	return (_seed >> 8) / 16777216.f;
}

void MulticopterNrtControl::sample(const nrt::State &x, hrt_abstime now)
{
	if (constantGain() || now < _next_sample) { return; }

	const hrt_abstime period = static_cast<hrt_abstime>(1e6f / math::max(_param_nrt_rate.get(), 1.f));
	_next_sample += period;

	if (_next_sample <= now) { _next_sample = now + 1; }     // a rate above that of the gyro, or a pause

	perf_begin(_update_perf);
	const bool ok = (bodyFrame() ? nrt::linearizeInBodyFrame : nrt::linearize)(model(), _model, x, _u, _param_nrt_t.get(), _param_nrt_steps.get(), _new.lin);
	perf_end(_update_perf);

	if (!ok) {
		_flags |= nrt_status_s::FLAG_SINGULAR;
		return;
	}

	if (!bodyFrame()) {
		_new.direction = nrt::newton(_new.lin, x, _u, target(now));

	} else if (!nrt::newtonInBodyFrame(_model, _new.lin, x, _u, target(now), _new.direction)) {
		_flags |= nrt_status_s::FLAG_SINGULAR;
		return;
	}

	_new.sampled = now;

	// Always draw both numbers, so that the losses do not depend on the other settings
	const float luck = random();
	const float extra = random();

	if (luck < _param_nrt_loss.get()) { return; }

	_new.arrives = now + static_cast<hrt_abstime>((_param_nrt_dly.get() + extra * _param_nrt_jit.get()) * 1e3f);

	int slot = 0;       // an empty one, otherwise the oldest

	for (int i = 0; i < LINK_SIZE; i++) {
		if (_link[i].arrives == 0) { slot = i; break; }

		if (_link[i].sampled < _link[slot].sampled) { slot = i; }
	}

	_link[slot] = _new;
}

bool MulticopterNrtControl::receive(hrt_abstime now)
{
	bool received = false;

	for (Update &update : _link) {
		if (update.arrives != 0 && update.arrives <= now) {
			if (!_have_update || update.sampled > _update.sampled) {
				_update = update;
				_have_update = true;
				received = true;
				_updates++;
			}

			update.arrives = 0;
		}
	}

	return received;
}

Vector4f MulticopterNrtControl::damping(const Vector3f &w) const
{
	Vector4f out;
	out.setZero();

	if (rotors()) { for (int i = 0; i < 3; i++) { out(1 + i) = _model.dampingOf(i) * _model.inertia(i) * w(i); } }

	return out;
}

Vector4f MulticopterNrtControl::limit(const Vector4f &u, const Vector3f &w)
{
	if (rotors()) {
		const Vector4f feasible = _mixer.limit(u, damping(w));      // the rotors deliver the input without the damping

		if (Vector4f(feasible - u).norm() > 1e-4f) { _flags |= nrt_status_s::FLAG_LIMITED; }

		return feasible;
	}

	Vector4f out;
	out(0) = math::constrain(u(0), _param_nrt_fmin.get(), _param_nrt_fmax.get());

	for (int i = 1; i < 4; i++) {
		const float largest = _param_nrt_wmax.get() / (_lag > 0.f ? lagOf(i - 1) : 1.f);
		out(i) = math::constrain(u(i), -largest, largest);
	}

	for (int i = 0; i < 4; i++) {
		if (fabsf(out(i) - u(i)) > 0.f) { _flags |= nrt_status_s::FLAG_LIMITED; }
	}

	return out;
}

Vector4f MulticopterNrtControl::command(const Vector4f &u, const Vector3f &w)
{
	if (!rotors()) {
		Vector4f out = u;

		if (_lag > 0.f) { for (int i = 1; i < 4; i++) { out(i) *= lagOf(i - 1); } }

		return out;
	}

	return limit(u, w) - damping(w);
}

float MulticopterNrtControl::motorCommand(float thrust) const
{
	return pgf::thrustToNormalized(thrust, _param_nrt_thr_a.get(), _param_nrt_thr_b.get(), _param_nrt_thr_c.get());
}

void MulticopterNrtControl::publishRotors(const Vector4f &wrench)
{
	const Vector4f thrusts = _mixer.toRotors(wrench);
	actuator_motors_s motors{};
	motors.timestamp_sample = _timestamp_sample;
	float collective = 0.f;

	for (int i = 0; i < actuator_motors_s::NUM_CONTROLS; i++) {
		motors.control[i] = i < 4 ? motorCommand(thrusts(i)) : NAN;

		if (i < 4) { collective += motors.control[i] / 4.f; }
	}

	motors.timestamp = hrt_absolute_time();
	_actuator_motors_pub.publish(motors);

	// The mixer is off, and without this the land detector sees no thrust and declares a landing in the air
	vehicle_thrust_setpoint_s thrust{};
	thrust.timestamp_sample = _timestamp_sample;
	thrust.xyz[2] = -collective;
	thrust.timestamp = motors.timestamp;
	_thrust_setpoint_pub.publish(thrust);
}

void MulticopterNrtControl::publishRates(const Vector4f &u)
{
	vehicle_rates_setpoint_s setpoint{};
	setpoint.roll = u(1);
	setpoint.pitch = u(2);
	setpoint.yaw = u(3);
	setpoint.thrust_body[2] = -motorCommand(u(0) / 4.f);
	setpoint.timestamp = hrt_absolute_time();
	_rates_setpoint_pub.publish(setpoint);
}

void MulticopterNrtControl::publishStatus(const nrt::State &x, hrt_abstime now)
{
	nrt_status_s status{};
	status.timestamp_sample = _timestamp_sample;
	status.updates = _updates;
	status.age_ms = _have_update ? (now - _update.sampled) * 1e-3f : -1.f;
	status.cond = _have_update ? _update.lin.cond : -1.f;
	const Vector4f r = reference(now, 0.f);
	const Vector4f r_ahead = target(now);

	for (int i = 0; i < 4; i++) {
		status.reference[i] = r(i);
		status.position[i] = i < 3 ? x.p(i) : matrix::Eulerf(x.q).psi();
		status.target[i] = r_ahead(i);
		status.direction[i] = _direction(i);
		status.u[i] = rotors() ? _u(i) : _command(i);
	}

	_observer.disturbance().copyTo(status.disturbance);
	status.flags = _flags;
	status.timestamp = hrt_absolute_time();
	_status_pub.publish(status);
}

void MulticopterNrtControl::Run()
{
	if (should_exit()) {
		_angular_velocity_sub.unregisterCallback();
		exit_and_cleanup();
		return;
	}

	perf_begin(_loop_perf);

	if (_parameter_update_sub.updated()) {
		parameter_update_s parameter_update;
		_parameter_update_sub.copy(&parameter_update);
		updateParameters();
	}

	const hrt_abstime now = hrt_absolute_time();
	_flags = 0;

#if defined(__PX4_POSIX)

	if (_param_nrt_sim_hb.get() && now - _last_heartbeat > 50_ms) {
		offboard_control_mode_s heartbeat{};
		heartbeat.body_rate = !rotors();
		heartbeat.direct_actuator = rotors();
		heartbeat.timestamp = now;
		_heartbeat_pub.publish(heartbeat);
		_last_heartbeat = now;
	}

#endif

	nrt::State x{};
	const bool state_ok = assembleState(x);

	vehicle_control_mode_s mode{};
	offboard_control_mode_s offboard{};
	_control_mode_sub.copy(&mode);
	_offboard_control_mode_sub.copy(&offboard);
	// Commander decides when to let go of the motors, not the heartbeat: in between, nobody else is flying
	const bool kind_ok = rotors() ? _mixer_ok && (offboard.direct_actuator || _engaged) && !mode.flag_control_allocation_enabled
			     : offboard.body_rate && mode.flag_control_rates_enabled && !mode.flag_control_attitude_enabled;
	const bool allowed = mode.flag_armed && mode.flag_control_offboard_enabled && kind_ok
			     && _param_nrt_thr_b.get() > 0.f;

	const float dt = math::constrain((_timestamp_sample - _last_sample) * 1e-6f, MIN_DT, MAX_DT);
	_last_sample = _timestamp_sample;

	if (!allowed || (!_engaged && !state_ok)) {
		_engaged = false;
		_flags = state_ok ? 0 : nrt_status_s::FLAG_STATE_INVALID;
		perf_end(_loop_perf);
		return;
	}

	if (!_engaged) {
		engage(x, now);
		_engaged = true;
	}

	_flags |= nrt_status_s::FLAG_ENGAGED;

	if (!state_ok) {
		// Nobody else commands the vehicle in this mode. The attitude is enough to stay upright.
		const Vector3f up = x.q.rotateVectorInverse(Vector3f(0.f, 0.f, 1.f));
		_flags |= nrt_status_s::FLAG_STATE_INVALID;
		_u(0) = _model.mass * _model.gravity;
		_u(1) = LEVEL_GAIN * -up(1);
		_u(2) = LEVEL_GAIN * up(0);
		_u(3) = 0.f;

		if (model() == nrt::Input::Torques) {     // torques that lead to these rates against the damping
			for (int i = 0; i < 3; i++) { _u(1 + i) *= _model.dampingOf(i) * _model.inertia(i); }
		}

		_u = limit(_u, x.w);

	} else {
		if (_param_nrt_est.get() > 0.f) { _observer.update(_model, x, _command(0), _param_nrt_est.get(), dt); }

		sample(x, now);
		const bool received = receive(now);

		if (!_have_update) {
			_flags |= nrt_status_s::FLAG_NO_UPDATE;

		} else if (_param_nrt_mode.get() == Hold) {
			if (received) {
				// As published: one Euler step over the period of the updates
				const float period = math::max(1.f / math::max(_param_nrt_rate.get(), 1.f), dt);
				_direction = _update.direction;
				_u = limit(_u + (_param_nrt_full.get() ? Vector4f(_full * _direction) : _direction.emult(_alpha)) * period, x.w);
			}

		} else {
			perf_begin(_refresh_perf);
			const bool hover = nearest() && nrt::distance2(model(), _model, _hover, x, _u) < nrt::distance2(model(), _model, _update.lin, x, _u);

			if (hover) { _flags |= nrt_status_s::FLAG_HOVER_LINEARIZATION; }

			_direction = hover ? nrt::newtonInHeadingFrame(_hover, x, _u, target(now))
				     : _param_nrt_mode.get() == TurningGain || _param_nrt_turn.get() == 1 ? nrt::newtonInHeadingFrame(_update.lin, x, _u, target(now))
				     : nrt::newton(_update.lin, x, _u, target(now));

			if (bodyFrame() && !nrt::newtonInBodyFrame(_model, _update.lin, x, _u, target(now), _direction)) {
				_flags |= nrt_status_s::FLAG_SINGULAR;
				_direction.setZero();
			}

			_u = limit(_param_nrt_full.get() ? nrt::step(_u, _direction, _full, dt) : nrt::step(_u, _direction, _alpha, dt), x.w);
			perf_end(_refresh_perf);
		}
	}

	_command = command(_u, x.w);

	if (rotors()) { publishRotors(_command); } else { publishRates(_command); }

	publishStatus(x, now);
	perf_end(_loop_perf);
}

int MulticopterNrtControl::task_spawn(int argc, char *argv[])
{
	MulticopterNrtControl *instance = new MulticopterNrtControl();

	if (instance) {
		_object.store(instance);
		_task_id = task_id_is_work_queue;

		if (instance->init()) { return PX4_OK; }

	} else {
		PX4_ERR("alloc failed");
	}

	delete instance;
	_object.store(nullptr);
	_task_id = -1;
	return PX4_ERROR;
}

int MulticopterNrtControl::custom_command(int argc, char *argv[])
{
	return print_usage("unknown command");
}

int MulticopterNrtControl::print_status()
{
	PX4_INFO("%s, %s, %u updates", _engaged ? "engaged" : "not engaged", _param_nrt_mode.get() == Hold ? "NRT" :
		 _param_nrt_mode.get() == Plus ? "NRT+" : _param_nrt_mode.get() == TurningGain ? "constant gain, turning" : "constant gain", (unsigned)_updates);
	PX4_INFO("u: %.2f N, %.3f %.3f %.3f %s", (double)_u(0), (double)_u(1), (double)_u(2), (double)_u(3), rotors() ? "N m" : "rad/s");

	if (_param_nrt_input.get() == 1 && !_mixer_ok) { PX4_WARN("rotor thrusts need CA_ROTORn_PX and _PY in metres, and the inertia"); }

	perf_print_counter(_loop_perf);
	perf_print_counter(_update_perf);
	perf_print_counter(_refresh_perf);
	return 0;
}

int MulticopterNrtControl::print_usage(const char *reason)
{
	if (reason) { PX4_WARN("%s\n", reason); }

	PRINT_MODULE_DESCRIPTION(
		R"DESCR_STR(
### Description
Newton-Raphson tracking (NRT) and NRT+ with total thrust and body rates.

Commands the vehicle only while it is armed in offboard mode with body rate control. NRT_MODE chooses the controller.
)DESCR_STR");

	PRINT_MODULE_USAGE_NAME("mc_nrt_control", "controller");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

extern "C" __EXPORT int mc_nrt_control_main(int argc, char *argv[])
{
	return MulticopterNrtControl::main(argc, argv);
}
