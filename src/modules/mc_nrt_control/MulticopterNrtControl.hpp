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
 * @file MulticopterNrtControl.hpp
 *
 * NRT and NRT+ inside PX4, at the rate of the gyro. The mathematics is in src/lib/nrt.
 *
 * An update is one prediction with its derivatives, at NRT_RATE. NRT takes one step when it arrives and holds the
 * input. NRT+ refreshes the Newton direction with the newest state at every gyro sample until the next one arrives.
 * NRT_DLY, NRT_JIT and NRT_LOSS treat the updates as if they came from a companion computer over a bad link.
 *
 * Output, only while armed in offboard mode:
 *   NRT_INPUT 0   vehicle_rates_setpoint for mc_rate_control, under body rate control
 *   NRT_INPUT 1   actuator_motors, under direct actuator control, where the controllers and the mixer of PX4 are off.
 *                 The law works with total thrust and torques and maps them to the rotors, with one gain NRT_ALPHA.
 */

#pragma once

#include <lib/nrt/Nrt.hpp>
#include <lib/perf/perf_counter.h>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/module_params.h>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/SubscriptionCallback.hpp>
#include <uORB/SubscriptionInterval.hpp>
#include <uORB/topics/actuator_motors.h>
#include <uORB/topics/nrt_status.h>
#include <uORB/topics/offboard_control_mode.h>
#include <uORB/topics/parameter_update.h>
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_control_mode.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/vehicle_thrust_setpoint.h>

#include "Trajectory.hpp"

using namespace time_literals;

class MulticopterNrtControl : public ModuleBase<MulticopterNrtControl>, public ModuleParams, public px4::WorkItem
{
public:
	MulticopterNrtControl();
	~MulticopterNrtControl() override;

	/** @see ModuleBase */
	static int task_spawn(int argc, char *argv[]);
	static int custom_command(int argc, char *argv[]);
	static int print_usage(const char *reason = nullptr);
	int print_status() override;

	bool init();

private:
	enum Mode : int32_t { Hold = 0, Plus = 1, ConstantGain = 2, TurningGain = 3 };
	/** NRT+ goes back to the hover linearization while the vehicle is closer to the hover than to the last update */
	bool nearest() const { return _param_nrt_mode.get() == Plus && _param_nrt_near.get() == 1; }
	bool bodyFrame() const { return _param_nrt_turn.get() == 2; }
	bool constantGain() const { return _param_nrt_mode.get() == ConstantGain || _param_nrt_mode.get() == TurningGain; }

	struct Update {
		nrt::Linearization lin;
		nrt::Vector4f direction;   ///< at the state of the update
		hrt_abstime sampled{0};
		hrt_abstime arrives{0};    ///< 0: empty
	};

	void Run() override;
	void updateParameters();

	bool assembleState(nrt::State &x);

	/** Start from the current state: hover input, no update, reference from here. */
	void engage(const nrt::State &x, hrt_abstime now);

	/** Compute an update if one is due and put it on the emulated link. */
	void sample(const nrt::State &x, hrt_abstime now);

	/** Take the newest update that has arrived. @return true if there is a new one */
	bool receive(hrt_abstime now);

	nrt::Vector4f reference(hrt_abstime now, float ahead) const;
	nrt::Vector4f target(hrt_abstime now) const;
	nrt::Vector4f limit(const nrt::Vector4f &u, const matrix::Vector3f &w);
	nrt::Vector4f damping(const matrix::Vector3f &w) const;
	void publishRates(const nrt::Vector4f &u);
	void publishRotors(const nrt::Vector4f &wrench);

	/** Input kept after an update of the parameters. Changing NRT_INPUT in flight has no effect. */
	bool rotors() const { return _input == nrt::Input::Torques; }

	/** What is commanded for u: u itself, or for the rotors u with the damping. */
	nrt::Vector4f command(const nrt::Vector4f &u, const matrix::Vector3f &w);

	/** Model of the prediction. Body rates with a known lag use the one with torques, see updateParameters(). */
	nrt::Input model() const { return _lag > 0.f ? nrt::Input::Torques : _input; }

	float motorCommand(float thrust) const;
	void publishStatus(const nrt::State &x, hrt_abstime now);
	float random();

	uORB::SubscriptionCallbackWorkItem _angular_velocity_sub{this, ORB_ID(vehicle_angular_velocity)};
	uORB::SubscriptionInterval _parameter_update_sub{ORB_ID(parameter_update), 1_s};
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Subscription _local_position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _control_mode_sub{ORB_ID(vehicle_control_mode)};
	uORB::Subscription _offboard_control_mode_sub{ORB_ID(offboard_control_mode)};

	uORB::Publication<vehicle_rates_setpoint_s> _rates_setpoint_pub{ORB_ID(vehicle_rates_setpoint)};
	uORB::Publication<actuator_motors_s> _actuator_motors_pub{ORB_ID(actuator_motors)};
	uORB::Publication<vehicle_thrust_setpoint_s> _thrust_setpoint_pub{ORB_ID(vehicle_thrust_setpoint)};    // for the land detector
	uORB::Publication<nrt_status_s> _status_pub{ORB_ID(nrt_status)};
	uORB::Publication<offboard_control_mode_s> _heartbeat_pub{ORB_ID(offboard_control_mode)};

	nrt::Input _input{nrt::Input::BodyRates};
	nrt::Params _model{};
	nrt::Mixer _mixer;
	bool _mixer_ok{false};
	nrt::Vector4f _alpha;
	matrix::SquareMatrix<float, 4> _full;   ///< full matrix of speedups, see NRT_FULL
	float _lag{0.f};                        ///< NRT_LAG, kept while engaged
	float _lag_yaw{0.f};                    ///< NRT_LAG_Y or, if that is 0, NRT_LAG
	float lagOf(int axis) const { return axis == 2 ? _lag_yaw : _lag; }
	nrt::DisturbanceObserver _observer;

	static constexpr int LINK_SIZE = 8;     ///< updates under way at most
	Update _link[LINK_SIZE];
	Update _new;                            ///< work space, too large for the stack
	Update _update;                         ///< in use
	bool _have_update{false};
	nrt::Linearization _hover;              ///< at zero yaw, see NRT_NEAR
	uint32_t _updates{0};
	hrt_abstime _next_sample{0};
	uint32_t _seed{1};

	nrt::Vector4f _u;
	nrt::Vector4f _command;                 ///< published last, see command()
	nrt::Vector4f _direction;
	nrt::Vector4f _origin;                  ///< position and yaw at which the reference starts
	hrt_abstime _start{0};
	hrt_abstime _timestamp_sample{0};
	hrt_abstime _last_sample{0};
	hrt_abstime _last_heartbeat{0};
	bool _engaged{false};
	uint8_t _flags{0};

	perf_counter_t _loop_perf;
	perf_counter_t _update_perf;
	perf_counter_t _refresh_perf;

	DEFINE_PARAMETERS(
		(ParamInt<px4::params::NRT_MODE>) _param_nrt_mode,
		(ParamFloat<px4::params::NRT_RATE>) _param_nrt_rate,
		(ParamFloat<px4::params::NRT_ALPHA>) _param_nrt_alpha,
		(ParamFloat<px4::params::NRT_ALPHA_F>) _param_nrt_alpha_f,
		(ParamFloat<px4::params::NRT_T>) _param_nrt_t,
		(ParamInt<px4::params::NRT_STEPS>) _param_nrt_steps,
		(ParamFloat<px4::params::NRT_EST>) _param_nrt_est,
		(ParamInt<px4::params::NRT_TURN>) _param_nrt_turn,
		(ParamInt<px4::params::NRT_NEAR>) _param_nrt_near,
		(ParamFloat<px4::params::NRT_DLY>) _param_nrt_dly,
		(ParamFloat<px4::params::NRT_JIT>) _param_nrt_jit,
		(ParamFloat<px4::params::NRT_LOSS>) _param_nrt_loss,
		(ParamFloat<px4::params::NRT_MASS>) _param_nrt_mass,
		(ParamFloat<px4::params::NRT_FMIN>) _param_nrt_fmin,
		(ParamFloat<px4::params::NRT_FMAX>) _param_nrt_fmax,
		(ParamFloat<px4::params::NRT_WMAX>) _param_nrt_wmax,
		(ParamFloat<px4::params::NRT_THR_A>) _param_nrt_thr_a,
		(ParamFloat<px4::params::NRT_THR_B>) _param_nrt_thr_b,
		(ParamFloat<px4::params::NRT_THR_C>) _param_nrt_thr_c,
		(ParamFloat<px4::params::NRT_LAG>) _param_nrt_lag,
		(ParamFloat<px4::params::NRT_LAG_Y>) _param_nrt_lag_y,
		(ParamBool<px4::params::NRT_FULL>) _param_nrt_full,
		(ParamFloat<px4::params::NRT_A00>) _param_nrt_a00,
		(ParamFloat<px4::params::NRT_A01>) _param_nrt_a01,
		(ParamFloat<px4::params::NRT_A02>) _param_nrt_a02,
		(ParamFloat<px4::params::NRT_A03>) _param_nrt_a03,
		(ParamFloat<px4::params::NRT_A10>) _param_nrt_a10,
		(ParamFloat<px4::params::NRT_A11>) _param_nrt_a11,
		(ParamFloat<px4::params::NRT_A12>) _param_nrt_a12,
		(ParamFloat<px4::params::NRT_A13>) _param_nrt_a13,
		(ParamFloat<px4::params::NRT_A20>) _param_nrt_a20,
		(ParamFloat<px4::params::NRT_A21>) _param_nrt_a21,
		(ParamFloat<px4::params::NRT_A22>) _param_nrt_a22,
		(ParamFloat<px4::params::NRT_A23>) _param_nrt_a23,
		(ParamFloat<px4::params::NRT_A30>) _param_nrt_a30,
		(ParamFloat<px4::params::NRT_A31>) _param_nrt_a31,
		(ParamFloat<px4::params::NRT_A32>) _param_nrt_a32,
		(ParamFloat<px4::params::NRT_A33>) _param_nrt_a33,
		(ParamInt<px4::params::NRT_SEED>) _param_nrt_seed,
		(ParamInt<px4::params::NRT_PATH>) _param_nrt_path,
		(ParamFloat<px4::params::NRT_SPEED>) _param_nrt_speed,
		(ParamBool<px4::params::NRT_SIM_HB>) _param_nrt_sim_hb,
		(ParamInt<px4::params::NRT_INPUT>) _param_nrt_input,
		(ParamFloat<px4::params::NRT_DAMP>) _param_nrt_damp,
		(ParamFloat<px4::params::NRT_IXX>) _param_nrt_ixx,
		(ParamFloat<px4::params::NRT_IYY>) _param_nrt_iyy,
		(ParamFloat<px4::params::NRT_IZZ>) _param_nrt_izz,
		(ParamFloat<px4::params::NRT_KM>) _param_nrt_km,
		(ParamFloat<px4::params::NRT_UMIN>) _param_nrt_umin,
		(ParamFloat<px4::params::NRT_UMAX>) _param_nrt_umax,
		(ParamFloat<px4::params::CA_ROTOR0_PX>) _param_ca_rotor0_px,
		(ParamFloat<px4::params::CA_ROTOR0_PY>) _param_ca_rotor0_py,
		(ParamFloat<px4::params::CA_ROTOR0_KM>) _param_ca_rotor0_km,
		(ParamFloat<px4::params::CA_ROTOR1_PX>) _param_ca_rotor1_px,
		(ParamFloat<px4::params::CA_ROTOR1_PY>) _param_ca_rotor1_py,
		(ParamFloat<px4::params::CA_ROTOR1_KM>) _param_ca_rotor1_km,
		(ParamFloat<px4::params::CA_ROTOR2_PX>) _param_ca_rotor2_px,
		(ParamFloat<px4::params::CA_ROTOR2_PY>) _param_ca_rotor2_py,
		(ParamFloat<px4::params::CA_ROTOR2_KM>) _param_ca_rotor2_km,
		(ParamFloat<px4::params::CA_ROTOR3_PX>) _param_ca_rotor3_px,
		(ParamFloat<px4::params::CA_ROTOR3_PY>) _param_ca_rotor3_py,
		(ParamFloat<px4::params::CA_ROTOR3_KM>) _param_ca_rotor3_km
	)
};
