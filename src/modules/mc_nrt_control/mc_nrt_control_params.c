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
 * Newton-Raphson tracking
 *
 * Starts mc_nrt_control. It commands the vehicle only in offboard mode, with body rate control or, for NRT_INPUT 1, direct actuator control.
 *
 * @boolean
 * @reboot_required true
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_EN, 0);

/**
 * Controller
 *
 * @value 0 NRT: one step per update, then hold
 * @value 1 NRT+: refresh with the newest state between updates
 * @value 2 Constant gain: NRT+ whose only update is the hover at the yaw of the start
 * @value 3 Constant gain that turns with the heading of the vehicle
 *
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_MODE, 1);

/**
 * Rate of the updates
 *
 * A rate above that of the gyro gives an update at every gyro sample.
 *
 * @unit Hz
 * @min 1
 * @max 1000
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_RATE, 100.0f);

/**
 * Gain alpha for the body rates
 *
 * @unit 1/s
 * @min 0.1
 * @max 500
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_ALPHA, 60.0f);

/**
 * Gain alpha for the total thrust
 *
 * @unit 1/s
 * @min 0.1
 * @max 500
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_ALPHA_F, 50.0f);

/**
 * Look-ahead time T
 *
 * @unit s
 * @min 0.05
 * @max 2
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_T, 0.4f);

/**
 * RK4 steps of the prediction
 *
 * @min 2
 * @max 64
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_STEPS, 8);

/**
 * Bandwidth of the disturbance estimate
 *
 * 0 switches it off.
 *
 * @unit rad/s
 * @min 0
 * @max 30
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_EST, 0.0f);

/**
 * How NRT+ and the constant gain carry a linearization to the present attitude
 *
 * @value 0 First order
 * @value 1 Turned with the heading, then first order
 * @value 2 Exact in attitude and thrust, first order in the body rates
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_TURN, 0);

/**
 * NRT+ uses the hover linearization while the vehicle is closer to the hover than to the last update
 *
 * @boolean
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_NEAR, 0);

/**
 * Emulated link: delay of every update
 *
 * @unit ms
 * @min 0
 * @max 500
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_DLY, 0.0f);

/**
 * Emulated link: largest extra random delay
 *
 * @unit ms
 * @min 0
 * @max 500
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_JIT, 0.0f);

/**
 * Emulated link: probability that an update is lost
 *
 * @min 0
 * @max 1
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_LOSS, 0.0f);

/**
 * Mass in the model
 *
 * @unit kg
 * @min 0.1
 * @max 50
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_MASS, 2.0643f);

/**
 * Smallest total thrust
 *
 * @unit N
 * @min 0
 * @max 200
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_FMIN, 8.0f);

/**
 * Largest total thrust
 *
 * @unit N
 * @min 1
 * @max 500
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_FMAX, 34.0f);

/**
 * Largest body rate on each axis
 *
 * @unit rad/s
 * @min 0.1
 * @max 30
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_WMAX, 3.0f);

/**
 * Thrust curve of one rotor, quadratic term
 *
 * T = A x^2 + B x + C in Newton for the motor command x from 0 to 1. THR_MDL_FAC must be 0 or the value of the fit.
 *
 * @min -100
 * @max 200
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_THR_A, 0.0f);

/**
 * Thrust curve of one rotor, linear term
 *
 * @min -100
 * @max 200
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_THR_B, 0.0f);

/**
 * Thrust curve of one rotor, constant term
 *
 * @min -100
 * @max 200
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_THR_C, 0.0f);

/**
 * Seed of the emulated link
 *
 * Flights with the same seed see the same delays and losses.
 *
 * @min 0
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_SEED, 0);

/**
 * Reference
 *
 * @value 0 Hover
 * @value 1 Circle
 * @value 2 Figure eight
 * @value 10 Circle A (TCST)
 * @value 11 Circle B (TCST)
 * @value 12 Lemniscate A (TCST)
 * @value 13 Lemniscate B (TCST)
 * @value 14 Lemniscate C (TCST)
 * @value 15 Helix A (TCST)
 * @value 16 Helix B (TCST)
 * @value 17 Circle C (TCST)
 * @value 18 Sawtooth (TCST)
 * @value 19 Triangle (TCST)
 * @value 20 Large circle, constant tilt
 * @value 21 Large circle, turning in yaw
 * @value 22 Large lemniscate
 * @value 23 Flips (simulation only)
 * @value 24 Fast flips, needs NRT_WMAX 10 (simulation only)
 *
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_PATH, 0);

/**
 * Speed of the reference relative to the original
 *
 * @min 0
 * @max 5
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_SPEED, 1.0f);

/**
 * Simulation only: send the offboard heartbeat
 *
 * Ignored on flight hardware, where the heartbeat of the companion computer is the kill switch.
 *
 * @boolean
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_SIM_HB, 0);

/**
 * Input
 *
 * @value 0 Total thrust and body rates, tracked by mc_rate_control
 * @value 1 Rotor thrusts with body rate damping, straight to the motors
 *
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_INPUT, 0);

/**
 * Rotor thrusts: body rate damping in 1/s
 *
 * Subtracts the torque NRT_DAMP * inertia * body rates. The prediction includes it.
 *
 * @min 0
 * @max 200
 * @decimal 4
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_DAMP, 20.0f);

/**
 * Rotor thrusts: roll inertia in kg m^2
 *
 * @min 0.0001
 * @max 10
 * @decimal 4
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_IXX, 0.0245f);

/**
 * Rotor thrusts: pitch inertia in kg m^2
 *
 * @min 0.0001
 * @max 10
 * @decimal 4
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_IYY, 0.0228f);

/**
 * Rotor thrusts: yaw inertia in kg m^2
 *
 * @min 0.0001
 * @max 10
 * @decimal 4
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_IZZ, 0.0439f);

/**
 * Rotor thrusts: yaw torque per Newton of a rotor in m
 *
 * The positions and the turning directions of the rotors are those of CA_ROTORn_PX, _PY and _KM.
 *
 * @min 0.0001
 * @max 1
 * @decimal 4
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_KM, 0.016f);

/**
 * Rotor thrusts: smallest thrust of a rotor in N
 *
 * @min 0
 * @max 20
 * @decimal 4
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_UMIN, 0.3f);

/**
 * Rotor thrusts: largest thrust of a rotor in N
 *
 * @min 0.1
 * @max 200
 * @decimal 4
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_UMAX, 8.5f);

/**
 * Lag of the body rates that the prediction accounts for
 *
 * Time constant of the closed rate loop including its delay, for NRT_INPUT 0. 0: the prediction takes the commanded rates
 * for the real ones, as published. Changing it in flight has no effect.
 *
 * @unit s
 * @min 0
 * @max 0.5
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_LAG, 0.0f);

/**
 * Lag of the yaw rate, if it differs from NRT_LAG
 *
 * The yaw rate loop of a multicopter is often much slower than those of roll and pitch. Used only with NRT_LAG above 0.
 * 0: the same as NRT_LAG. Changing it in flight has no effect.
 *
 * @unit s
 * @min 0
 * @max 2
 * @decimal 3
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_LAG_Y, 0.0f);

/**
 * Use the full matrix of speedups NRT_A00 to NRT_A33
 *
 * 0: NRT_ALPHA and NRT_ALPHA_F. The entries are for the thrust [N] and the commanded rates [rad/s], or the angular
 * accelerations [rad/s^2] with NRT_INPUT 1.
 *
 * @boolean
 * @group NRT Control
 */
PARAM_DEFINE_INT32(NRT_FULL, 0);

/**
 * Speedup of input 0 from direction 0, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A00, 0.0f);

/**
 * Speedup of input 0 from direction 1, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A01, 0.0f);

/**
 * Speedup of input 0 from direction 2, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A02, 0.0f);

/**
 * Speedup of input 0 from direction 3, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A03, 0.0f);

/**
 * Speedup of input 1 from direction 0, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A10, 0.0f);

/**
 * Speedup of input 1 from direction 1, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A11, 0.0f);

/**
 * Speedup of input 1 from direction 2, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A12, 0.0f);

/**
 * Speedup of input 1 from direction 3, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A13, 0.0f);

/**
 * Speedup of input 2 from direction 0, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A20, 0.0f);

/**
 * Speedup of input 2 from direction 1, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A21, 0.0f);

/**
 * Speedup of input 2 from direction 2, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A22, 0.0f);

/**
 * Speedup of input 2 from direction 3, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A23, 0.0f);

/**
 * Speedup of input 3 from direction 0, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A30, 0.0f);

/**
 * Speedup of input 3 from direction 1, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A31, 0.0f);

/**
 * Speedup of input 3 from direction 2, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A32, 0.0f);

/**
 * Speedup of input 3 from direction 3, see NRT_FULL
 *
 * @unit 1/s
 * @min -2000
 * @max 2000
 * @decimal 2
 * @group NRT Control
 */
PARAM_DEFINE_FLOAT(NRT_A33, 0.0f);
