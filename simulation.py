"""
Flight Controller Simulator
Python test bench for the STM32 PID, motor mixing, and IMU path.
"""

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.gridspec as gridspec
import numpy as np

# ============================================================================
# CONFIG
# ============================================================================
SIM_DURATION   = 30.0   # seconds
DT             = 1.0 / 630.0  # 630 Hz loop
MAX_MIX_OUTPUT = 1000.0
RANDOM_SEED    = 7

# ============================================================================
# REALISM SETTINGS
# ============================================================================
MOTOR_TIME_CONSTANT = 0.03
GYRO_NOISE_STD = 0.5
ACCEL_NOISE_STD = 100.0
THRUST_EXPONENT = 2.0
DT_JITTER_STD = 0.00008


# IMU FILTER SETTINGS
MADGWICK_BETA = 0.25
ACCEL_LPF_B = 0.2
GYRO_LPF_B = 0.15
GYRO_SENS = 131.0

# ============================================================================
# SIMULATED IMU + MADGWICK FILTER
# ============================================================================
class SimulatedIMU:
    def __init__(self):
        self.q0=1.0; self.q1=0.0; self.q2=0.0; self.q3=0.0
        self.ax_lpf=0.0; self.ay_lpf=0.0; self.az_lpf=16384.0
        self.gx_lpf=0.0; self.gy_lpf=0.0; self.gz_lpf=0.0
        self.yaw=0.0
        self.initialized=False

    def madgwick_update(self,gx,gy,gz,ax,ay,az,dt):
        if dt <= 0.0:
            dt = 0.001
        if dt > 0.05:
            dt = 0.05

        norm=np.sqrt(ax*ax+ay*ay+az*az)
        if norm < 1e-6: return
        ax/=norm; ay/=norm; az/=norm

        q0,q1,q2,q3=self.q0,self.q1,self.q2,self.q3
        _2q0=2*q0; _2q1=2*q1; _2q2=2*q2; _2q3=2*q3
        _4q0=4*q0; _4q1=4*q1; _4q2=4*q2
        _8q1=8*q1; _8q2=8*q2
        q0q0=q0*q0; q1q1=q1*q1; q2q2=q2*q2; q3q3=q3*q3

        s0=_4q0*q2q2+_2q2*ax+_4q0*q1q1-_2q1*ay
        s1=_4q1*q3q3-_2q3*ax+4*q0q0*q1-_2q0*ay-_4q1+_8q1*q1q1+_8q1*q2q2+_4q1*az
        s2=4*q0q0*q2+_2q0*ax+_4q2*q3q3-_2q3*ay-_4q2+_8q2*q1q1+_8q2*q2q2+_4q2*az
        s3=4*q1q1*q3-_2q1*ax+4*q2q2*q3-_2q2*ay

        n=np.sqrt(s0*s0+s1*s1+s2*s2+s3*s3)
        if n > 1e-6:
            s0/=n; s1/=n; s2/=n; s3/=n

        qDot0=0.5*(-q1*gx-q2*gy-q3*gz)-MADGWICK_BETA*s0
        qDot1=0.5*( q0*gx+q2*gz-q3*gy)-MADGWICK_BETA*s1
        qDot2=0.5*( q0*gy-q1*gz+q3*gx)-MADGWICK_BETA*s2
        qDot3=0.5*( q0*gz+q1*gy-q2*gx)-MADGWICK_BETA*s3

        self.q0 += qDot0*dt; self.q1 += qDot1*dt
        self.q2 += qDot2*dt; self.q3 += qDot3*dt

        n=np.sqrt(self.q0**2+self.q1**2+self.q2**2+self.q3**2)
        self.q0/=n; self.q1/=n; self.q2/=n; self.q3/=n

    def update(self, drone, dt):
        if dt <= 0.0:
            dt = 0.001
        if dt > 0.05:
            dt = 0.05

        ax = 16384*np.sin(np.radians(drone.pitch)) + np.random.normal(0,ACCEL_NOISE_STD)
        ay = -16384*np.sin(np.radians(drone.roll)) + np.random.normal(0,ACCEL_NOISE_STD)
        az = 16384*np.cos(np.radians(drone.roll))*np.cos(np.radians(drone.pitch)) + np.random.normal(0,ACCEL_NOISE_STD)

        gx = drone.roll_rate/57.2958 + np.radians(np.random.normal(0,GYRO_NOISE_STD))
        gy = -drone.pitch_rate/57.2958 + np.radians(np.random.normal(0,GYRO_NOISE_STD))
        gz = drone.yaw_rate/57.2958 + np.radians(np.random.normal(0,GYRO_NOISE_STD))

        self.ax_lpf=(1-ACCEL_LPF_B)*self.ax_lpf+ACCEL_LPF_B*ax
        self.ay_lpf=(1-ACCEL_LPF_B)*self.ay_lpf+ACCEL_LPF_B*ay
        self.az_lpf=(1-ACCEL_LPF_B)*self.az_lpf+ACCEL_LPF_B*az

        self.gx_lpf=(1-GYRO_LPF_B)*self.gx_lpf+GYRO_LPF_B*gx
        self.gy_lpf=(1-GYRO_LPF_B)*self.gy_lpf+GYRO_LPF_B*gy
        self.gz_lpf=(1-GYRO_LPF_B)*self.gz_lpf+GYRO_LPF_B*gz

        if not self.initialized:
            norm=np.sqrt(self.ax_lpf*self.ax_lpf+self.ay_lpf*self.ay_lpf+self.az_lpf*self.az_lpf)
            if norm > 1e-6:
                axn=self.ax_lpf/norm; ayn=self.ay_lpf/norm; azn=self.az_lpf/norm
                pitch0=np.arctan2(axn, np.sqrt(ayn*ayn+azn*azn))
                roll0=np.arctan2(-ayn, np.sqrt(axn*axn+azn*azn))
                self.q0=np.cos(roll0/2)*np.cos(pitch0/2)
                self.q1=np.sin(roll0/2)*np.cos(pitch0/2)
                self.q2=np.cos(roll0/2)*np.sin(pitch0/2)
                self.q3=-np.sin(roll0/2)*np.sin(pitch0/2)
            self.initialized=True

        self.madgwick_update(self.gx_lpf,self.gy_lpf,self.gz_lpf,
                             self.ax_lpf,self.ay_lpf,self.az_lpf,dt)

        pitch=np.degrees(np.arcsin(2*(self.q0*self.q2-self.q3*self.q1)))
        roll=np.degrees(np.arctan2(2*(self.q0*self.q1+self.q2*self.q3),
                                   1-2*(self.q1*self.q1+self.q2*self.q2)))

        gz_deg=np.degrees(self.gz_lpf)
        if abs(gz_deg)<0.5: gz_deg=0
        self.yaw += gz_deg*dt
        if self.yaw > 180.0: self.yaw -= 360.0
        if self.yaw < -180.0: self.yaw += 360.0

        # The C IMU returns controller-frame angles after board-axis mounting is
        # accounted for. In this sim's physics frame, roll needs this inversion
        # so positive roll feedback has the same correcting sign as the mixer.
        return {'pitch':-pitch,'roll':-roll,'yaw':self.yaw,
                'pitch_rate':-np.degrees(self.gy_lpf),
                'roll_rate':np.degrees(self.gx_lpf),
                'yaw_rate':gz_deg}

# Disturbances: short torque pulses while setpoints stay at zero.
# Edit these to test pitch only, roll only, simultaneous kicks, or larger bumps.
DISTURBANCE_PULSES = [
    {'time': 3.0, 'duration': 0.25, 'pitch_torque': 8.0, 'roll_torque': 0.0, 'name': 'pitch spike'},
    {'time': 6.0, 'duration': 0.20, 'pitch_torque': 0.0, 'roll_torque': 1.5, 'name': 'roll spike'},
]
SETTLE_BAND_DEG = 1.0
SETTLE_HOLD_TIME = 0.50

# Setpoints: keep the desired attitude/rate at zero and watch disturbance recovery.
PITCH_SP  = 0.0
ROLL_SP   = 0.0
YAW_SP    = 0.0
THROTTLE  = 500.0

# ============================================================================
# GAINS
# Intentionally separate from PID_Controller.c so you can tune/sweep simulator gains.
# ============================================================================
angle_pitch_kp = 2
angle_pitch_ki = 0.5
angle_pitch_kd = 0.007

angle_roll_kp  = 2.00
angle_roll_ki  = 0.50
angle_roll_kd  = 0.007

rate_roll_kp   = 0.625
rate_roll_ki   = 2.1
rate_roll_kd   = 0.0088

rate_pitch_kp  = 0.625
rate_pitch_ki  = 2.1
rate_pitch_kd  = 0.0088

rate_yaw_kp    = 4
rate_yaw_ki    = 3
rate_yaw_kd    = 0

# ============================================================================
# PID CLASS (exact port of PID_Update in PID_Controller.c)
# ============================================================================
class PID:
    def __init__(self, kp, ki, kd, out_max):
        self.kp               = kp
        self.ki               = ki
        self.kd               = kd
        self.out_max          = out_max
        self.integral         = 0.0
        self.prev_measurement = 0.0
        # Track last P/I/D terms for logging
        self.last_p = 0.0
        self.last_i = 0.0
        self.last_d = 0.0

    def update(self, setpoint, measurement, dt, throttle, armed):
        error = setpoint - measurement

        if armed and throttle >= 0.05:
            self.integral += error * dt
            if self.ki != 0.0:
                int_limit = self.out_max / abs(self.ki)
                self.integral = max(-int_limit, min(int_limit, self.integral))
        else:
            self.integral = 0.0

        derivative = 0.0
        if dt > 0.0:
            derivative = -(measurement - self.prev_measurement) / dt
        self.prev_measurement = measurement

        self.last_p = self.kp * error
        self.last_i = self.ki * self.integral
        self.last_d = self.kd * derivative

        output = self.last_p + self.last_i + self.last_d
        output = max(-self.out_max, min(self.out_max, output))
        return output

    def apply_anti_saturation(self, max_motor_normalized):
        if max_motor_normalized > 0.95:
            decay = (max_motor_normalized - 0.95) / 0.05
            self.integral *= (1.0 - decay * 0.1)


# ============================================================================
# MOTOR MIXING
# ============================================================================
def motor_mixing(throttle, pitch_cmd, roll_cmd, yaw_cmd):
    fl = throttle + pitch_cmd + roll_cmd + yaw_cmd
    fr = throttle + pitch_cmd - roll_cmd - yaw_cmd
    bl = throttle - pitch_cmd + roll_cmd - yaw_cmd
    br = throttle - pitch_cmd - roll_cmd + yaw_cmd

    fl = max(0.0, min(MAX_MIX_OUTPUT, fl))
    fr = max(0.0, min(MAX_MIX_OUTPUT, fr))
    bl = max(0.0, min(MAX_MIX_OUTPUT, bl))
    br = max(0.0, min(MAX_MIX_OUTPUT, br))

    return fl, fr, bl, br


def pwm_from_output(output):
    output = max(0.0, min(MAX_MIX_OUTPUT, output))
    return int(1000.0 + (output / MAX_MIX_OUTPUT) * 1000.0)



# ============================================================================
# MOTOR MODEL
# ============================================================================
class Motor:
    def __init__(self):
        self.actual_output = 0.0

    def update(self, commanded_output, dt):
        if dt <= 0.0:
            return self.actual_output

        self.actual_output += (
            commanded_output - self.actual_output
        ) * dt / MOTOR_TIME_CONSTANT

        self.actual_output = max(
            0.0, min(MAX_MIX_OUTPUT, self.actual_output)
        )
        return self.actual_output


# ============================================================================
# PHYSICS MODEL
# ============================================================================
class DronePhysics:
    def __init__(self):
        self.pitch      = 0.0
        self.roll       = 0.0
        self.yaw        = 0.0
        self.pitch_rate = 0.0
        self.roll_rate  = 0.0
        self.yaw_rate   = 0.0
        self.inertia_pitch = 0.02
        self.inertia_roll  = 0.02
        self.inertia_yaw   = 0.04
        self.damping       = 0.15

    def step(self, fl, fr, bl, br, dt, disturbance_pitch=0.0, disturbance_roll=0.0):

        fl_t = (fl / MAX_MIX_OUTPUT) ** THRUST_EXPONENT
        fr_t = (fr / MAX_MIX_OUTPUT) ** THRUST_EXPONENT
        bl_t = (bl / MAX_MIX_OUTPUT) ** THRUST_EXPONENT
        br_t = (br / MAX_MIX_OUTPUT) ** THRUST_EXPONENT

        pitch_torque = ((fl_t + fr_t) - (bl_t + br_t)) * 5.0
        roll_torque  = ((fl_t + bl_t) - (fr_t + br_t)) * 5.0
        yaw_torque   = ((fl_t + br_t) - (fr_t + bl_t)) * 3.0

        pitch_torque += disturbance_pitch
        roll_torque += disturbance_roll

        pitch_accel = pitch_torque / self.inertia_pitch
        roll_accel  = roll_torque  / self.inertia_roll
        yaw_accel   = yaw_torque   / self.inertia_yaw

        self.pitch_rate += (pitch_accel - self.damping * self.pitch_rate) * dt
        self.roll_rate  += (roll_accel  - self.damping * self.roll_rate) * dt
        self.yaw_rate   += (yaw_accel   - self.damping * self.yaw_rate) * dt

        self.pitch += self.pitch_rate * dt
        self.roll  += self.roll_rate * dt
        self.yaw   += self.yaw_rate * dt


# ============================================================================
# MAIN SIMULATION LOOP
# ============================================================================
def _run_sim_legacy():
    np.random.seed(RANDOM_SEED)

    pitch_angle_pid = PID(angle_pitch_kp, angle_pitch_ki, angle_pitch_kd, 50.0)
    roll_angle_pid  = PID(angle_roll_kp,  angle_roll_ki,  angle_roll_kd,  50.0)
    pitch_rate_pid  = PID(rate_pitch_kp,  rate_pitch_ki,  rate_pitch_kd,  300.0)
    roll_rate_pid   = PID(rate_roll_kp,   rate_roll_ki,   rate_roll_kd,   300.0)
    yaw_rate_pid    = PID(rate_yaw_kp,    rate_yaw_ki,    rate_yaw_kd,    300.0)

    drone = DronePhysics()
    motor_fl = Motor()
    motor_fr = Motor()
    motor_bl = Motor()
    motor_br = Motor()
    imu = SimulatedIMU()
    is_armed = True
    steps = int(SIM_DURATION / DT)

    t_log = []; pitch_log = []; roll_log = []
    pitch_rate_log = []; roll_rate_log = []; yaw_rate_log = []
    fl_log = []; fr_log = []; bl_log = []; br_log = []
    fl_pwm_log = []; fr_pwm_log = []; bl_pwm_log = []; br_pwm_log = []
    pitch_cmd_log = []; roll_cmd_log = []; yaw_cmd_log = []

    # For PID term logging
    pitch_angle_P_log = []; pitch_angle_I_log = []; pitch_angle_D_log = []
    pitch_rate_P_log  = []; pitch_rate_I_log  = []; pitch_rate_D_log  = []

    disturbance_applied = False
    settling_time = None
    peak_pitch = 0.0
    peak_time  = 0.0

    # Print header
    print(f"\n{'='*65}")
    print(f"  t(s)  | Pitch°  Roll°  | PitchRate | MotorFL  MotorFR  MotorBL  MotorBR")
    print(f"{'='*65}")
    PRINT_EVERY = int(1.0 / DT)  # once per second

    for i in range(steps):
        t = i * DT

        dist_pitch = 0.0
        if not disturbance_applied and t >= DISTURBANCE_TIME:
            dist_pitch = DISTURBANCE_MAG
            disturbance_applied = True
            print(f"\n  >>> DISTURBANCE: +{DISTURBANCE_MAG}° pitch at t={t:.2f}s <<<\n")

        imu_data = imu.update(drone, DT)

        measured_pitch = imu_data['pitch']
        measured_roll = imu_data['roll']
        measured_pitch_rate = imu_data['pitch_rate']
        measured_roll_rate = imu_data['roll_rate']
        measured_yaw_rate = imu_data['yaw_rate']

        pitch_rate_sp = pitch_angle_pid.update(PITCH_SP, measured_pitch, DT, THROTTLE, is_armed)
        roll_rate_sp  = roll_angle_pid.update(ROLL_SP, measured_roll, DT, THROTTLE, is_armed)

        pitch_cmd = pitch_rate_pid.update(pitch_rate_sp, measured_pitch_rate, DT, THROTTLE, is_armed)
        roll_cmd  = roll_rate_pid.update(roll_rate_sp, measured_roll_rate, DT, THROTTLE, is_armed)
        yaw_cmd   = yaw_rate_pid.update(YAW_SP, measured_yaw_rate, DT, THROTTLE, is_armed)

        fl_cmd, fr_cmd, bl_cmd, br_cmd = motor_mixing(THROTTLE, pitch_cmd, roll_cmd, yaw_cmd)

        fl = motor_fl.update(fl_cmd, DT)
        fr = motor_fr.update(fr_cmd, DT)
        bl = motor_bl.update(bl_cmd, DT)
        br = motor_br.update(br_cmd, DT)

        max_motor = max(fl, fr, bl, br)
        max_norm  = max_motor / MAX_MIX_OUTPUT
        pitch_rate_pid.apply_anti_saturation(max_norm)
        roll_rate_pid.apply_anti_saturation(max_norm)
        yaw_rate_pid.apply_anti_saturation(max_norm)

        drone.step(fl, fr, bl, br, DT, disturbance_pitch=dist_pitch)

        # Track peak pitch after disturbance
        if disturbance_applied and abs(drone.pitch) > abs(peak_pitch):
            peak_pitch = drone.pitch
            peak_time  = t

        # Track settling time (first time pitch stays within ±1° after disturbance)
        if disturbance_applied and settling_time is None:
            if abs(drone.pitch - PITCH_SP) <= 1.0 and t > DISTURBANCE_TIME + 0.1:
                settling_time = t

        # Print every second
        if i % PRINT_EVERY == 0:
            print(f"  {t:5.1f}s | {drone.pitch:+6.2f}°  {drone.roll:+6.2f}°  | "
                  f"rate={drone.pitch_rate:+6.2f}°/s | "
                  f"PWM {pwm_from_output(fl)} {pwm_from_output(fr)} {pwm_from_output(bl)} {pwm_from_output(br)}")

        # Log
        t_log.append(t); pitch_log.append(drone.pitch); roll_log.append(drone.roll)
        pitch_rate_log.append(drone.pitch_rate); roll_rate_log.append(drone.roll_rate)
        yaw_rate_log.append(drone.yaw_rate)
        fl_log.append(fl); fr_log.append(fr); bl_log.append(bl); br_log.append(br)
        fl_pwm_log.append(pwm_from_output(fl)); fr_pwm_log.append(pwm_from_output(fr))
        bl_pwm_log.append(pwm_from_output(bl)); br_pwm_log.append(pwm_from_output(br))
        pitch_cmd_log.append(pitch_cmd); roll_cmd_log.append(roll_cmd); yaw_cmd_log.append(yaw_cmd)
        pitch_angle_P_log.append(pitch_angle_pid.last_p)
        pitch_angle_I_log.append(pitch_angle_pid.last_i)
        pitch_angle_D_log.append(pitch_angle_pid.last_d)
        pitch_rate_P_log.append(pitch_rate_pid.last_p)
        pitch_rate_I_log.append(pitch_rate_pid.last_i)
        pitch_rate_D_log.append(pitch_rate_pid.last_d)

    print(f"\n{'='*65}")
    print(f"\n--- SUMMARY ---")
    print(f"Peak pitch after disturbance : {peak_pitch:+.2f}° at t={peak_time:.2f}s")
    print(f"Final pitch                  : {pitch_log[-1]:+.2f}°")
    print(f"Final roll                   : {roll_log[-1]:+.2f}°")
    if settling_time:
        print(f"Settling time (±1°)          : {settling_time - DISTURBANCE_TIME:.3f}s after disturbance")
    else:
        print(f"Settling time (±1°)          : DID NOT SETTLE within sim duration")

    print(f"\n--- PID TERMS AT PEAK (pitch angle loop) ---")
    peak_idx = pitch_log.index(max(pitch_log, key=abs))
    print(f"  P = {pitch_angle_P_log[peak_idx]:+.4f}")
    print(f"  I = {pitch_angle_I_log[peak_idx]:+.4f}")
    print(f"  D = {pitch_angle_D_log[peak_idx]:+.4f}")

    print(f"\n--- PID TERMS AT PEAK (pitch rate loop) ---")
    print(f"  P = {pitch_rate_P_log[peak_idx]:+.4f}")
    print(f"  I = {pitch_rate_I_log[peak_idx]:+.4f}")
    print(f"  D = {pitch_rate_D_log[peak_idx]:+.4f}")

    print(f"\n--- MOTOR PWM RANGE ---")
    print(f"  FL: {min(fl_pwm_log)}–{max(fl_pwm_log)} µs")
    print(f"  FR: {min(fr_pwm_log)}–{max(fr_pwm_log)} µs")
    print(f"  BL: {min(bl_pwm_log)}–{max(bl_pwm_log)} µs")
    print(f"  BR: {min(br_pwm_log)}–{max(br_pwm_log)} µs")

    return {
        't': t_log,
        'pitch': pitch_log, 'roll': roll_log,
        'pitch_rate': pitch_rate_log, 'roll_rate': roll_rate_log, 'yaw_rate': yaw_rate_log,
        'fl': fl_log, 'fr': fr_log, 'bl': bl_log, 'br': br_log,
        'fl_pwm': fl_pwm_log, 'fr_pwm': fr_pwm_log,
        'bl_pwm': bl_pwm_log, 'br_pwm': br_pwm_log,
        'pitch_cmd': pitch_cmd_log, 'roll_cmd': roll_cmd_log, 'yaw_cmd': yaw_cmd_log,
        'pitch_angle_P': pitch_angle_P_log, 'pitch_angle_I': pitch_angle_I_log, 'pitch_angle_D': pitch_angle_D_log,
        'pitch_rate_P': pitch_rate_P_log,   'pitch_rate_I': pitch_rate_I_log,   'pitch_rate_D': pitch_rate_D_log,
    }


def run_sim():
    np.random.seed(RANDOM_SEED)

    pitch_angle_pid = PID(angle_pitch_kp, angle_pitch_ki, angle_pitch_kd, 50.0)
    roll_angle_pid  = PID(angle_roll_kp,  angle_roll_ki,  angle_roll_kd,  50.0)
    pitch_rate_pid  = PID(rate_pitch_kp,  rate_pitch_ki,  rate_pitch_kd,  300.0)
    roll_rate_pid   = PID(rate_roll_kp,   rate_roll_ki,   rate_roll_kd,   300.0)
    yaw_rate_pid    = PID(rate_yaw_kp,    rate_yaw_ki,    rate_yaw_kd,    300.0)

    drone = DronePhysics()
    motors = [Motor(), Motor(), Motor(), Motor()]
    imu = SimulatedIMU()
    is_armed = True
    steps = int(SIM_DURATION / DT)

    logs = {
        't': [], 'dt': [],
        'pitch': [], 'roll': [],
        'measured_pitch': [], 'measured_roll': [],
        'pitch_rate': [], 'roll_rate': [], 'yaw_rate': [],
        'fl': [], 'fr': [], 'bl': [], 'br': [],
        'fl_cmd': [], 'fr_cmd': [], 'bl_cmd': [], 'br_cmd': [],
        'fl_pwm': [], 'fr_pwm': [], 'bl_pwm': [], 'br_pwm': [],
        'pitch_cmd': [], 'roll_cmd': [], 'yaw_cmd': [],
        'pitch_angle_P': [], 'pitch_angle_I': [], 'pitch_angle_D': [],
        'pitch_rate_P': [], 'pitch_rate_I': [], 'pitch_rate_D': [],
    }

    announced_pulses = set()
    settling_time = None
    settle_enter_time = None
    peak_pitch = 0.0
    peak_time = 0.0
    peak_roll = 0.0
    peak_roll_time = 0.0
    sim_time = 0.0
    print_every = int(1.0 / DT)
    last_spike_time = max(
        pulse['time'] + pulse['duration'] for pulse in DISTURBANCE_PULSES
    ) if DISTURBANCE_PULSES else 0.0

    print(f"\n{'='*78}")
    print("  t(s)  | True pitch True roll | IMU pitch IMU roll | PitchRate | PWM FL FR BL BR")
    print(f"{'='*78}")

    for i in range(steps):
        loop_dt = max(0.0005, DT + np.random.normal(0.0, DT_JITTER_STD))
        t = sim_time

        disturbance_pitch = 0.0
        disturbance_roll = 0.0
        for pulse_idx, pulse in enumerate(DISTURBANCE_PULSES):
            pulse_active = pulse['time'] <= t < pulse['time'] + pulse['duration']
            if pulse_active:
                disturbance_pitch += pulse['pitch_torque']
                disturbance_roll += pulse['roll_torque']
            if pulse_idx not in announced_pulses and t >= pulse['time']:
                announced_pulses.add(pulse_idx)
                print(
                    f"\n  >>> {pulse['name'].upper()}: "
                    f"pitch torque {pulse['pitch_torque']:+.1f}, "
                    f"roll torque {pulse['roll_torque']:+.1f} "
                    f"for {pulse['duration']:.2f}s at t={t:.2f}s <<<\n"
                )

        imu_data = imu.update(drone, loop_dt)
        measured_pitch = imu_data['pitch']
        measured_roll = imu_data['roll']
        measured_pitch_rate = imu_data['pitch_rate']
        measured_roll_rate = imu_data['roll_rate']
        measured_yaw_rate = imu_data['yaw_rate']

        pitch_rate_sp = pitch_angle_pid.update(PITCH_SP, measured_pitch, loop_dt, THROTTLE, is_armed)
        roll_rate_sp  = roll_angle_pid.update(ROLL_SP, measured_roll, loop_dt, THROTTLE, is_armed)

        pitch_cmd = pitch_rate_pid.update(pitch_rate_sp, measured_pitch_rate, loop_dt, THROTTLE, is_armed)
        roll_cmd  = roll_rate_pid.update(roll_rate_sp, measured_roll_rate, loop_dt, THROTTLE, is_armed)
        yaw_cmd   = yaw_rate_pid.update(YAW_SP, measured_yaw_rate, loop_dt, THROTTLE, is_armed)

        fl_cmd, fr_cmd, bl_cmd, br_cmd = motor_mixing(THROTTLE, pitch_cmd, roll_cmd, yaw_cmd)
        fl, fr, bl, br = [
            motor.update(cmd, loop_dt)
            for motor, cmd in zip(motors, [fl_cmd, fr_cmd, bl_cmd, br_cmd])
        ]

        # Firmware anti-saturation checks mixed command outputs before motor lag.
        max_motor = max(fl_cmd, fr_cmd, bl_cmd, br_cmd)
        max_norm = max_motor / MAX_MIX_OUTPUT
        pitch_rate_pid.apply_anti_saturation(max_norm)
        roll_rate_pid.apply_anti_saturation(max_norm)
        yaw_rate_pid.apply_anti_saturation(max_norm)

        drone.step(
            fl, fr, bl, br, loop_dt,
            disturbance_pitch=disturbance_pitch,
            disturbance_roll=disturbance_roll,
        )

        if announced_pulses and abs(drone.pitch) > abs(peak_pitch):
            peak_pitch = drone.pitch
            peak_time = t
        if announced_pulses and abs(drone.roll) > abs(peak_roll):
            peak_roll = drone.roll
            peak_roll_time = t

        if len(announced_pulses) == len(DISTURBANCE_PULSES) and settling_time is None:
            pitch_in_band = abs(drone.pitch - PITCH_SP) <= SETTLE_BAND_DEG
            roll_in_band = abs(drone.roll - ROLL_SP) <= SETTLE_BAND_DEG
            after_last_spike = t > last_spike_time
            if pitch_in_band and roll_in_band and after_last_spike:
                if settle_enter_time is None:
                    settle_enter_time = t
                elif t - settle_enter_time >= SETTLE_HOLD_TIME:
                    settling_time = settle_enter_time
            else:
                settle_enter_time = None

        if i % print_every == 0:
            print(
                f"  {t:5.1f}s | {drone.pitch:+10.2f} {drone.roll:+9.2f} | "
                f"{measured_pitch:+9.2f} {measured_roll:+8.2f} | "
                f"{drone.pitch_rate:+9.2f} | "
                f"{pwm_from_output(fl)} {pwm_from_output(fr)} {pwm_from_output(bl)} {pwm_from_output(br)}"
            )

        logs['t'].append(t)
        logs['dt'].append(loop_dt)
        logs['pitch'].append(drone.pitch)
        logs['roll'].append(drone.roll)
        logs['measured_pitch'].append(measured_pitch)
        logs['measured_roll'].append(measured_roll)
        logs['pitch_rate'].append(drone.pitch_rate)
        logs['roll_rate'].append(drone.roll_rate)
        logs['yaw_rate'].append(drone.yaw_rate)
        logs['fl'].append(fl); logs['fr'].append(fr); logs['bl'].append(bl); logs['br'].append(br)
        logs['fl_cmd'].append(fl_cmd); logs['fr_cmd'].append(fr_cmd)
        logs['bl_cmd'].append(bl_cmd); logs['br_cmd'].append(br_cmd)
        logs['fl_pwm'].append(pwm_from_output(fl)); logs['fr_pwm'].append(pwm_from_output(fr))
        logs['bl_pwm'].append(pwm_from_output(bl)); logs['br_pwm'].append(pwm_from_output(br))
        logs['pitch_cmd'].append(pitch_cmd); logs['roll_cmd'].append(roll_cmd); logs['yaw_cmd'].append(yaw_cmd)
        logs['pitch_angle_P'].append(pitch_angle_pid.last_p)
        logs['pitch_angle_I'].append(pitch_angle_pid.last_i)
        logs['pitch_angle_D'].append(pitch_angle_pid.last_d)
        logs['pitch_rate_P'].append(pitch_rate_pid.last_p)
        logs['pitch_rate_I'].append(pitch_rate_pid.last_i)
        logs['pitch_rate_D'].append(pitch_rate_pid.last_d)

        sim_time += loop_dt

    peak_idx = max(range(len(logs['pitch'])), key=lambda idx: abs(logs['pitch'][idx]))

    print(f"\n{'='*78}")
    print("\n--- SUMMARY ---")
    print(f"Peak pitch after spikes      : {peak_pitch:+.2f} deg at t={peak_time:.2f}s")
    print(f"Peak roll after spikes       : {peak_roll:+.2f} deg at t={peak_roll_time:.2f}s")
    print(f"Final true pitch             : {logs['pitch'][-1]:+.2f} deg")
    print(f"Final IMU pitch              : {logs['measured_pitch'][-1]:+.2f} deg")
    print(f"Final true roll              : {logs['roll'][-1]:+.2f} deg")
    print(f"Final IMU roll               : {logs['measured_roll'][-1]:+.2f} deg")
    if settling_time is not None:
        print(
            f"Settling time after last spike (+/-{SETTLE_BAND_DEG:.1f} deg for {SETTLE_HOLD_TIME:.1f}s): "
            f"{settling_time - last_spike_time:.3f}s"
        )
    else:
        print(f"Settling time after last spike (+/-{SETTLE_BAND_DEG:.1f} deg): DID NOT SETTLE within sim duration")
    print(f"Loop dt range                : {min(logs['dt'])*1000:.3f}-{max(logs['dt'])*1000:.3f} ms")

    print("\n--- PID TERMS AT PEAK (pitch angle loop) ---")
    print(f"  P = {logs['pitch_angle_P'][peak_idx]:+.4f}")
    print(f"  I = {logs['pitch_angle_I'][peak_idx]:+.4f}")
    print(f"  D = {logs['pitch_angle_D'][peak_idx]:+.4f}")

    print("\n--- PID TERMS AT PEAK (pitch rate loop) ---")
    print(f"  P = {logs['pitch_rate_P'][peak_idx]:+.4f}")
    print(f"  I = {logs['pitch_rate_I'][peak_idx]:+.4f}")
    print(f"  D = {logs['pitch_rate_D'][peak_idx]:+.4f}")

    print("\n--- MOTOR PWM RANGE ---")
    print(f"  FL: {min(logs['fl_pwm'])}-{max(logs['fl_pwm'])} us")
    print(f"  FR: {min(logs['fr_pwm'])}-{max(logs['fr_pwm'])} us")
    print(f"  BL: {min(logs['bl_pwm'])}-{max(logs['bl_pwm'])} us")
    print(f"  BR: {min(logs['br_pwm'])}-{max(logs['br_pwm'])} us")

    return logs


# ============================================================================
# PLOT
# ============================================================================
def plot(data):
    t = data['t']

    fig = plt.figure(figsize=(14, 10), facecolor='#0d1117')
    fig.suptitle('Flight Controller Simulation', color='white', fontsize=14, fontweight='bold')
    gs = gridspec.GridSpec(3, 2, figure=fig, hspace=0.45, wspace=0.35)

    def style_ax(ax, title, ylabel):
        ax.set_facecolor('#161b22')
        ax.set_title(title, color='white', fontsize=10)
        ax.set_ylabel(ylabel, color='#8b949e', fontsize=8)
        ax.set_xlabel('Time (s)', color='#8b949e', fontsize=8)
        ax.tick_params(colors='#8b949e')
        for spine in ax.spines.values():
            spine.set_edgecolor('#30363d')
        for pulse in DISTURBANCE_PULSES:
            ax.axvline(
                pulse['time'],
                color='#ff7b72',
                linestyle='--',
                alpha=0.5,
                linewidth=0.8,
                label=pulse['name'],
            )
        ax.axhline(0, color='#30363d', linewidth=0.5)
        ax.legend(fontsize=7, labelcolor='white', facecolor='#0d1117', edgecolor='#30363d')

    ax1 = fig.add_subplot(gs[0, 0])
    ax1.plot(t, data['pitch'], color='#58a6ff', linewidth=1, label='True pitch')
    ax1.plot(t, data['measured_pitch'], color='#3fb950', linewidth=0.8, alpha=0.85, label='IMU pitch')
    ax1.axhline(PITCH_SP, color='#3fb950', linestyle=':', linewidth=1, label='Setpoint')
    style_ax(ax1, 'Pitch Angle', 'Degrees')

    ax2 = fig.add_subplot(gs[0, 1])
    ax2.plot(t, data['roll'], color='#f78166', linewidth=1, label='True roll')
    ax2.plot(t, data['measured_roll'], color='#d2a8ff', linewidth=0.8, alpha=0.85, label='IMU roll')
    ax2.axhline(ROLL_SP, color='#3fb950', linestyle=':', linewidth=1, label='Setpoint')
    style_ax(ax2, 'Roll Angle', 'Degrees')

    ax3 = fig.add_subplot(gs[1, 0])
    ax3.plot(t, data['pitch_rate'], color='#58a6ff', linewidth=1, label='Pitch rate')
    ax3.plot(t, data['roll_rate'],  color='#f78166', linewidth=1, label='Roll rate')
    ax3.plot(t, data['yaw_rate'],   color='#d2a8ff', linewidth=1, label='Yaw rate')
    style_ax(ax3, 'Angular Rates', 'deg/s')

    ax4 = fig.add_subplot(gs[1, 1])
    ax4.plot(t, data['pitch_angle_P'], color='#58a6ff', linewidth=1, label='Angle P')
    ax4.plot(t, data['pitch_angle_I'], color='#3fb950', linewidth=1, label='Angle I')
    ax4.plot(t, data['pitch_angle_D'], color='#f78166', linewidth=1, label='Angle D')
    style_ax(ax4, 'Pitch Angle PID Terms', 'Value')

    ax5 = fig.add_subplot(gs[2, 0])
    ax5.plot(t, data['pitch_rate_P'], color='#58a6ff', linewidth=1, label='Rate P')
    ax5.plot(t, data['pitch_rate_I'], color='#3fb950', linewidth=1, label='Rate I')
    ax5.plot(t, data['pitch_rate_D'], color='#f78166', linewidth=1, label='Rate D')
    style_ax(ax5, 'Pitch Rate PID Terms', 'Value')

    ax6 = fig.add_subplot(gs[2, 1])
    ax6.plot(t, data['fl_pwm'], color='#58a6ff', linewidth=1, label='FL')
    ax6.plot(t, data['fr_pwm'], color='#3fb950', linewidth=1, label='FR')
    ax6.plot(t, data['bl_pwm'], color='#f78166', linewidth=1, label='BL')
    ax6.plot(t, data['br_pwm'], color='#d2a8ff', linewidth=1, label='BR')
    style_ax(ax6, 'Motor PWM (us)', 'PWM (us)')

    plt.savefig('fc_sim_plot.png', dpi=150, bbox_inches='tight', facecolor='#0d1117')
    plt.close(fig)
    print("\nPlot saved to fc_sim_plot.png")


if __name__ == '__main__':
    print(f"Running sim: {SIM_DURATION}s at {1/DT:.0f} Hz ({int(SIM_DURATION/DT):,} steps)...")
    data = run_sim()
    plot(data)
