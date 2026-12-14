import serial
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from collections import deque

# ---- config ----
PORT    = 'COM7'    # change to your port
BAUD    = 115200
HISTORY = 300       # samples visible on screen
# ----------------

data = {k: deque([0.0] * HISTORY, maxlen=HISTORY) for k in
        ['pitch', 'roll', 'yr_ang',
         'pr', 'rr', 'yr',
         'pp', 'rp', 'yp',
         'fl', 'fr', 'bl', 'br']}

try:
    ser = serial.Serial(PORT, BAUD, timeout=0.1)
    print(f"Connected to {PORT}")
except Exception as e:
    print(f"ERROR: Could not open {PORT}: {e}")
    exit()

fig, (ax_ang, ax_rate, ax_pid, ax_pwm) = plt.subplots(4, 1, figsize=(13, 10))
fig.suptitle('Drone Bench Telemetry', fontsize=13)

x = list(range(HISTORY))

# ---------------- Angles ----------------
ln_pitch, = ax_ang.plot(x, list(data['pitch']),  label='Pitch', color='tab:red')
ln_roll,  = ax_ang.plot(x, list(data['roll']),   label='Roll',  color='tab:blue')
ln_yaw,   = ax_ang.plot(x, list(data['yr_ang']), label='Yaw',   color='tab:green')

ax_ang.set_title('Angles (deg)')
ax_ang.set_ylim(-90, 90)
ax_ang.legend(loc='upper right', fontsize=8)
ax_ang.grid(True)

txt_ang = ax_ang.text(
    0.01, 0.95, "",
    transform=ax_ang.transAxes,
    verticalalignment='top',
    fontsize=9,
    bbox=dict(boxstyle='round', facecolor='white', alpha=0.8)
)

# ---------------- Rates ----------------
ln_pr, = ax_rate.plot(x, list(data['pr']), label='Pitch Rate', color='tab:red')
ln_rr, = ax_rate.plot(x, list(data['rr']), label='Roll Rate',  color='tab:blue')
ln_yr, = ax_rate.plot(x, list(data['yr']), label='Yaw Rate',   color='tab:green')

ax_rate.set_title('Rates (deg/s)')
ax_rate.set_ylim(-50, 50)
ax_rate.legend(loc='upper right', fontsize=8)
ax_rate.grid(True)

txt_rate = ax_rate.text(
    0.01, 0.95, "",
    transform=ax_rate.transAxes,
    verticalalignment='top',
    fontsize=9,
    bbox=dict(boxstyle='round', facecolor='white', alpha=0.8)
)

# ---------------- PID Outputs ----------------
ln_pp, = ax_pid.plot(x, list(data['pp']), label='Pitch PID', color='tab:red')
ln_rp, = ax_pid.plot(x, list(data['rp']), label='Roll PID',  color='tab:blue')
ln_yp, = ax_pid.plot(x, list(data['yp']), label='Yaw PID',   color='tab:green')

ax_pid.set_title('PID Outputs')
ax_pid.set_ylim(-350, 350)
ax_pid.legend(loc='upper right', fontsize=8)
ax_pid.grid(True)

txt_pid = ax_pid.text(
    0.01, 0.95, "",
    transform=ax_pid.transAxes,
    verticalalignment='top',
    fontsize=9,
    bbox=dict(boxstyle='round', facecolor='white', alpha=0.8)
)

# ---------------- PWM ----------------
ln_fl, = ax_pwm.plot(x, list(data['fl']), label='FL', color='tab:red')
ln_fr, = ax_pwm.plot(x, list(data['fr']), label='FR', color='tab:blue')
ln_bl, = ax_pwm.plot(x, list(data['bl']), label='BL', color='tab:orange')
ln_br, = ax_pwm.plot(x, list(data['br']), label='BR', color='tab:green')

ax_pwm.set_title('PWM (us)')
ax_pwm.set_ylim(900, 2100)
ax_pwm.legend(loc='upper right', fontsize=8)
ax_pwm.grid(True)

txt_pwm = ax_pwm.text(
    0.01, 0.95, "",
    transform=ax_pwm.transAxes,
    verticalalignment='top',
    fontsize=9,
    bbox=dict(boxstyle='round', facecolor='white', alpha=0.8)
)

all_lines = [
    ln_pitch, ln_roll, ln_yaw,
    ln_pr, ln_rr, ln_yr,
    ln_pp, ln_rp, ln_yp,
    ln_fl, ln_fr, ln_bl, ln_br
]

keys = [
    'pitch', 'roll', 'yr_ang',
    'pr', 'rr', 'yr',
    'pp', 'rp', 'yp',
    'fl', 'fr', 'bl', 'br'
]


def parse_line(raw):
    raw = raw.strip()
    try:
        fields = {}
        for part in raw.split():
            if '=' not in part:
                continue
            k, v = part.split('=')
            fields[k] = float(v)

        # require all expected keys
        required = ['P', 'R', 'PR', 'RR', 'YR', 'PP', 'RP', 'YP',
                    'FL', 'FR', 'BL', 'BR']
        if not all(k in fields for k in required):
            return None

        return [
            fields['P'],
            fields['R'],
            fields['YR'],   # NOTE: no yaw angle is telemetered; this trace shows yaw RATE (deg/s)
            fields['PR'],
            fields['RR'],
            fields['YR'],
            fields['PP'],
            fields['RP'],
            fields['YP'],
            fields['FL'],
            fields['FR'],
            fields['BL'],
            fields['BR'],
        ]
    except Exception:
        return None


def update(_frame):
    # Guard in_waiting too: it raises if the USB serial port is unplugged,
    # which previously killed the animation callback.
    for _ in range(200):   # bounded: never spin forever if the base floods
        try:
            if not ser.in_waiting:
                break
            raw = ser.readline().decode('utf-8', errors='ignore')
        except Exception:
            break

        values = parse_line(raw)
        if values is None:
            continue

        for k, v in zip(keys, values):
            data[k].append(v)

    for ln, k in zip(all_lines, keys):
        ln.set_ydata(list(data[k]))

    txt_ang.set_text(
        f"Pitch: {data['pitch'][-1]:7.2f}\n"
        f"Roll : {data['roll'][-1]:7.2f}"
    )

    txt_rate.set_text(
        f"PR: {data['pr'][-1]:7.2f}\n"
        f"RR: {data['rr'][-1]:7.2f}\n"
        f"YR: {data['yr'][-1]:7.2f}"
    )

    txt_pid.set_text(
        f"PP: {data['pp'][-1]:7.2f}\n"
        f"RP: {data['rp'][-1]:7.2f}\n"
        f"YP: {data['yp'][-1]:7.2f}"
    )

    txt_pwm.set_text(
        f"FL: {data['fl'][-1]:4.0f}\n"
        f"FR: {data['fr'][-1]:4.0f}\n"
        f"BL: {data['bl'][-1]:4.0f}\n"
        f"BR: {data['br'][-1]:4.0f}"
    )

    return all_lines + [txt_ang, txt_rate, txt_pid, txt_pwm]


ani = animation.FuncAnimation(
    fig,
    update,
    interval=50,
    blit=True
)

plt.tight_layout()
plt.show()

ser.close()