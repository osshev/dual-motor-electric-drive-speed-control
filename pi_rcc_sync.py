from ina219 import INA219, DeviceRangeError
import time
import threading
import lgpio
import csv
import statistics
from collections import deque
from simple_pid import PID

# ================= INA219 CONFIG =================
SHUNT_OHMS = 0.1
MAX_EXPECTED_AMPS = 3.0

ADDR1 = 0x44  # M1 load current
ADDR2 = 0x45  # M1 supply current
ADDR3 = 0x40  # M2 load current
ADDR4 = 0x41  # M2 supply current

ina1 = INA219(SHUNT_OHMS, MAX_EXPECTED_AMPS, address=ADDR1, busnum=1)
ina2 = INA219(SHUNT_OHMS, MAX_EXPECTED_AMPS, address=ADDR2, busnum=1)
ina3 = INA219(SHUNT_OHMS, MAX_EXPECTED_AMPS, address=ADDR3, busnum=1)
ina4 = INA219(SHUNT_OHMS, MAX_EXPECTED_AMPS, address=ADDR4, busnum=1)

for ina in (ina1, ina2, ina3, ina4):
    ina.configure(
        gain=INA219.GAIN_AUTO,
        bus_adc=INA219.ADC_128SAMP,
        shunt_adc=INA219.ADC_128SAMP
    )

motor1_current_load = 0.0
motor1_current_supply = 0.0
motor2_current_load = 0.0
motor2_current_supply = 0.0

ina_running = True

# ================= PWM CONFIG =================
PWM1 = "/sys/class/pwm/pwmchip0/pwm0/"
PWM2 = "/sys/class/pwm/pwmchip0/pwm1/"
PERIOD_NS = 20_000_000

PWM_STOP = 19_000_000
PWM_MAX = 18_000_000
PWM_RANGE = PWM_STOP - PWM_MAX

# ================= RPM CONFIG =================
GPIO_CHIP = 0
SENSOR_1 = 9
SENSOR_2 = 10

PULSES_PER_REV = 2
STOP_TIMEOUT = 0.3
DT_AVG_WINDOW = 3
RPM_MAX_VALID = 3000
RPM_FILTER_ALPHA = 0.5

# ================= RCC SYNC CONFIG =================
K_SYNC = 0.8

# ================= STATE =================
rpm_1 = 0
rpm_2 = 0
rpm_filt_1 = 0
rpm_filt_2 = 0
target_rpm = 0

motors_enabled = False

current_pwm_1 = float(PWM_STOP)
current_pwm_2 = float(PWM_STOP)

rpm_running = True

CSV_FILE = "rcc_sync_motors.csv"

start_time = None


def clamp(v, vmin, vmax):
    return max(vmin, min(vmax, v))


def time_s():
    return round(time.monotonic() - start_time, 4)


# ================= INA219 THREAD =================
def ina219_loop():
    global motor1_current_load
    global motor1_current_supply
    global motor2_current_load
    global motor2_current_supply

    while ina_running:

        if motors_enabled:
            try:
                motor1_current_load = ina1.current() / 1000.0
                motor1_current_supply = ina2.current() / 1000.0
            except DeviceRangeError as e:
                print(f"DeviceRangeError on M1 sensors: {e}")
            except OSError as e:
                print(f"I2C error on M1 sensors: {e}")

            try:
                motor2_current_load = ina3.current() / 1000.0
                motor2_current_supply = ina4.current() / 1000.0
            except DeviceRangeError as e:
                print(f"DeviceRangeError on M2 sensors: {e}")
            except OSError as e:
                print(f"I2C error on M2 sensors: {e}")
        else:
            motor1_current_load = 0.0
            motor1_current_supply = 0.0
            motor2_current_load = 0.0
            motor2_current_supply = 0.0

        time.sleep(0.05)


# ================= LOGGING =================
def log_motors(path, target, rpm1, pwm1, rpm2, pwm2, sync_error):
    try:
        with open(path, "a", newline="") as f:
            csv.writer(f).writerow([
                time_s(),
                target,
                rpm1,
                pwm1,
                round(motor1_current_load, 2),
                round(motor1_current_supply, 2),
                rpm2,
                pwm2,
                round(motor2_current_load, 2),
                round(motor2_current_supply, 2),
                round(sync_error, 2)
            ])
    except:
        pass


# ================= RPM THREAD =================
def rpm_loop(sensor_gpio, motor_id):
    global rpm_1, rpm_2
    h = lgpio.gpiochip_open(GPIO_CHIP)
    lgpio.gpio_claim_input(h, sensor_gpio, lgpio.SET_PULL_UP)

    last_level = 1
    last_edge = None
    rpm_samples = deque(maxlen=DT_AVG_WINDOW)

    try:
        while rpm_running:
            now = time.monotonic()
            level = lgpio.gpio_read(h, sensor_gpio)

            if not motors_enabled:
                if motor_id == 1:
                    rpm_1 = 0
                else:
                    rpm_2 = 0
                rpm_samples.clear()
                last_edge = None
                last_level = level
                time.sleep(0.01)
                continue

            if last_level == 1 and level == 0:
                if last_edge:
                    dt = now - last_edge
                    if dt > 0.002:
                        raw_rpm = int(60 / (dt * PULSES_PER_REV))
                        if 0 < raw_rpm < RPM_MAX_VALID:
                            rpm_samples.append(raw_rpm)
                            if len(rpm_samples) >= 2:
                                filtered_val = statistics.median(rpm_samples)
                                if motor_id == 1:
                                    rpm_1 = filtered_val
                                else:
                                    rpm_2 = filtered_val
                last_edge = now

            last_level = level

            if last_edge and (now - last_edge) > STOP_TIMEOUT:
                if motor_id == 1:
                    rpm_1 = 0
                else:
                    rpm_2 = 0
                rpm_samples.clear()
                last_edge = None

            time.sleep(0.0001)
    finally:
        lgpio.gpiochip_close(h)


# ================= PWM UTILS =================
def set_pwm(path, duty):
    try:
        with open(path + "duty_cycle", "w") as f:
            f.write(str(int(duty)))
    except:
        pass


def setup_pwm(path):
    try:
        with open(path + "period", "w") as f:
            f.write(str(PERIOD_NS))
        with open(path + "enable", "w") as f:
            f.write("1")
        set_pwm(path, PWM_STOP)
    except Exception as e:
        print(f"Error setting up PWM at {path}: {e}")


def cleanup_pwm(path):
    set_pwm(path, PWM_STOP)
    time.sleep(0.1)
    try:
        with open(path + "enable", "w") as f:
            f.write("0")
    except:
        pass


# ================= PI CONTROL LOOP WITH RCC =================
def pi_control_loop():
    global current_pwm_1, current_pwm_2
    global rpm_filt_1, rpm_filt_2

    pid1 = PID(0.00001, 0.00008, 0, setpoint=0, sample_time=0.02)
    pid2 = PID(0.00001, 0.00008, 0, setpoint=0, sample_time=0.02)

    pid1.output_limits = (0.0, 1.0)
    pid2.output_limits = (0.0, 1.0)

    MAX_PWM_STEP = 50000
    print_counter = 0

    while rpm_running:
        start_loop = time.monotonic()

        rpm_filt_1 = RPM_FILTER_ALPHA * rpm_1 + (1 - RPM_FILTER_ALPHA) * rpm_filt_1
        rpm_filt_2 = RPM_FILTER_ALPHA * rpm_2 + (1 - RPM_FILTER_ALPHA) * rpm_filt_2

        if motors_enabled:
            # Reference Cross-Coupling: P-compensator
            e_sync = rpm_filt_1 - rpm_filt_2
            pid1.setpoint = target_rpm - K_SYNC * e_sync
            pid2.setpoint = target_rpm + K_SYNC * e_sync

            power1 = pid1(rpm_filt_1)
            target_pwm1 = PWM_STOP - (power1 * PWM_RANGE)
            diff1 = target_pwm1 - current_pwm_1
            current_pwm_1 += clamp(diff1, -MAX_PWM_STEP, MAX_PWM_STEP)
            set_pwm(PWM1, current_pwm_1)

            power2 = pid2(rpm_filt_2)
            target_pwm2 = PWM_STOP - (power2 * PWM_RANGE)
            diff2 = target_pwm2 - current_pwm_2
            current_pwm_2 += clamp(diff2, -MAX_PWM_STEP, MAX_PWM_STEP)
            set_pwm(PWM2, current_pwm_2)

            log_motors(
                CSV_FILE, target_rpm,
                int(rpm_filt_1), int(current_pwm_1),
                int(rpm_filt_2), int(current_pwm_2),
                e_sync
            )

            print_counter += 1
            if print_counter % 10 == 0:
                print(
                    f"RPM1: {int(rpm_filt_1)} | "
                    f"RPM2: {int(rpm_filt_2)} | "
                    f"e_sync: {e_sync:.1f} | "
                    f"I_load1: {motor1_current_load:.2f} A | "
                    f"I_load2: {motor2_current_load:.2f} A"
                )
        else:
            pid1.reset()
            current_pwm_1 = float(PWM_STOP)
            set_pwm(PWM1, PWM_STOP)
            pid2.reset()
            current_pwm_2 = float(PWM_STOP)
            set_pwm(PWM2, PWM_STOP)
            print_counter = 0

        sleep_time = 0.02 - (time.monotonic() - start_loop)
        if sleep_time > 0:
            time.sleep(sleep_time)


# ================= START =================
def _write_csv_header():
    with open(CSV_FILE, "w", newline="") as f:
        csv.writer(f).writerow([
            "time", "target_rpm",
            "rpm_m1", "pwm_m1", "current_load_A_m1", "current_supply_A_m1",
            "rpm_m2", "pwm_m2", "current_load_A_m2", "current_supply_A_m2",
            "sync_error"
        ])


def start():
    global rpm_running, ina_running

    setup_pwm(PWM1)
    setup_pwm(PWM2)
    time.sleep(0.5)

    threads = [
        threading.Thread(target=rpm_loop, args=(SENSOR_1, 1), daemon=True),
        threading.Thread(target=rpm_loop, args=(SENSOR_2, 2), daemon=True),
        threading.Thread(target=pi_control_loop, daemon=True),
        threading.Thread(target=ina219_loop, daemon=True),
    ]

    for t in threads:
        t.start()

    try:
        control_loop()
    except KeyboardInterrupt:
        pass
    finally:
        rpm_running = False
        ina_running = False
        time.sleep(0.2)
        cleanup_pwm(PWM1)
        cleanup_pwm(PWM2)
        print("\nFinished.")


# ================= INTERFACE =================
def ask_rpm():
    while True:
        try:
            v = int(input("Enter target RPM (500–1500): "))
            if 500 <= v <= 1500:
                return v
            print("Out of range.")
        except ValueError:
            print("Enter a number.")


def control_loop():
    global motors_enabled
    global target_rpm
    global start_time

    print("\nCommands: w (start), s (stop), x (exit)")
    while True:
        cmd = input("> ").strip().lower()

        if cmd == "w":
            target_rpm = ask_rpm()
            start_time = time.monotonic()
            _write_csv_header()
            motors_enabled = True

        elif cmd == "s":
            motors_enabled = False

        elif cmd == "x":
            break


if __name__ == "__main__":
    start()
