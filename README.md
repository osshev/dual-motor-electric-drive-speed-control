# Dual-Motor BLDC Speed Controller

Raspberry Pi 5 program for PI speed control of two BLDC motors with current monitoring and CSV telemetry. Two control modes:

- **Independent control** (`pi_two_motors.py`) — each motor has its own PI controller, no coupling
- **Reference Cross-Coupling** (`pi_rcc_sync.py`) — P-compensator synchronizes both motors by adjusting their setpoints based on speed difference

## Hardware

| Component | Spec |
|---|---|
| SBC | Raspberry Pi 5 |
| ESC | SimonK 40A, 2-3S (via optocoupler) |
| RPM sensor | TCRT5000 (2 marks/rev), GPIO 9/10 |
| Current sensor | INA219 (I2C: 0x40–0x45), ADC_128SAMP |
| Supply | 11.1 V |
| Load | DC generators + switchable resistors (5 Ω / 1 Ω) |

## Requirements

- **Python 3.11+**
- `simple-pid` (pip)
- `lgpio`, `ina219` — system-level packages on Raspberry Pi OS

## Quick Start

```bash
pip install simple-pid

# Independent control
python pi_two_motors.py

# Reference Cross-Coupling synchronization
python pi_rcc_sync.py
```

### CLI Commands

| Key | Action |
|---|---|
| `w` | Start — enter target RPM (500–1500) |
| `s` | Stop both motors |
| `x` | Exit |

## Architecture

Each file is self-contained. Four daemon threads + main CLI thread:

- **rpm_loop ×2** — GPIO polling (100 μs), falling edge detection, median filter (window 3)
- **pi_control_loop** — 20 ms cycle: EMA filter (α=0.5) → PI controller (Kp=1e-5, Ki=8e-5) → PWM rate limiter (±50k ns/step) → sysfs
- **ina219_loop** — ~50 ms cycle, 4× INA219 reads (load + supply per motor)
- **control_loop** — interactive CLI (main thread)

### Reference Cross-Coupling (`pi_rcc_sync.py`)

Adds a P-compensator that modifies each motor's setpoint based on the synchronization error:

```
e_sync = ω₁ − ω₂
ω_ref1 = target_rpm − K_SYNC · e_sync
ω_ref2 = target_rpm + K_SYNC · e_sync
```

| Parameter | Value | Purpose |
|---|---|---|
| `K_SYNC` | 0.8 | P-compensator gain (0 = independent, 1 = full correction) |

## Output

- `motors_pi.csv` — independent control: `time, target_rpm, rpm_m1, pwm_m1, current_load_A_m1, current_supply_A_m1, rpm_m2, pwm_m2, current_load_A_m2, current_supply_A_m2`
- `rcc_sync_motors.csv` — RCC sync: same columns + `sync_error`

## License

License: MIT
