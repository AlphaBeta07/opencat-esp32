# RobotDog Firmware

ESP32-C3 Super Mini + PCA9685 quad-leg robot dog.

---

## Hardware Wiring

### ESP32-C3 → PCA9685

| ESP32-C3 pin | PCA9685 pin |
|---|---|
| 3.3 V | VCC |
| GND | GND |
| GPIO 8 (SDA) | SDA |
| GPIO 9 (SCL) | SCL |

> Power the servo rail (V+) from a **separate 5–6 V supply** capable of  
> supplying ~2 A (8 × SG90 stall current). Do **not** power servos from  
> the ESP32's 3.3 V pin.

### Servo Channel Map

| Channel | Leg | Joint |
|---|---|---|
| 0 | Front-Left  | Shoulder (hip) |
| 1 | Front-Left  | Knee |
| 2 | Front-Right | Shoulder (hip) |
| 3 | Front-Right | Knee |
| 4 | Rear-Left   | Shoulder (hip) |
| 5 | Rear-Left   | Knee |
| 6 | Rear-Right  | Shoulder (hip) |
| 7 | Rear-Right  | Knee |

---

## Building

This is a [PlatformIO](https://platformio.org/) project.

```bash
# Install PlatformIO CLI, then:
cd robot_dog
pio run                   # compile
pio run --target upload   # flash
pio device monitor        # open serial monitor
```

Or open the folder in VS Code with the PlatformIO extension.

---

## Serial Control

Connect over **USB Serial** (115200 baud) **or** pair with the Bluetooth  
device named **`RobotDog`** and open any serial terminal.

Send commands as plain text terminated with a newline (`\n`).

| Command | Action |
|---|---|
| `FORWARD` | Continuous trot forward |
| `SPIN_LEFT` | Continuous spin left |
| `SPIN_RIGHT` | Continuous spin right |
| `STOP` | Stop and return to neutral stance |
| `STAND` | One-shot: rise to tall stand |
| `CROUCH` | One-shot: sink to low crouch |
| `PUSHUP` | One-shot: push-up repetitions |
| `DANCE` | One-shot: side-to-side dance |
| `WORM` | One-shot: peristaltic worm crawl |
| `JUMP` | One-shot: jump animation |
| `HELP` | Print command list |

Commands are **case-insensitive**.

---

## Tuning Guide

All tuning constants are at the top of `src/main.cpp`.

### Step 1 — Neutral angles

With the dog assembled, send `STOP` and adjust `SERVO_NEUTRAL[]` until  
all four legs stand level and square. Work one channel at a time.

### Step 2 — Direction correction

If a leg moves the wrong way, flip its `SERVO_DIR[]` entry between  
`1` and `-1`. Typically the right-side servos are mirrored.

### Step 3 — Pulse width range

If servos don't reach full travel or hum at limits, adjust:

```cpp
constexpr uint16_t SERVO_MIN_US = 500;   // ~0°
constexpr uint16_t SERVO_MAX_US = 2400;  // ~180°
```

Most SG90 clones sit in the 500–2400 µs range; cheap servos may need  
narrowing to 600–2200 µs to avoid mechanical binding.

### Step 4 — Gait feel

| Constant | Effect |
|---|---|
| `WALK_STEP_MS` | Step timing — lower = faster walk |
| `WALK_AMPLITUDE` | Shoulder swing arc — larger = longer stride |
| `WALK_LIFT` | Knee lift height — larger = higher step |

### Step 5 — Trick parameters

| Constant | Controls |
|---|---|
| `TRICK_STEP_MS` | Speed of trick interpolation |
| `STAND_KNEE_ANGLE` | How tall the dog stands (60–80°) |
| `CROUCH_KNEE_ANGLE` | How low the crouch goes (110–140°) |
| `PUSHUP_REPS` | Number of push-up repetitions |
| `DANCE_SWING` | Shoulder swing amplitude during dance |
| `DANCE_CYCLES` | How many side-to-side cycles |
| `WORM_CYCLES` | How many worm crawl cycles |
| `JUMP_CROUCH_KNEE` | Wind-up depth before jump |
| `JUMP_EXT_KNEE` | Extension angle during jump push-off |

---

## Architecture Notes

- **Gait loop**: `WALK_FORWARD`, `SPIN_LEFT`, and `SPIN_RIGHT` run  
  continuously inside `loop()`. Sending any new command (including  
  `STOP`) interrupts the gait on the next cycle.

- **Tricks** run to completion before the loop checks for a new command.  
  If you need interrupt-able tricks, consider moving animations to a  
  FreeRTOS task and using a flag to abort early.

- **`currentPose[]`** tracks the current offset from neutral for each  
  channel, enabling smooth `interpolateTo()` transitions between any  
  two poses.
