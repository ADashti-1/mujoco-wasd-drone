# MuJoCo WASD Drone

A minimal keyboard-controlled quadcopter-style rigid body for a first MuJoCo demo.

## 1. Install

Use Python 3.10 or newer. Open a terminal in this folder and run:

```bash
python -m venv .venv
```

Activate it:

**Windows PowerShell**
```powershell
.venv\Scripts\Activate.ps1
```

**Windows Command Prompt**
```bat
.venv\Scripts\activate
```

**macOS / Linux**
```bash
source .venv/bin/activate
```

Then install dependencies:

```bash
python -m pip install --upgrade pip
pip install -r requirements.txt
```

## 2. Run

Keep `drone.xml` and `main.py` in the same folder, then run:

```bash
python main.py
```

A MuJoCo viewer should open with the drone above the ground.

## 3. Controls

| Key | Action |
|---|---|
| W / S | Forward / backward |
| A / D | Left / right |
| Space | Ascend |
| Left Ctrl | Descend |
| Q / E | Yaw left / right |
| Esc | Quit |

The red marker indicates the drone's local forward (+X) direction.

## 4. Important: what this first version simulates

This is deliberately a simple **keyboard-controlled rigid-body demo**. Python applies forces and yaw torque directly to the drone body. The four propeller discs are visual geometry; they are not individually powered motors.

That makes it useful as a starting point for learning MuJoCo, keyboard input, rigid-body dynamics and simulation loops. It is not yet a realistic flight controller or a motor-level quadcopter model.

## 5. Useful next upgrades

1. Replace direct body forces with four individual rotor thrust forces.
2. Add roll/pitch/yaw PID stabilisation.
3. Add an onboard camera and range sensors.
4. Add waypoint navigation or a basic autonomous controller.

## Troubleshooting

- If `import mujoco` fails, activate the virtual environment and run `pip install -r requirements.txt`.
- If the viewer does not open, update your graphics drivers and try running from a normal desktop terminal.
- If the drone drifts or feels too responsive, adjust `LINEAR_DRAG`, `HORIZONTAL_ACCEL` and `VERTICAL_ACCEL` near the top of `main.py`.
