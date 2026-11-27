# lit-go2 — sim-to-real on a legged robot (Unitree go2)

Part of **[LitSim](https://github.com/Vijay-V-Scientific/litsim)** by V-Scientific
— a light MuJoCo simulation, control and task layer for robotics research.

This is the quadruped experiment: hold a body *pose* — a height and an attitude —
when there is no joint that commands either. The legs are bare torque motors and the
body's orientation is a quaternion. You hold the height of the torso by modulating
twelve joint torques through a posture map measured on the design model.

## The experiment

The go2 holds a 12 mm crouch below where a plain joint PD settles. Two controllers:

- **open-loop** — a joint PD holding the home posture: tracks the design model, but
  sags on every real world.
- **closed-loop** — LitSim's `BalanceController`: an inner joint PD around an outer
  pose loop that maps `[height, roll, pitch]` error to a leg-posture correction
  through the posture Jacobian, plus an anti-windup integral that removes steady
  droop without knowing the mass, and a tilt-priority guard that spends every leg on
  righting the robot before holding height.

The Jacobian is built on the **nominal** model, then run unchanged through masses
±20%, gain ±20%, damping 0.5–2.0×, timestep ±20% and the full `LoopbackBridge` wire
impairments.

## Measured result

| | open-loop joint PD | closed-loop balance |
|---|---|---|
| 16 randomised hardware worlds (8 mm / 0.30 rad tol.) | **1 / 16** | **16 / 16** |

The joint PD holds the nominal stance but falls short of the crouch the moment the
hardware disagrees with the model; the balance loop holds the commanded height on
every world.

## Install & run

```bash
python -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
python go2_balance_s2r.py               # add --worlds 32 for more samples
```

Headless (no display): prefix with `MUJOCO_GL=egl`.

## Files

- `go2_balance_s2r.py` — the whole experiment; prints the table above.
