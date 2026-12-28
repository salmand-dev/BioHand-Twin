"""Neural control layer (M3) on top of the MuJoCo muscle model.

Everything here produces or shapes **excitation** (``data.ctrl``). Muscle force, activation dynamics and
joint torque are computed by MuJoCo only. All components are computational abstractions; see
docs/NEURAL_CONTROL.md for what each one represents and what it does not.
"""
