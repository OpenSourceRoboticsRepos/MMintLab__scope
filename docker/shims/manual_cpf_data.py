# Replication shim: scripts/experiment.py imports FrankaArm from a module
# `manual_cpf_data` that is not in the repository; the class lives in
# scripts/franka_arm.py.
from franka_arm import FrankaArm  # noqa: F401
