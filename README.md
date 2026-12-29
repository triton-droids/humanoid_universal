# Humanoid Universal Layer (`triton-droids/humanoid_universal`)

Platform-agnostic ROS 2 soccer, safety, perception, localization, obstacle avoidance,
BehaviorTree, and RoboCup GameController compliance packages shared across all
Triton Droids humanoid platforms (custom Triton, Booster K1, Booster T1).

This repository contains **zero** robot-specific hardware SDKs, CAN drivers, URDFs,
or RL locomotion policies. Hardware repositories mount it as a `git submodule`:

- **Triton custom humanoid** (`triton-droids/embedded`): mounted at `humanoid_universal/`
- **Booster K1 / T1** (`triton-droids/robocup-simulations`): mounted at `booster/humanoid_universal/`

## Packages (`platforms/universal_packages.txt`)

| Layer | Packages |
| --- | --- |
| Interfaces & Compliance | `platform_interfaces`, `humanoid_robocup_game` |
| Decision & Mode | `humanoid_task_bt`, `humanoid_mode_manager`, `humanoid_bringup` |
| Safety | `humanoid_safety`, `humanoid_safety_cpp` |
| Perception & Navigation | `humanoid_vision`, `humanoid_ball_chase`, `humanoid_localization`, `humanoid_localization_cpp`, `humanoid_obstacle_cpp` |

## Build

```bash
# Universal layer only
scripts/build_universal.sh --dry-run

# Combined single-workspace build with a platform's ROS packages
scripts/build_universal.sh \
  --extra-ros-dir /path/to/platform/ros \
  --extra-pkgs booster_sdk_client,booster_platform_adapter,booster_k1_vision \
  --workspace-dir /path/to/ws --sequential
```

## Verify platform-independence boundary

```bash
python3 scripts/check_platform_deps.py
```
