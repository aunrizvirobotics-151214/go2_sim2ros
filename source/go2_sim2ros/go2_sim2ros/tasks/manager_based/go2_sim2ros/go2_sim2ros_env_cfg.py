"""Go2 flat-ground velocity tracking.

Inherits Isaac Lab's Go2 flat config unchanged; later experiments override fields here.
"""
from isaaclab.utils import configclass
from isaaclab_tasks.manager_based.locomotion.velocity.config.go2.flat_env_cfg import UnitreeGo2FlatEnvCfg


@configclass
class Go2FlatEnvCfg(UnitreeGo2FlatEnvCfg):
    """Training config: identical to Isaac Lab's for now."""

    pass


@configclass
class Go2FlatEnvCfg_PLAY(Go2FlatEnvCfg):
    """Evaluation config: fewer robots, no noise, no pushes."""

    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 50
        self.scene.env_spacing = 2.5
        self.observations.policy.enable_corruption = False
        self.events.base_external_force_torque = None
        self.events.push_robot = None
