"""Blind Go2 velocity tracking on rolling offroad terrain (the AnyTraverse eval worlds).

Mounted into the Isaac Lab 3.0 container at isaaclab_tasks/core/velocity/config/go2_anytraverse, so
isaaclab_tasks registers it like the stock tasks.
"""

import gymnasium as gym

from . import agents

gym.register(
    id="AnyTraverse-Velocity-Offroad-Blind-Go2",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.env_cfg:Go2OffroadBlindEnvCfg",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}:Go2OffroadBlindPPORunnerCfg",
        "default_agent": "rsl_rl",
    },
)

gym.register(
    id="AnyTraverse-Velocity-Offroad-Blind-Go2-Play",
    entry_point="isaaclab.envs:ManagerBasedRLEnv",
    disable_env_checker=True,
    kwargs={
        "env_cfg_entry_point": f"{__name__}.env_cfg:Go2OffroadBlindEnvCfg_PLAY",
        "rsl_rl_cfg_entry_point": f"{agents.__name__}:Go2OffroadBlindPPORunnerCfg",
        "default_agent": "rsl_rl",
    },
)
