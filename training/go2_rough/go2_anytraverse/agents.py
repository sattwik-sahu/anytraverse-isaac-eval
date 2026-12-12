"""PPO settings: the stock Go2 rough runner (512-256-128 MLP), renamed."""

from isaaclab.utils import configclass

from ..go2.agents.rsl_rl_ppo_cfg import UnitreeGo2RoughPPORunnerCfg


@configclass
class Go2OffroadBlindPPORunnerCfg(UnitreeGo2RoughPPORunnerCfg):
    def __post_init__(self):
        super().__post_init__()
        self.experiment_name = "go2_offroad_blind"
        self.max_iterations = 1500
        self.save_interval = 100
