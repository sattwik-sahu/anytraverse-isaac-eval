"""Go2, blind (proprioception only, 48-dim obs like the bundled flat policy), on terrain like the eval worlds.

The eval worlds (assets/worlds/*/nav/heightmap.npy, 0.25 m grid) are rolling: slope p50 ~5 deg, p95 ~12 deg,
p99 ~18 deg, with few-cm bumps from ground cover. No stairs or boxes. So the curriculum mixes:
  waves (rolling hills), pyramid slopes up/down (up to ~22 deg), random rough ground (1-6 cm), and a little flat.
Every randomization of the stock rough task is kept (friction, base mass, CoM, pushes, reset pose/joints,
observation noise). PhysX backend: the policy is deployed with Isaac Sim 6.2's PhysX RobotPolicyRunner.
"""

import isaaclab.terrains as terrain_gen
from isaaclab.terrains import TerrainGeneratorCfg
from isaaclab.utils import configclass

from ..go2.rough_env_cfg import UnitreeGo2RoughEnvCfg

OFFROAD_TERRAINS_CFG = TerrainGeneratorCfg(
    size=(8.0, 8.0),
    border_width=20.0,
    num_rows=10,
    num_cols=20,
    horizontal_scale=0.1,
    vertical_scale=0.005,
    slope_threshold=0.75,
    use_cache=False,
    sub_terrains={
        "flat": terrain_gen.MeshPlaneTerrainCfg(proportion=0.05),
        "waves": terrain_gen.HfWaveTerrainCfg(proportion=0.3, amplitude_range=(0.02, 0.25), num_waves=2,
                                              border_width=0.25),
        "random_rough": terrain_gen.HfRandomUniformTerrainCfg(proportion=0.25, noise_range=(0.01, 0.06),
                                                              noise_step=0.01, border_width=0.25),
        "slope_up": terrain_gen.HfPyramidSlopedTerrainCfg(proportion=0.2, slope_range=(0.0, 0.4),
                                                          platform_width=2.0, border_width=0.25),
        "slope_down": terrain_gen.HfInvertedPyramidSlopedTerrainCfg(proportion=0.2, slope_range=(0.0, 0.4),
                                                                    platform_width=2.0, border_width=0.25),
    },
)


@configclass
class Go2OffroadBlindEnvCfg(UnitreeGo2RoughEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.terrain.terrain_generator = OFFROAD_TERRAINS_CFG
        # blind: the height scanner stays only for the base-height reward, the policy never sees it
        self.observations.policy.height_scan = None
        # commands cover the Nav2 limits used in the eval (go2: vx 1.0, vy 0.4, wz 1.5)
        self.commands.base_velocity.ranges.ang_vel_z = (-1.5, 1.5)


@configclass
class Go2OffroadBlindEnvCfg_PLAY(Go2OffroadBlindEnvCfg):
    def __post_init__(self):
        super().__post_init__()
        self.scene.num_envs = 32
        self.scene.env_spacing = 2.5
        self.episode_length_s = 40.0
        gen = self.scene.terrain.terrain_generator
        gen.num_rows, gen.num_cols, gen.curriculum = 4, 4, False
        gen.difficulty_range = (0.6, 1.0)
        self.observations.policy.enable_corruption = False
        self.events.base_external_force_torque = None
        self.events.push_robot = None
        self.commands.base_velocity.ranges.lin_vel_x = (0.6, 1.0)
        self.commands.base_velocity.ranges.lin_vel_y = (0.0, 0.0)
        self.commands.base_velocity.ranges.heading = (0.0, 0.0)
