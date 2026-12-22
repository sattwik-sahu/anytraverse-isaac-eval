from setuptools import find_packages, setup

setup(
    name="anytraverse_sim_eval",
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/anytraverse_sim_eval"]),
        ("share/anytraverse_sim_eval", ["package.xml"]),
        ("share/anytraverse_sim_eval/launch", ["launch/robot_io.launch.py", "launch/anytraverse_support.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": [
        "eval = anytraverse_sim_eval.cli:eval_main",
        "sim = anytraverse_sim_eval.cli:sim_main",
        "spawn = anytraverse_sim_eval.cli:spawn_main",
        "bag_throttle = anytraverse_sim_eval.bag_throttle:main",
    ]},
)
