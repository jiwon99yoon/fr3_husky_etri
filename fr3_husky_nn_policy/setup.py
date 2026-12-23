from glob import glob
from setuptools import find_packages, setup

package_name = "fr3_husky_nn_policy"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/config",
            glob("config/*.yaml") + glob("config/*.json"),
        ),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/models", glob("models/*.npz") + glob("models/*.yaml")),
        (
            "share/" + package_name + "/trajectories",
            glob("trajectories/*.csv") + glob("trajectories/*.json"),
        ),
    ],
    scripts=["scripts/generate_reach_action_trajectories.py"],
    install_requires=["setuptools", "numpy", "matplotlib"],
    zip_safe=True,
    maintainer="DYROS",
    maintainer_email="dyros@snu.ac.kr",
    description="CPU NumPy policy deployment for FR3 Husky robots.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "ppo_liftcube_policy_node = fr3_husky_nn_policy.ppo_liftcube_policy_node:main",
            "ppo_liftcube_sim2real_policy_node = fr3_husky_nn_policy.ppo_liftcube_sim2real_policy_node:main",
            "ppo_pickplace_cube_policy_node = fr3_husky_nn_policy.ppo_pickplace_cube_policy_node:main",
            "liftcube_log_summary = fr3_husky_nn_policy.liftcube_log_summary:main",
            "gripper_latency_probe = fr3_husky_nn_policy.gripper_latency_probe:main",
            "cube_pose_check = fr3_husky_nn_policy.cube_pose_check:main",
            "cube_run_summary = fr3_husky_nn_policy.cube_run_summary:main",
            "ppo_reach_policy_node = fr3_husky_nn_policy.ppo_reach_policy_node:main",
            "ppo_boxlift_policy_node = fr3_husky_nn_policy.ppo_boxlift_policy_node:main",
            "box_pose_vision_sim = fr3_husky_nn_policy.box_pose_vision_sim:main",
            "boxlift_start_helper = fr3_husky_nn_policy.boxlift_start_helper:main",
            "policy_move_to_joint = fr3_husky_nn_policy.policy_move_to_joint:main",
            "fr3_consistency_probe_node = fr3_husky_nn_policy.fr3_consistency_probe_node:main",
            "fr3_sysid_node = fr3_husky_nn_policy.fr3_sysid_node:main",
            "fr3_command_response_probe = fr3_husky_nn_policy.fr3_command_response_probe_node:main",
            "reach_target_cli = fr3_husky_nn_policy.reach_target_cli:main",
            "export_ppo_actor = fr3_husky_nn_policy.export_ppo_actor:main",
            "export_cabinet_book_insert_actor = fr3_husky_nn_policy.export_cabinet_book_insert_actor:main",
            "ppo_cabinet_book_insert_policy_node = fr3_husky_nn_policy.ppo_cabinet_book_insert_policy_node:main",
            "cabinet_book_insert_fk_node = fr3_husky_nn_policy.cabinet_book_insert_fk_node:main",
        ],
    },
)
