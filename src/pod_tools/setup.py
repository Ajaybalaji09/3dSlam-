from glob import glob
from setuptools import setup

setup(
    name="pod_tools",
    version="0.1.0",
    packages=["pod_tools"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/pod_tools"]),
        ("share/pod_tools", ["package.xml"]),
        ("share/pod_tools/scripts", glob("scripts/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={
        "console_scripts": [
            "sync_check = pod_tools.sync_check:main",
            "cad_extrinsics = pod_tools.cad_extrinsics:main",
            "level_check = pod_tools.level_check:main",
            "odom_to_tum = pod_tools.odom_to_tum:main",
            "eval_drift = pod_tools.eval_drift:main",
            "map_saver = pod_tools.map_saver:main",
            "map_render = pod_tools.map_render:main",
            "gravity_align = pod_tools.gravity_align:main",
            "view_pcd = pod_tools.view_pcd:main",
            "health_monitor = pod_tools.health_monitor:main",
            "map_correct_tum = pod_tools.map_correct_tum:main",
        ],
    },
)
