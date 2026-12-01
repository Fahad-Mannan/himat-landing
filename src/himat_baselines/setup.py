from glob import glob

from setuptools import setup

setup(
    name="himat_baselines",
    version="0.1.0",
    packages=["himat_baselines"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/himat_baselines"]),
                ("share/himat_baselines", ["package.xml"]),
                ("share/himat_baselines/config", glob("config/*.yaml"))],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["plnd_bridge = himat_baselines.plnd_bridge:main",
                                      "plnd_a_mission = himat_baselines.plnd_a_mission:main"]},
)
