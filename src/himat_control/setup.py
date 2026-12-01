from glob import glob

from setuptools import setup

setup(
    name="himat_control",
    version="0.1.0",
    packages=["himat_control"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/himat_control"]),
                ("share/himat_control", ["package.xml"]),
                ("share/himat_control/config", glob("config/*.yaml"))],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["himat_controller = himat_control.node:main"]},
)
