from glob import glob

from setuptools import setup

setup(
    name="himat_bringup",
    version="0.1.0",
    packages=[],
    data_files=[("share/ament_index/resource_index/packages", ["resource/himat_bringup"]),
                ("share/himat_bringup", ["package.xml"]),
                ("share/himat_bringup/launch", glob("launch/*.py")),
                ("share/himat_bringup/params", glob("params/*.parm")),
                ("share/himat_bringup/config", glob("config/*.yaml"))],
    install_requires=["setuptools"],
    zip_safe=True,
)
