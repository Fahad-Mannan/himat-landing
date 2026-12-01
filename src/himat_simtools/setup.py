from glob import glob

from setuptools import setup

setup(
    name="himat_simtools",
    version="0.1.0",
    packages=["himat_simtools"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/himat_simtools"]),
                ("share/himat_simtools", ["package.xml"]),
                ("share/himat_simtools/config", glob("config/*.yaml"))],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["gps_error_injector = himat_simtools.gps_error_injector:main"]},
)
