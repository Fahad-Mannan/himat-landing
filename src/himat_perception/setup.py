from setuptools import setup

setup(
    name="himat_perception",
    version="0.1.0",
    packages=["himat_perception"],
    data_files=[("share/ament_index/resource_index/packages", ["resource/himat_perception"]),
                ("share/himat_perception", ["package.xml"])],
    install_requires=["setuptools"],
    zip_safe=True,
    entry_points={"console_scripts": ["tag_localizer = himat_perception.tag_localizer:main",
                                      "tag_ext_nav = himat_perception.tag_ext_nav:main"]},
)
