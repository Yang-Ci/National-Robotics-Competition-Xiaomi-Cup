from setuptools import setup

setup(
    name="xiaomi_cup",
    version="1.0.0",
    packages=["cup", "cup.wire"],
    package_data={"cup": ["course.yaml"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/xiaomi_cup"]),
        ("share/xiaomi_cup", ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML", "numpy"],
    zip_safe=False,
    maintainer="Yang-Ci",
    maintainer_email="Yang-Ci@users.noreply.github.com",
    description="2025 Xiaomi Cup course controller",
    license="LicenseRef-Unspecified",
    entry_points={"console_scripts": ["mission = cup.node:main", "simulate = cup.sim:main"]},
)
