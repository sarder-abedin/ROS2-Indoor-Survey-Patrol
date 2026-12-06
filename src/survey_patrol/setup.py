from setuptools import find_packages, setup

PACKAGE = "survey_patrol"

setup(
    name=PACKAGE,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{PACKAGE}"]),
        (f"share/{PACKAGE}", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="sarder-abedin",
    maintainer_email="sarder.abedin@gmail.com",
    description="The glue nodes of the indoor survey patrol.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "readiness = survey_patrol.readiness:main",
        ],
    },
)
