from setuptools import setup

setup(
    name="jointsysid",
    version="0.1.0",
    python_requires=">=3.10",
    install_requires=["numpy", "scipy", "PyYAML", "matplotlib"],
    packages=["experiment", "raitdog_identification_core"],
    py_modules=["identify_from_file", "plot_compensation_result"],
    package_dir={
        "experiment": "experiment",
        "raitdog_identification_core": "identification/raitdog_identification_core",
        "": "experiment",
    },
    entry_points={"console_scripts": ["jointsysid=experiment.cli:main"]},
)
