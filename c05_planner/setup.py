from setuptools import setup
pkg = "c05_planner"
setup(
    name=pkg, version="0.1.0", packages=[pkg],
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + pkg]),
                ("share/" + pkg, ["package.xml"]),
                ("share/" + pkg + "/launch", ["launch/c05_planner.launch.py"]),
                ("share/" + pkg + "/config", ["config/field.json"])],
    install_requires=["setuptools"], zip_safe=True,
    description="C05 bottle-hitting planner (Mode A explore / Mode B photo prior)",
    license="MIT", tests_require=["pytest"],
    entry_points={"console_scripts": [
        "planner = c05_planner.node:main",
        "sim = c05_planner.cli:sim_main",
        "check_prior = c05_planner.cli:check_main",
    ]},
)
