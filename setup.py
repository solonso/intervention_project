from setuptools import setup, find_packages

setup(
    name="intervention_project",
    version="0.1",
    packages="intervention_project",
    package_dir={"": "src"},
    install_requires=[
        # Add any dependencies your project needs here, for example:
        # "numpy",
        # "rospy",
        # "py_trees", 
        # Add more packages as required
    ],
    
    include_package_data=True,
    zip_safe=False,
)
