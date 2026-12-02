from setuptools import find_packages, setup
package_name = 'intelligent_arm_perception'
setup(name=package_name, version='0.1.0', packages=find_packages(), data_files=[('share/ament_index/resource_index/packages', ['resource/' + package_name]), ('share/' + package_name, ['package.xml'])], install_requires=['setuptools'], zip_safe=True, maintainer='Intelligent Arm Contributors', maintainer_email='maintainer@example.com', description='RGB-D perception package scaffold; geometric position baseline planned.', license='BSD-3-Clause', entry_points={'console_scripts': []})
