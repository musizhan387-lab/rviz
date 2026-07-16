from setuptools import setup

package_name = 'lens110_vr_arm_teleop'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='yvjia',
    maintainer_email='yvjia@example.com',
    description='FK smoke test node using Pinocchio for LZ01 robot',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fk_check_node = lens110_vr_arm_teleop.fk_check_node:main',
        ],
    },
)
