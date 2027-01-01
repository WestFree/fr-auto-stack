from setuptools import find_packages, setup

package_name = 'fr_auto_stack_calibration'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='FR Auto Stack Maintainers',
    maintainer_email='maintainer@example.com',
    description='Hand-eye calibration tools for FR Auto Stack',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hand_eye_collect = '
            'fr_auto_stack_calibration.hand_eye_collect:main',
            'hand_eye_solve = '
            'fr_auto_stack_calibration.hand_eye_solve:main',
            'eye_in_hand_collect = '
            'fr_auto_stack_calibration.eye_in_hand_collect:main',
            'eye_in_hand_solve = '
            'fr_auto_stack_calibration.eye_in_hand_solve:main',
        ],
    },
)
