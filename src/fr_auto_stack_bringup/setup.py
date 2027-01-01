from setuptools import find_packages, setup

package_name = 'fr_auto_stack_bringup'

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
    description='Bringup and station TF configuration for FR Auto Stack',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hand_eye_tf_publisher = '
            'fr_auto_stack_bringup.hand_eye_tf_publisher:main',
            'eye_in_hand_tf_publisher = '
            'fr_auto_stack_bringup.eye_in_hand_tf_publisher:main',
        ],
    },
)
