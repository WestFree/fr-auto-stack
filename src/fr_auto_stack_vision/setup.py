from setuptools import find_packages, setup

package_name = 'fr_auto_stack_vision'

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
    description='Vision perception package for FR Auto Stack',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'mock_vision_node = fr_auto_stack_vision.mock_vision_node:main',
            'vision_node = fr_auto_stack_vision.vision_node:main',
        ],
    },
)
