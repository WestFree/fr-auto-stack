from glob import glob

from setuptools import find_packages, setup

package_name = 'fr_auto_stack_task'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/urdf', glob('urdf/*.urdf')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='FR Auto Stack Maintainers',
    maintainer_email='maintainer@example.com',
    description='Task sequencing for FR Auto Stack',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'single_carton_demo = fr_auto_stack_task.single_carton_demo:main',
            'goto_above = fr_auto_stack_task.goto_above:main',
            'gripper_pick_place_demo = '
            'fr_auto_stack_task.gripper_pick_place_demo:main',
            'gripper_pick_place_sim = '
            'fr_auto_stack_task.gripper_pick_place_sim:main',
            'task_node = fr_auto_stack_task.task_node:main',
            'configure_bottle_scene = fr_auto_stack_task.site_scene:main',
            'site_preview = fr_auto_stack_task.site_preview:main',
            'bottle2_runner = fr_auto_stack_task.bottle2_runner:main',
            'live_joint_bridge = '
            'fr_auto_stack_task.live_joint_bridge:main',
        ],
    },
)
