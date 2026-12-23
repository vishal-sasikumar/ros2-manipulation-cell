from setuptools import setup

package_name = 'manip_cell_tasks'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/jobs.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vishal Sasikumar',
    maintainer_email='vishal772574@gmail.com',
    description='Task manager that runs a list of pick and place jobs.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'cell_operator = manip_cell_tasks.cell_operator:main',
            'task_manager = manip_cell_tasks.task_manager:main',
        ],
    },
)
