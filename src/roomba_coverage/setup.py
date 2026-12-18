from setuptools import find_packages, setup

package_name = 'roomba_coverage'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='ubuntu',
    maintainer_email='ubuntu@todo.todo',
    description='Lawn coverage tracker and planner',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'coverage_tracker = roomba_coverage.coverage_tracker:main',
            'coverage_planner = roomba_coverage.coverage_planner:main',
        ],
    },
)
