from setuptools import find_packages, setup

package_name = 'Sentry_state'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools', 'matplotlib'],
    zip_safe=True,
    maintainer='sb',
    maintainer_email='ykq31415926@163.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'sentry_state = Sentry_state.main:main',
            'record_sentry_state_bag = Sentry_state.record_sentry_state_bag:main',
            'mock_referee_server = Sentry_state.mock_referee_server:main',
        ],
    },
)
