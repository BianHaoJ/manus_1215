from setuptools import find_packages, setup

package_name = 'retargeting'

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
    maintainer='swei',
    maintainer_email='song.wei@venetx.cn',
    description='TODO: Package description',
    license='TODO: License declaration',
    entry_points={
        'console_scripts': [
            'inspire_ik = retargeting.inspire_ik:main',
            'xhand_m1_controller = retargeting.xhand_without_sim:main',
            'xhand_from_file = retargeting.xhand_from_file:main',
        ],
    },
)
