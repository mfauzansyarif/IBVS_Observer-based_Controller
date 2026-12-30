from setuptools import setup

package_name = 'ibvs_smc'
setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    description='IBVS SMC/STSMC controller (separate package)',
    license='MIT',
    entry_points={'console_scripts': ['ibvs_smc = ibvs_smc.ibvs_smc_node:main']},
)
