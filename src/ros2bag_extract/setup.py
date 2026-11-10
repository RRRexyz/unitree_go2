from setuptools import setup

package_name = 'ros2bag_extract'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='rex',
    maintainer_email='2840722773@qq.com',
    description='从 ROS 2 bag 提取 BTC 回环检测输入，或导出时间对齐的点云/图像',
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'extract = ros2bag_extract.extract:main_extract',
            'quicktest = ros2bag_extract.extract:main_quicktest',
            'export = ros2bag_extract.extract:main_export',
        ],
    },
)
