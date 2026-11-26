from setuptools import setup

package_name = 'img_proc'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Fahri Furkan Sagir',
    maintainer_email='151861238+fahrifurkansagir@users.noreply.github.com',
    description='OAK-1 Lite DepthAI YOLOv8n VPU object detection and compressed JPEG image streaming nodes for Kasif Celebi.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'image_proc = img_proc.ImageProcc:main',
            'image_proc_label = img_proc.ImageProccLabels:main',
        ],
    },
)
