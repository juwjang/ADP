from setuptools import setup
from glob import glob
setup(name='mpc_controller',version='0.1.0',packages=['mpc_controller'],data_files=[('share/ament_index/resource_index/packages',['resource/mpc_controller']),('share/mpc_controller',['package.xml']),('share/mpc_controller/launch',glob('launch/*')),('share/mpc_controller/config',glob('config/*'))],install_requires=['setuptools','numpy','scipy','osqp'],entry_points={'console_scripts':['mpc=mpc_controller.node:main']})
