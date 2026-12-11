from glob import glob
from setuptools import find_packages, setup
setup(name='hanyang_autonomy', version='1.0.0', packages=find_packages(),
 data_files=[('share/ament_index/resource_index/packages',['resource/hanyang_autonomy']),
 ('share/hanyang_autonomy',['package.xml']),
 ('share/hanyang_autonomy/launch',glob('launch/*.launch.py')),
 ('share/hanyang_autonomy/config',glob('config/*')),
 ('share/hanyang_autonomy/models',glob('models/*'))],
 install_requires=['setuptools'], zip_safe=True,
 entry_points={'console_scripts':[
  'autonomy = hanyang_autonomy.main_node:main',
  'object_detection = hanyang_autonomy.object_detection:main',
  'perception_judge = hanyang_autonomy.judgment_node:main',
  'lane = hanyang_autonomy.lane_node:main',
  'road_observer = hanyang_autonomy.road_node:main',
  'cone_observer = hanyang_autonomy.cone_node:main',
  'cone_preview = hanyang_autonomy.cone_preview:main',
  'cone_evaluate = hanyang_autonomy.cone_evaluate:main',
  'fast_main = hanyang_autonomy.fast.fast_main:main',
  'fast_lane = hanyang_autonomy.fast.fast_lane:main',
  'fast_detection = hanyang_autonomy.fast.onnx_detection:main',
 ]})
