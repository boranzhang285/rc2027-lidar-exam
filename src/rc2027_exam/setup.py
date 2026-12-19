from collections import defaultdict
from pathlib import Path

from setuptools import find_packages, setup


NAME = 'rc2027_exam'
SHARE = f'share/{NAME}'
files = defaultdict(list)
files['share/ament_index/resource_index/packages'].append(f'resource/{NAME}')
files[SHARE].extend(('package.xml', 'README.md'))
for directory in ('config', 'launch', 'urdf', 'maps', 'worlds', 'models', 'docs'):
    for path in sorted(Path(directory).rglob('*')):
        if path.is_file() and '__pycache__' not in path.parts:
            files[f'{SHARE}/{path.parent}'].append(str(path))

setup(
    name=NAME, version='0.1.0', packages=find_packages(),
    data_files=list(files.items()), install_requires=['setuptools'], zip_safe=False,
    entry_points={'console_scripts': [
        'exam_teleop = rc2027_exam.exam_teleop:main',
        'exam_map_viewer = rc2027_exam.map_viewer:main',
        'student_lidar_mission = rc2027_exam.student_lidar_mission:main',
        'student_vision_mission = rc2027_exam.student_vision_mission:main',
    ]},
)
