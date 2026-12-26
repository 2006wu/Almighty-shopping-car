#!/usr/bin/env python3
"""Check repository syntax and model/config consistency without ROS or Docker."""
from pathlib import Path
import py_compile
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
import yaml
import xacro


ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT/'ros2_ws/src'


def check_bridges():
    """Check that the split bridges preserve the sensor contract."""
    # Split bridge entries must exactly preserve the canonical simulation contract.
    canonical = yaml.safe_load((SRC/'shopping_robot_gazebo/config/bridge.yaml').read_text())
    split = []
    for name in ('common', 'lidar', 'imu', 'base'):
        split.extend(yaml.safe_load((SRC/f'shopping_robot_gazebo/config/bridge_{name}.yaml').read_text()))
    assert sorted(canonical, key=lambda e: e['ros_topic_name']) == sorted(split, key=lambda e: e['ros_topic_name'])
    assert len({e['ros_topic_name'] for e in split}) == len(split)


def main():
    check_bridges()

    def owned(paths):
        return sorted(p for p in paths if 'third_party' not in p.relative_to(ROOT).parts)

    yaml_files = owned([*ROOT.rglob('*.yaml'), *ROOT.rglob('*.rviz')])
    for path in yaml_files:
        yaml.safe_load(path.read_text())
    xml_files = owned([*ROOT.rglob('*.xml'), *ROOT.rglob('*.sdf'),
                        *ROOT.rglob('*.urdf'), *ROOT.rglob('*.xacro')])
    for path in xml_files:
        ET.parse(path)
    python_files = owned(ROOT.rglob('*.py'))
    with tempfile.TemporaryDirectory(prefix='shopping-check-') as tmp:
        for index, path in enumerate(python_files):
            py_compile.compile(str(path), cfile=str(Path(tmp)/f'{index}.pyc'), doraise=True)
        model = SRC/'shopping_robot_description/urdf/shopping_robot.urdf.xacro'
        for mode in ('ekf', 'ground_truth'):
            expanded = xacro.process_file(str(model), mappings={
                'odom_source': mode}).toxml()
            robot = ET.fromstring(expanded)
            Path(tmp, f'robot_{mode}.urdf').write_text(expanded)
            assert {link.get('name') for link in robot.findall('link')} == {
                'base_footprint', 'base_link', 'laser_link', 'imu_link',
                'front_left_wheel', 'front_right_wheel', 'rear_left_wheel', 'rear_right_wheel'}
            assert len(robot.findall("joint[@type='continuous']")) == 4
            publishers = [p for p in robot.findall('.//plugin')
                          if p.get('name').endswith('::OdometryPublisher')]
            assert len(publishers) == (2 if mode == 'ground_truth' else 1)
    sys.path.insert(0, str(SRC/'shopping_robot_gazebo'))
    from shopping_robot_sim.scenarios import load_scenario, generate_world
    config = SRC/'shopping_robot_gazebo/config'
    scenarios = sorted((config/'scenarios').glob('*.yaml'))
    for path in scenarios:
        scenario = load_scenario(config, path.stem)
        generated = ET.fromstring(generate_world(SRC/'shopping_robot_gazebo/worlds/supermarket.sdf', scenario))
        for plugin in generated.findall('.//plugin'):
            assert plugin.get('filename').startswith('ignition-gazebo-')
            assert plugin.get('name').startswith('ignition::gazebo::systems::')
    shell_files = sorted([*ROOT.glob('scripts/**/*.sh'), *ROOT.glob('docker/**/*entrypoint')])
    for path in shell_files:
        subprocess.run(['bash', '-n', str(path)], check=True)
    print(f'PASS: bridge contracts; {len(yaml_files)} YAML/RViz, {len(xml_files)} XML/SDF/xacro, '
          f'{len(python_files)} Python, {len(shell_files)} Bash, {len(scenarios)} scenarios; '
          'xacro expansion in ekf and ground_truth modes')


if __name__ == '__main__':
    main()
