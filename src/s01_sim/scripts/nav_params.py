#!/usr/bin/env python3
"""Derive a complete stock Humble Nav2 configuration, not a partial YAML replacement."""
import argparse
from pathlib import Path
import yaml
from ament_index_python.packages import get_package_share_directory


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    source = Path(get_package_share_directory('nav2_bringup')) / 'params/nav2_params.yaml'
    params = yaml.safe_load(source.read_text())
    for value in params.values():
        if isinstance(value, dict) and 'ros__parameters' in value:
            value['ros__parameters']['use_sim_time'] = True
    params['amcl']['ros__parameters'].update(base_frame_id='base_footprint', scan_topic='/scan')
    for key in ('local_costmap', 'global_costmap'):
        config = params[key][key]['ros__parameters']
        config.update(use_sim_time=True, robot_base_frame='base_footprint',
                      footprint='[[0.25,0.25],[0.25,-0.25],[-0.25,-0.25],[-0.25,0.25]]')
        config['plugins'] = (['static_layer'] if key == 'global_costmap' else []) + ['voxel_layer', 'inflation_layer']
        config['voxel_layer'] = dict(plugin='nav2_costmap_2d::VoxelLayer', enabled=True,
                                     origin_z=0.0, z_resolution=0.1, z_voxels=16, max_obstacle_height=1.6,
                                     mark_threshold=0, observation_sources='scan depth_down depth_up')
        for name, topic, kind in [
            ('scan', '/scan', 'LaserScan'),
            ('depth_down', '/camera/depth_down/points', 'PointCloud2'),
            ('depth_up', '/camera/depth_up/points', 'PointCloud2'),
        ]:
            config['voxel_layer'][name] = dict(
                topic=topic, data_type=kind, marking=True, clearing=True,
                min_obstacle_height=0.05, max_obstacle_height=1.6,
                obstacle_max_range=4.5 if kind == 'LaserScan' else 3.0,
                raytrace_max_range=5.0 if kind == 'LaserScan' else 3.5,
                obstacle_min_range=0.15 if kind == 'LaserScan' else 0.25,
                raytrace_min_range=0.15 if kind == 'LaserScan' else 0.25,
            )
    dwb = params['controller_server']['ros__parameters']['FollowPath']
    dwb.update(max_vel_x=0.5, max_speed_xy=0.5, max_vel_theta=1.0)
    critics = list(dwb.get('critics', []))
    if 'BaseObstacle' not in critics:
        critics.append('BaseObstacle')
    dwb['critics'] = critics
    dwb['BaseObstacle.scale'] = 0.02
    if 'velocity_smoother' in params:
        params['velocity_smoother']['ros__parameters'].update(max_velocity=[0.5,0.0,1.0],min_velocity=[-0.5,0.0,-1.0])
    args.output.write_text(yaml.safe_dump(params,sort_keys=False))
    print(args.output)


if __name__ == '__main__':
    main()
