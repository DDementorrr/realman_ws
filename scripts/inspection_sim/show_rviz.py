#!/usr/bin/env python3
"""Attach task RViz to an existing isolated simulator, with actual MoveIt params."""
import os
from pathlib import Path
import subprocess
import tempfile
import rclpy
from rcl_interfaces.srv import GetParameters, ListParameters
from rclpy.parameter import parameter_value_to_python
import yaml


def main():
    if os.environ.get('REALMAN_ENV_PROFILE')!='simulation' or os.environ.get('ROS_DOMAIN_ID')!='86':
        raise RuntimeError('Requires simulation profile and domain 86')
    rclpy.init();node=rclpy.create_node('inspection_rviz_parameters')
    values={}
    try:
        cli=node.create_client(ListParameters,'/move_group/list_parameters')
        if not cli.wait_for_service(timeout_sec=30): raise RuntimeError('Start simulator first')
        f=cli.call_async(ListParameters.Request());rclpy.spin_until_future_complete(node,f,timeout_sec=10)
        names=[n for n in f.result().result.names if n.startswith(('robot_description','ompl','planning_pipelines'))]
        cli=node.create_client(GetParameters,'/move_group/get_parameters')
        f=cli.call_async(GetParameters.Request(names=names));rclpy.spin_until_future_complete(node,f,timeout_sec=10)
        values={n:parameter_value_to_python(v) for n,v in zip(names,f.result().values) if v.type}
        if not values.get('robot_description') or not values.get('robot_description_semantic'):
            raise RuntimeError('Actual MoveIt robot model unavailable')
        values.update(use_sim_time=True,interface_profile='deployed')
    finally:
        node.destroy_node();rclpy.shutdown()
    root=Path(__file__).resolve().parents[2]
    with tempfile.TemporaryDirectory(prefix='inspection-rviz-') as temp:
        config=Path(temp)/'parameters.yaml'
        config.write_text(yaml.safe_dump({'/**':{'ros__parameters':values}}))
        subprocess.run(['rviz2','-d',str(root/'config/visualization/inspection_sim.rviz'),
                        '--ros-args','--params-file',str(config)],check=True)


if __name__=='__main__':main()
