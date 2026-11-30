#!/usr/bin/env python3
"""Generate an explicit site parameter file offline. Never starts a ROS node."""
import argparse
import ipaddress
from pathlib import Path
import yaml

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--arm-ip',required=True)
p.add_argument('--udp-ip',required=True,help='Confirmed host address reachable from the arm')
p.add_argument('--output',type=Path,required=True)
a=p.parse_args()
for address in (a.arm_ip,a.udp_ip):
    parsed=ipaddress.IPv4Address(address)
    if parsed.is_unspecified or parsed.is_multicast or parsed.is_loopback:
        p.error('Use confirmed unicast site IPv4 addresses')
if a.output.exists():p.error('Output already exists; use a new file to preserve site records')
root=Path(__file__).resolve().parents[1]
config=yaml.safe_load((root/'src/realman_rm65/rm_driver/config/rm_65_config.yaml').read_text())
params=config['rm_driver']['ros__parameters']
params['arm_ip']=a.arm_ip;params['udp_ip']=a.udp_ip
assert params['arm_type']=='RM_65' and params['arm_dof']==6
assert len(params['arm_joints'])==6
with a.output.open('x') as f:yaml.safe_dump(config,f,allow_unicode=True,sort_keys=False)
print(f'Created offline: {a.output}; no connection or node startup. Verify site addresses before use.')
