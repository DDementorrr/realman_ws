#!/usr/bin/env python3
"""Run the fixed passive Windows probe as inline PowerShell; no policy changes."""
import argparse
import ipaddress
from pathlib import Path
import subprocess

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--arm-ip',default='192.168.124.18')
p.add_argument('--seconds',type=int,default=10)
a=p.parse_args()
ipaddress.IPv4Address(a.arm_ip)
if not 1<=a.seconds<=300:p.error('seconds must be 1..300')
script=Path(__file__).with_suffix('.ps1').read_text()
script=script.replace("[string]$ArmIp='192.168.124.18'",f"[string]$ArmIp='{a.arm_ip}'")
script=script.replace('[double]$Seconds=10',f'[double]$Seconds={a.seconds}')
result=subprocess.run(['/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe',
    '-NoProfile','-Command',script],timeout=a.seconds+15)
raise SystemExit(result.returncode)
