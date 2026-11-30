#!/usr/bin/env python3
"""Allowlisted RM TCP getters only; no driver, setters, enable or motion."""
import argparse
import json
import socket
import time

ALLOWED = ('get_current_arm_state', 'get_realtime_push', 'get_arm_software_info',
           'get_current_tool_frame', 'get_current_work_frame')

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--arm-ip', required=True)
    p.add_argument('--command', choices=ALLOWED, default='get_current_arm_state')
    a = p.parse_args()
    with socket.create_connection((a.arm_ip,8080), timeout=3) as conn:
        conn.settimeout(3)
        start = time.monotonic()
        conn.sendall((json.dumps({'command':a.command})+'\r\n').encode())
        data=b''
        while b'\n' not in data and len(data)<65536:
            chunk=conn.recv(4096)
            if not chunk:break
            data+=chunk
        print(json.dumps({'command':a.command, 'elapsed_ms':(time.monotonic()-start)*1000,
                          'response':json.loads(data)},ensure_ascii=False,indent=2))

if __name__=='__main__':main()
