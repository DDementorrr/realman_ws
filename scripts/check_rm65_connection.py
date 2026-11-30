#!/usr/bin/env python3
"""Explicit, read-only RM65 link probes. No SDK, motion commands or driver startup.

No arguments: local WSL inventory only. tcp-state sends ONLY get_current_arm_state.
listen-udp passively receives existing push packets; it never enables the push.
"""
import argparse
import json
import socket
import subprocess
import time


def main():
    p=argparse.ArgumentParser(description=__doc__)
    sub=p.add_subparsers(dest='mode')
    tcp=sub.add_parser('tcp-state',help='Send one read-only controller state request')
    tcp.add_argument('--arm-ip',required=True)
    tcp.add_argument('--port',type=int,default=8080)
    udp=sub.add_parser('listen-udp',help='Passive UDP reception; does NOT configure controller')
    udp.add_argument('--bind',default='0.0.0.0')
    udp.add_argument('--port',type=int,default=8089)
    udp.add_argument('--seconds',type=float,default=5.)
    udp.add_argument('--arm-ip',required=True,help='Count only packets from this source')
    args=p.parse_args()
    if args.mode is None:
        for command in (['uname','-r'],['ip','-brief','address'],['ip','route']):
            print(subprocess.check_output(command,text=True),end='')
        return
    if args.mode=='tcp-state':
        with socket.create_connection((args.arm_ip,args.port),timeout=3.) as conn:
            conn.settimeout(3.)
            conn.sendall(b'{"command":"get_current_arm_state"}\r\n')
            data=b''
            while b'\n' not in data and len(data)<65536:
                chunk=conn.recv(4096)
                if not chunk:break
                data+=chunk
            print(json.dumps(dict(peer=args.arm_ip,local_socket=conn.getsockname(),
                command='get_current_arm_state',response=data.decode('utf-8',errors='replace')),ensure_ascii=False,indent=2))
    else:
        sock=socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        sock.bind((args.bind,args.port));sock.settimeout(.25)
        started=time.monotonic();ticks=[];bad_json=0;other_sources=0
        while time.monotonic()-started<args.seconds:
            try:data,peer=sock.recvfrom(65535)
            except socket.timeout:continue
            if peer[0]!=args.arm_ip:
                other_sources+=1;continue
            ticks.append(time.monotonic())
            try:json.loads(data)
            except (UnicodeDecodeError,json.JSONDecodeError):bad_json+=1
        sock.close()
        intervals=sorted(b-a for a,b in zip(ticks,ticks[1:]))
        print(json.dumps(dict(received=len(ticks),seconds=time.monotonic()-started,
            measured_rate_hz=(len(ticks)-1)/(ticks[-1]-ticks[0]) if len(ticks)>1 else 0.,
            max_gap_ms=max(intervals)*1000 if intervals else None,
            p95_gap_ms=intervals[min(len(intervals)-1,int(.95*len(intervals)))]*1000 if intervals else None,
            bad_json=bad_json,other_source_packets=other_sources,
            note='Passive reception only; release port before starting rm_driver. Packet count is not controller safety validation.'),indent=2))

if __name__=='__main__':main()
