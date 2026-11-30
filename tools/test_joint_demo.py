"""Offline tests of protocol filtering; no sockets, ROS graph or device access."""
import json
import socket
import unittest
from joint_demo import StateTCP


class FakeSocket:
    def __init__(self,replies):self.replies=iter(replies);self.sent=[]
    def settimeout(self,t):self.timeout=t
    def sendall(self,b):self.sent.append(b)
    def recv(self,n):
        reply=next(self.replies)
        if isinstance(reply,Exception):raise reply
        return reply


class TCPTests(unittest.TestCase):
    def reader(self,replies):
        x=StateTCP.__new__(StateTCP);x.sock=FakeSocket(replies);x.buffer=b'';self.records=[]
        x.record=lambda event,**kw:self.records.append((event,kw));return x
    def test_async_message_then_split_state(self):
        data=json.dumps({'state':'current_arm_state','arm_state':{'joint':[1]*6,'err':[0]}}).encode()+b'\n'
        x=self.reader([b'{"state":"trajectory_state","device":0}\n'+data[:20],data[20:]])
        self.assertEqual(x.get()['joint'],[1]*6)
        self.assertEqual(len(x.sock.sent),1)
        self.assertEqual(len(self.records),2)
    def test_eof_fails_closed(self):
        with self.assertRaises(ConnectionError):self.reader([b'']).get()
    def test_timeout_fails_closed(self):
        with self.assertRaises(TimeoutError):self.reader([socket.timeout('bounded')]).get()
    def test_unrelated_reply_flood_is_bounded(self):
        with self.assertRaisesRegex(RuntimeError,'unrelated'):
            self.reader([b'{"state":"other"}\n'*8]).get()


if __name__=='__main__':unittest.main()
