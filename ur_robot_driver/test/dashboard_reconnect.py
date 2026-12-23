#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Exercise the real dashboard node against a loopback peer that resets TCP."""
import socket
import struct
import subprocess
import threading
import unittest

import roslib.packages
import rospy
import rostest
from std_srvs.srv import Trigger
from ur_dashboard_msgs.srv import IsInRemoteControl


class DashboardReconnect(unittest.TestCase):
    def test_reset_between_reads(self):
        # Bind first. Never start a client against another dashboard or simulator.
        with socket.socket() as listener:
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind(("127.0.0.1", 29999))
            listener.listen(1)
            listener.settimeout(10)
            reset = threading.Event()
            first_reply = threading.Event()
            received = []

            def serve():
                for attempt in range(2):
                    conn, _ = listener.accept()
                    with conn, conn.makefile("rb") as stream:
                        conn.settimeout(10)
                        conn.sendall(b"Connected: Universal Robots Dashboard Server\n")
                        received.append(stream.readline().strip().lower())
                        conn.sendall(b"URSoftware 5.12.3.1101319 (Jan 11 2023)\n")
                        received.append(stream.readline().strip())
                        conn.sendall(b"true\n")
                        if attempt == 0:
                            # Wait until the first reply has reached the caller.
                            if not first_reply.wait(5):
                                return
                            conn.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, struct.pack("ii", 1, 0))
                    reset.set()

            peer = threading.Thread(target=serve, daemon=True)
            peer.start()
            node = roslib.packages.find_node("ur_robot_driver", "dashboard_client")[0]
            client = subprocess.Popen([node, "__name:=reconnect_test_client", "_robot_ip:=127.0.0.1"])
            try:
                name = "/reconnect_test_client/"
                rospy.wait_for_service(name + "is_in_remote_control", timeout=10)
                remote = rospy.ServiceProxy(name + "is_in_remote_control", IsInRemoteControl)
                self.assertTrue(remote().in_remote_control)
                first_reply.set()
                self.assertTrue(reset.wait(5))
                with self.assertRaises(rospy.ServiceException):
                    remote()
                self.assertTrue(rospy.ServiceProxy(name + "connect", Trigger)().success)
                self.assertTrue(remote().in_remote_control)
                peer.join(5)
                self.assertEqual(received, [b"polyscopeversion", b"is in remote control"] * 2)
            finally:
                client.terminate()
                client.wait(5)


if __name__ == "__main__":
    rospy.init_node("dashboard_reconnect")
    rostest.rosrun("ur_robot_driver", "dashboard_reconnect", DashboardReconnect)
