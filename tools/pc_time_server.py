#!/usr/bin/python3
"""pc_time_server.py : this PC's time for the robot, on a network with no internet.

On a router with no internet the Pi cannot set its clock (2026-11-13: 149 s behind
on the ipTIME router; chrony was on neither machine), and the robot's messages then
look seconds old. Each TCP connection to port 5123 gets this PC's time (seconds
since 1970) on one line and is closed. tools/pi_set_clock.sh starts this and sets
the Pi's clock from it.
"""
import socket
import sys
import time

PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 5123


def main():
    server = socket.socket()
    server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    server.bind(('0.0.0.0', PORT))
    server.listen(8)
    while True:
        connection, _ = server.accept()
        try:
            connection.sendall(('%.3f\n' % time.time()).encode())
        except OSError:
            pass
        finally:
            connection.close()


if __name__ == '__main__':
    main()
