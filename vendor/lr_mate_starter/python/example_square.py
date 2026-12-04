#!/usr/bin/env python3
"""Smallest useful example: a 100 mm square, then a pretend pick. Runs against fake_robot.py.

    python fake_robot.py --speed 5        (in one window)
    python example_square.py              (in another)
"""
from robot_client import Robot, CUP_GRIP, CUP_LET_GO, CUP_OFF

bot = Robot("127.0.0.1:8080")
print("TOUCH running:", bot.touch_running(), "| start:", bot.position())
for x, y in [(-175, 300), (-75, 300), (-75, 400), (-175, 400), (-175, 300)]:
    print("move to", (x, y), "->", bot.move_to(x, y, 100))
print("down and grip ->", bot.move_to(-175, 300, 0, cup=CUP_GRIP))
print("lift          ->", bot.move_to(-175, 300, 120, cup=CUP_GRIP))
print("carry         ->", bot.move_to(-75, 400, 120, cup=CUP_GRIP, angle=45))
print("down, let go  ->", bot.move_to(-75, 400, 2, cup=CUP_LET_GO, angle=45))
print("lift          ->", bot.move_to(-75, 400, 120, cup=CUP_OFF))
print("outside the limits ->", bot.move_to(-175, 900, 100))
print("end:", bot.position())
