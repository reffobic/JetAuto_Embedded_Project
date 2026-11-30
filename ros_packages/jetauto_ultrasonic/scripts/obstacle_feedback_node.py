#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
obstacle_feedback_node -- physical feedback for the low-obstacle guard (task #2).

  low obstacle appears        -> one short chirp, status LED blinks, OLED "LOW OBSTACLE"
  robot is pushed into it     -> double beep (the safety gate had to cancel a forward command)
  obstacle gone               -> OLED "PATH CLEAR"

Beep patterns are chosen to be different from task #1's human alert (use a long beep there).

The Hiwonder message types for /ros_robot_controller/set_buzzer, set_led and set_oled are
discovered from the ROS master at runtime (whatever the robot's own driver subscribes with),
and fields are filled by name (freq, on_time, off_time, repeat, id, index, text). So nothing here
is compiled against Hiwonder packages; on startup the node logs the type and fields it found.
Python 2.7 (Melodic) and 3 compatible.
"""
from __future__ import print_function

import importlib

import rospy
import rostopic
from std_msgs.msg import Bool


def _resolve_type(topic, fallback):
    """Return the message class used on `topic` (from the master), or `fallback` ('pkg/Msg')."""
    try:
        cls, _, _ = rostopic.get_topic_class(topic, blocking=False)
        if cls is not None:
            return cls
    except Exception:
        pass
    if fallback:
        try:
            pkg, name = fallback.split("/")
            return getattr(importlib.import_module(pkg + ".msg"), name)
        except Exception:
            pass
    return None


def _fill(msg, **fields):
    """Set only the fields this message type actually has."""
    slots = getattr(msg, "__slots__", [])
    for k, v in fields.items():
        if k in slots:
            setattr(msg, k, v)
    return msg


class Output(object):
    def __init__(self, name, topic, fallback):
        self.name, self.topic, self.fallback = name, topic, fallback
        self.cls = None
        self.pub = None
        self._next_try = 0.0

    def ready(self):
        if self.pub is not None:
            return True
        now = rospy.get_time()
        if now < self._next_try:
            return False
        self._next_try = now + 5.0
        self.cls = _resolve_type(self.topic, self.fallback)
        if self.cls is None:
            rospy.logwarn_throttle(30, "feedback: %s type unknown (is the Hiwonder controller running?)" % self.topic)
            return False
        self.pub = rospy.Publisher(self.topic, self.cls, queue_size=2)
        rospy.loginfo("feedback: %s -> %s fields=%s" % (self.topic, self.cls._type, list(self.cls.__slots__)))
        return True

    def send(self, **fields):
        if not self.ready():
            return
        try:
            self.pub.publish(_fill(self.cls(), **fields))
        except Exception as e:
            rospy.logwarn_throttle(10, "feedback: publish on %s failed: %s" % (self.topic, e))


class ObstacleFeedback(object):
    def __init__(self):
        p = rospy.get_param
        self.enable_buzzer = p("~enable_buzzer", True)
        self.enable_led = p("~enable_led", True)
        self.enable_oled = p("~enable_oled", True)
        self.freq = int(p("~buzzer_freq", 2400))
        self.min_beep_interval = float(p("~min_beep_interval", 1.2))
        self.oled_index = int(p("~oled_line", 2))
        self.led_id = int(p("~led_id", 1))

        self.buzzer = Output("buzzer", p("~buzzer_topic", "/ros_robot_controller/set_buzzer"),
                             p("~buzzer_type", "ros_robot_controller/BuzzerState"))
        self.led = Output("led", p("~led_topic", "/ros_robot_controller/set_led"),
                          p("~led_type", "ros_robot_controller/LedState"))
        self.oled = Output("oled", p("~oled_topic", "/ros_robot_controller/set_oled"),
                           p("~oled_type", "ros_robot_controller/OLEDState"))

        self.blocked = False
        self.intervened = False
        self.last_beep = 0.0
        rospy.Subscriber("/ultrasonic/low_obstacle", Bool, self.on_block, queue_size=1)
        rospy.Subscriber("/safety_gate/intervened", Bool, self.on_intervened, queue_size=1)
        # Resolve the Hiwonder types early so the startup log shows what was found.
        rospy.Timer(rospy.Duration(2.0), self._discover)

    def _discover(self, _event):
        for o in (self.buzzer, self.led, self.oled):
            o.ready()

    def beep(self, reason, on_time, off_time, repeat):
        now = rospy.get_time()
        if not self.enable_buzzer or now - self.last_beep < self.min_beep_interval:
            return
        self.last_beep = now
        rospy.loginfo("feedback: %s" % reason)
        self.buzzer.send(freq=self.freq, on_time=on_time, off_time=off_time, repeat=repeat)

    def on_block(self, msg):
        b = bool(msg.data)
        if b == self.blocked:
            return
        self.blocked = b
        if b:
            self.beep("low obstacle -> chirp", 0.05, 0.05, 1)
            if self.enable_led:
                self.led.send(id=self.led_id, on_time=0.1, off_time=0.1, repeat=5)
            if self.enable_oled:
                self.oled.send(index=self.oled_index, text="LOW OBSTACLE")
        else:
            if self.enable_oled:
                self.oled.send(index=self.oled_index, text="PATH CLEAR")

    def on_intervened(self, msg):
        i = bool(msg.data)
        if i and not self.intervened:
            self.beep("forward command blocked -> double beep", 0.08, 0.08, 2)
        self.intervened = i


if __name__ == "__main__":
    rospy.init_node("obstacle_feedback")
    ObstacleFeedback()
    rospy.spin()
