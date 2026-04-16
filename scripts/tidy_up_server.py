#!/usr/bin/env python3

import os
import sys

import actionlib
import rospy
import smach
import tf
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import Quaternion
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from std_msgs.msg import String

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from second_coursework.msg import TidyUpAction, TidyUpResult
from states import ROOM_POSITIONS, ROOM_SEARCH_WAYPOINTS, build_tidy_state_machine, normalise_label, speakable_name


class TidyUpServer:
    def __init__(self):
        self.detection_stamp = rospy.Time(0)
        self.detections = []
        self.current_room = ""
        self.person_visible = False
        self.search_waypoint_index = 0
        self.carrying = ("", "")
        self.search_passes = rospy.get_param("~search_passes_per_cycle", 1)
        self.search_detection_wait = float(rospy.get_param("~search_detection_wait", 1.0))
        self.search_waypoints_per_cycle = int(rospy.get_param("~search_waypoints_per_cycle", 3))
        self.nav_timeout = float(rospy.get_param("~nav_timeout", 180.0))
        self.nav_retries = int(rospy.get_param("~nav_retries", 1))
        self.near_goal_tolerance = float(rospy.get_param("~near_goal_tolerance", 0.45))
        self.move_base = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        self.tf_listener = tf.TransformListener()
        self.speech_pub = rospy.Publisher(rospy.get_param("~speech_topic", "/tts/phrase"), String, queue_size=1, tcp_nodelay=True)
        rospy.Subscriber(rospy.get_param("~detections_topic", "/part4/detections"), String, self.detections_cb, queue_size=1)
        self.move_base.wait_for_server()
        self.server = actionlib.SimpleActionServer("/tidy_room", TidyUpAction, execute_cb=self.execute_cb, auto_start=False)
        self.server.start()

    def detections_cb(self, msg):
        labels = [normalise_label(x) for x in (msg.data or "").split(",") if x.strip()]
        self.detections = labels
        self.detection_stamp = rospy.Time.now()
        person_visible = "person" in labels
        if person_visible and not self.person_visible:
            self.maybe_speak()
        self.person_visible = person_visible

    def wait_for_detections(self, after):
        end = rospy.Time.now() + rospy.Duration(self.search_detection_wait)
        while rospy.Time.now() < end and not rospy.is_shutdown():
            if self.detection_stamp > after:
                return list(self.detections), self.detection_stamp
            rospy.sleep(0.2)
        return (list(self.detections), self.detection_stamp) if self.detection_stamp > after else ([], after)

    def maybe_speak(self):
        if not self.current_room:
            return
        obj, room = self.carrying
        self.say(
            "I am taking the {} to {}".format(speakable_name(obj), speakable_name(room))
            if obj and room
            else "I am tidying the {}".format(speakable_name(self.current_room))
        )

    def execute_cb(self, goal):
        room = goal.room.strip()
        if room not in ROOM_POSITIONS:
            self.server.set_aborted(TidyUpResult(), "Unknown room: " + room)
            return
        self.current_room = room
        self.person_visible = False
        self.carrying = ("", "")
        self.search_waypoint_index = 0
        sm = build_tidy_state_machine(self, room)
        try:
            out = sm.execute()
        except rospy.ROSInterruptException:
            self.server.set_preempted(TidyUpResult(), "ROS shutdown request" if rospy.is_shutdown() else "Interrupted")
            return
        result = TidyUpResult(objects=list(sm.userdata.tidied_objects), rooms=list(sm.userdata.tidied_rooms))
        if out == "succeeded":
            self.server.set_succeeded(result, "Tidied " + room)
        elif out == "preempted":
            self.server.set_preempted(result, "Goal was preempted.")
        else:
            self.server.set_aborted(result, "Tidying failed in " + room)
        self.current_room = ""
        self.person_visible = False
        self.carrying = ("", "")

    def say(self, text):
        self.speech_pub.publish(String(data=" ".join(text.split())))

    def cancel_goal(self):
        self.move_base.cancel_goal()
        self.move_base.stop_tracking_goal()

    def is_near(self, x_pos, y_pos):
        try:
            pos, _ = self.tf_listener.lookupTransform("map", "base_footprint", rospy.Time(0))
        except (tf.Exception, tf.LookupException, tf.ConnectivityException, tf.ExtrapolationException):
            return False
        dx = pos[0] - x_pos
        dy = pos[1] - y_pos
        return dx * dx + dy * dy <= self.near_goal_tolerance * self.near_goal_tolerance

    def go_to_pose(self, x_pos, y_pos):
        if self.is_near(x_pos, y_pos):
            return True
        for _ in range(self.nav_retries + 1):
            goal = MoveBaseGoal()
            goal.target_pose.header.frame_id = "map"
            goal.target_pose.header.stamp = rospy.Time.now()
            goal.target_pose.pose.position.x = x_pos
            goal.target_pose.pose.position.y = y_pos
            goal.target_pose.pose.orientation = Quaternion(0.0, 0.0, 0.0, 1.0)
            self.move_base.send_goal(goal)
            end = rospy.Time.now() + rospy.Duration(self.nav_timeout)
            while not rospy.is_shutdown():
                if self.server.is_preempt_requested():
                    self.cancel_goal()
                    return False
                if self.is_near(x_pos, y_pos):
                    return True
                if self.move_base.wait_for_result(rospy.Duration(0.2)):
                    state = self.move_base.get_state()
                    if state == GoalStatus.SUCCEEDED or self.is_near(x_pos, y_pos):
                        return True
                    break
                if rospy.Time.now() > end:
                    self.cancel_goal()
                    break
        return False

    def go_to_room(self, room):
        for x_pos, y_pos in ROOM_SEARCH_WAYPOINTS.get(room) or (ROOM_POSITIONS[room],):
            if self.go_to_pose(x_pos, y_pos):
                return True
            if self.server.is_preempt_requested():
                return False
        return False


if __name__ == "__main__":
    rospy.init_node("tidy_up_server")
    if hasattr(smach, "logdebug"):
        smach.logdebug = lambda *_a, **_k: None
    TidyUpServer()
    rospy.spin()
