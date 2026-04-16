#!/usr/bin/env python3

from functools import partial

import rospy
import smach

from second_coursework.msg import TidyUpFeedback

LABEL_NORMALISATION = {
    "cell phone": "cell phone",
    "cell_phone": "cell phone",
    "cellphone": "cell phone",
    "sports_ball": "sports ball",
    "sports ball": "sports ball",
    "tv": "tv monitor",
    "tvmonitor": "tv monitor",
    "tv monitor": "tv monitor",
    "diningtable": "dining table",
    "dining table": "dining table",
}

ROOM_POSITIONS = {
    "kitchen": (2.0, 9.3),
    "garage": (6.0, 7.9),
    "bedroom-1": (10.9, 7.8),
    "bedroom-2": (1.6, 1.1),
    "living-room": (6.5196, 5.28),
    "bathroom": (10.6, 1.2),
}

ROOM_SEARCH_WAYPOINTS = {
    "kitchen": [(2.0, 9.3), (2.6, 8.6), (1.3, 8.2)],
    "garage": [(6.0, 7.9), (6.8, 8.8), (5.2, 8.9)],
    "bedroom-1": [(10.9, 7.8), (10.0, 8.8), (11.8, 8.7)],
    "bedroom-2": [(1.6, 1.1), (2.1, 2.0), (1.0, 2.1)],
    "living-room": [(6.5196, 5.28), (6.4, 4.0), (5.4, 5.2)],
    "bathroom": [(10.6, 1.2), (10.0, 2.0), (11.2, 1.9)],
}

OBJECT_HOME_ROOMS = {
    "microwave": ("kitchen",),
    "refrigerator": ("kitchen",),
    "bottle": ("kitchen", "bedroom-1", "bedroom-2"),
    "sink": ("kitchen", "bathroom"),
    "fork": ("kitchen",),
    "banana": ("kitchen",),
    "sandwich": ("kitchen",),
    "chair": ("kitchen", "bedroom-1", "bedroom-2", "living-room"),
    "bicycle": ("garage",),
    "car": ("garage",),
    "sports ball": ("garage", "bedroom-1", "bedroom-2"),
    "skateboard": ("garage", "bedroom-1", "bedroom-2"),
    "motorbike": ("garage",),
    "laptop": ("bedroom-1", "bedroom-2"),
    "suitcase": ("bedroom-1",),
    "tv monitor": ("bedroom-1", "bedroom-2", "living-room"),
    "bed": ("bedroom-1", "bedroom-2"),
    "handbag": ("bedroom-2",),
    "remote": ("living-room",),
    "book": ("living-room",),
    "clock": ("living-room",),
    "toothbrush": ("bathroom",),
    "toilet": ("bathroom",),
}

PREFERRED_DESTINATIONS = {
    "bottle": "bedroom-1",
    "chair": "living-room",
    "laptop": "bedroom-1",
    "remote": "living-room",
    "sink": "bathroom",
    "sports ball": "garage",
    "skateboard": "garage",
    "tv monitor": "living-room",
}


def normalise_label(label):
    label = label.strip().lower().replace("_", " ")
    return LABEL_NORMALISATION.get(label, label)


def speakable_name(name):
    return name.replace("-", " ")


def choose_destination_room(name):
    rooms = OBJECT_HOME_ROOMS.get(name, ())
    return PREFERRED_DESTINATIONS.get(name, rooms[0]) if rooms else ""


def pick_object(server, ud):
    seen = set()
    room = ud.room
    done = set(ud.tidied_objects)
    ud.current_object = ""
    ud.destination_room = ""
    waypoints = ROOM_SEARCH_WAYPOINTS[room]
    count = min(len(waypoints), max(1, server.search_waypoints_per_cycle))
    start = server.search_waypoint_index % len(waypoints) if waypoints else 0
    cycle = [waypoints[(start + i) % len(waypoints)] for i in range(count)]
    stamp = server.detection_stamp

    def maybe_take(labels):
        for item in labels:
            if item in seen:
                continue
            seen.add(item)
            if item in ("", "apple", "person") or item in done or room in OBJECT_HOME_ROOMS.get(item, ()) or item not in OBJECT_HOME_ROOMS:
                continue
            dest = choose_destination_room(item)
            if not dest:
                continue
            ud.current_object = item
            ud.destination_room = dest
            return True
        return False

    for _ in range(server.search_passes):
        labels, stamp = server.wait_for_detections(stamp)
        if maybe_take(labels):
            return "misplaced_found"
        for x_pos, y_pos in cycle:
            if server.server.is_preempt_requested():
                return "preempted"
            if not server.go_to_pose(x_pos, y_pos):
                if server.server.is_preempt_requested():
                    return "preempted"
                continue
            if waypoints:
                server.search_waypoint_index = (server.search_waypoint_index + 1) % len(waypoints)
            labels, stamp = server.wait_for_detections(stamp)
            if maybe_take(labels):
                return "misplaced_found"
    return "search_complete"


def announce(server, ud):
    server.say("I have arrived at the " + speakable_name(ud.room))
    return "spoken"


def navigate(server, ud, ok):
    if server.go_to_room(ud.room):
        return ok
    return "preempted" if server.server.is_preempt_requested() else "failed"


def publish_feedback(server, ud):
    server.server.publish_feedback(TidyUpFeedback(object=ud.current_object, room=ud.destination_room))
    return "published"


def deliver(server, ud):
    server.carrying = (ud.current_object, ud.destination_room)
    if server.go_to_room(ud.destination_room):
        ud.tidied_objects.append(ud.current_object)
        ud.tidied_rooms.append(ud.destination_room)
        server.carrying = ("", "")
        return "delivered"
    server.carrying = ("", "")
    return "preempted" if server.server.is_preempt_requested() else "failed"


def progress(ud):
    return "done" if len(ud.tidied_objects) >= 2 else "continue_search"


def add(name, fn, outcomes, transitions, ins=(), outs=()):
    smach.StateMachine.add(name, smach.CBState(fn, outcomes=outcomes, input_keys=list(ins), output_keys=list(outs)), transitions=transitions)


def build_tidy_state_machine(server, room):
    sm = smach.StateMachine(outcomes=["succeeded", "aborted", "preempted"])
    sm.userdata.room = room
    sm.userdata.current_object = ""
    sm.userdata.destination_room = ""
    sm.userdata.tidied_objects = []
    sm.userdata.tidied_rooms = []
    with sm:
        add("NAVIGATE_TO_ROOM", partial(navigate, server, ok="reached"), ["reached", "failed", "preempted"], {"reached": "ANNOUNCE_ARRIVAL", "failed": "aborted", "preempted": "preempted"}, ["room"])
        add("ANNOUNCE_ARRIVAL", partial(announce, server), ["spoken"], {"spoken": "SEARCH_FOR_OBJECTS"}, ["room"])
        add("SEARCH_FOR_OBJECTS", partial(pick_object, server), ["misplaced_found", "search_complete", "preempted"], {"misplaced_found": "PUBLISH_FEEDBACK", "search_complete": "CHECK_PROGRESS", "preempted": "preempted"}, ["room", "tidied_objects"], ["current_object", "destination_room"])
        add("PUBLISH_FEEDBACK", partial(publish_feedback, server), ["published"], {"published": "DELIVER_OBJECT"}, ["current_object", "destination_room"])
        add("DELIVER_OBJECT", partial(deliver, server), ["delivered", "failed", "preempted"], {"delivered": "RETURN_TO_TIDY_ROOM", "failed": "aborted", "preempted": "preempted"}, ["current_object", "destination_room", "tidied_objects", "tidied_rooms"], ["tidied_objects", "tidied_rooms"])
        add("RETURN_TO_TIDY_ROOM", partial(navigate, server, ok="returned"), ["returned", "failed", "preempted"], {"returned": "CHECK_PROGRESS", "failed": "aborted", "preempted": "preempted"}, ["room"])
        add("CHECK_PROGRESS", progress, ["continue_search", "done"], {"continue_search": "SEARCH_FOR_OBJECTS", "done": "succeeded"}, ["tidied_objects"])
    return sm
