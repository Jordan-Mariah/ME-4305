"""Skeletal taskcourse"""
import time
from math import isfinite
from time import ticks_diff, ticks_add
from maneuver_request import ManeuverRequest
from tshare import Share

class TaskCourse:
    IDLE = 0
    PRE_LANE = 1
    LANE_CHANGE = 2
    GARAGE_APPROACH = 3
    GARAGE_ENTRY = 4
    GARAGE_TRAVERSE = 5
    GARAGE_EXIT = 6
    CUP_MOVE = 7
    LOOP_FIRST_HALF = 8
    LOOP_SECOND_HALF = 9
    SLALOM_APPROACH = 10
    SLALOM = 11
    REVERSE_PARK = 12
    VICTORY = 13
    FINISHED = 14
    FAULT = 15

    ENTRY_CM = 12.5
    ENTRY_TIMEOUT_MS = 10000
    APPROACH_SPEED = 3.0
    ENTRY_SPEED = 2.0

    TURN_SPEED = 2.0
    WALL_SPEED = 1.0
    REVERSE_SPEED = 2.0
    REVERSE_CM = 10.0
    EXIT_SPEED = 2.0
    WEST = 0.0
    NORTH = 90.0
    EAST = 180.0
    SOUTH = 270.0
    CUP_SPEED = 2.0
    CUP_CM = 40.0
    CUP_ADVANCE_CM = 12.5

    STATE_NAMES = (
        "IDLE", "PRE_LANE", "LANE_CHANGE", "GARAGE_APPROACH",
        "GARAGE_ENTRY", "GARAGE_TRAVERSE", "GARAGE_EXIT", "CUP_MOVE",
        "LOOP_FIRST_HALF", "LOOP_SECOND_HALF", "SLALOM_APPROACH",
        "SLALOM", "REVERSE_PARK", "VICTORY", "FINISHED", "FAULT",
    )
    TEST = 69

    def __init__(self, start_event: Share, selected_track, bump_status, sensor_data,
                 left_position_cm, right_position_cm,
                 maneuver_request, maneuver_status, course_status, stop_latch, sensor_flag, imu_flag, estop_latch, garage_bump_mode, wall_contact_event, wall_approach_active):
        self.start_event = start_event
        self.selected_track = selected_track
        self.bump_status = bump_status
        self.sensor_data = sensor_data
        self.left_position_cm = left_position_cm
        self.right_position_cm = right_position_cm
        self.maneuver_request: ManeuverRequest = maneuver_request.value
        self.maneuver_status = maneuver_status
        self.course_status = course_status
        self.garage_bump_mode = garage_bump_mode
        self.wall_contact_event = wall_contact_event
        self.wall_approach_active = wall_approach_active
        self.step_start_us = 0
        self.estop_latch = estop_latch
        self.stop_latch = stop_latch
        self.sensor_flag = sensor_flag
        self.imu_flag = imu_flag
        self.state = self.IDLE
        self.substate = 0
        self.request_id = 0
        self.start_position_right = 0.0
        self.start_position_left = 0.0
        self.start_heading = None
        self.garage_line_acquired = False
        self.start_time = 0
        self.first_run: bool = True
        # TODO: entry time, encoder origins, heading origin, accumulated yaw.

    def enter_state(self, state):
        """get starting position starting heading, and start time, set the state and reset substate"""
        self.garage_bump_mode.set(state == self.GARAGE_TRAVERSE)
        self.wall_approach_active.set(False)
        self.start_position_right = self.right_position_cm.value #position at the start of the state
        self.start_position_left = self.left_position_cm.value #starting positions so that we can get displacement

        if self.sensor_data.value["imu"] != None and self.sensor_data.value["imu"] != None:
            self.start_heading = self.sensor_data.value["imu"][0]

        else:
            self.start_heading = None

        self.start_time = time.ticks_us()

        self.first_run = True
        self.state = state
        self.substate = 0

    #request only for begining a new maneuver like entering a new state or substate
    def request_maneuver(self, mode, distance=-1.0, angle=0.0, speed=0.0, omega=0.0):
        self.maneuver_request["mode"] = mode
        self.maneuver_request["distance"] = distance
        self.maneuver_request["angle"] = angle
        self.maneuver_request["speed"] = speed
        self.maneuver_request["omega"] = omega
        self.request_id = self.maneuver_request["request_id"] + 1
        self.maneuver_request["request_id"] = self.request_id

    def maneuver_complete(self):
        status = self.maneuver_status.value
        return status.get("ID") == self.request_id and status.get("status") == "complete"

    def displacement_cm(self):
        return (self.left_position_cm.value + self.right_position_cm.value
                - self.start_position_left - self.start_position_right) / 2

    #tracking the start of each substate in time and positon
    def begin_step(self, substate):
        self.substate = substate
        self.step_start_us = time.ticks_us()
        self.start_position_left = self.left_position_cm.value
        self.start_position_right = self.right_position_cm.value

    #helper to track encoder displacement
    def imu_ready(self):
        imu = self.sensor_data.value.get("imu")
        return (imu is not None and isfinite(imu[0])
                and 0 <= ticks_diff(time.ticks_ms(), imu[2]) <= 250)

    def fresh_line_data(self):
        stamp = self.sensor_data.value.get("sensor_time_us")
        return (stamp is not None
                and 0 <= ticks_diff(time.ticks_us(), stamp) <= 250_000)

    def run(self):
        while True:
            self.course_status.set("TEST" if self.state == self.TEST else self.STATE_NAMES[self.state])
            if self.estop_latch.value:
                self.garage_bump_mode.set(False)
                self.wall_approach_active.set(False)
                self.sensor_flag.set(False)
                self.imu_flag.set(False)
                self.start_event.set(False)
                self.state = self.IDLE
                self.substate = 0
                self.first_run = True
                yield self.state
                continue
            if self.stop_latch.value:
                self.garage_bump_mode.set(False)
                self.wall_approach_active.set(False)
                self.sensor_flag.set(False)
                self.imu_flag.set(False)
                self.stop_latch.set(False)
                self.start_event.set(False)
                self.request_maneuver("stop")
                self.enter_state(self.IDLE)
                yield self.state
                continue

            if self.state != self.IDLE:
                self.start_event.set(False)

            if self.state in (self.PRE_LANE, self.LANE_CHANGE, self.GARAGE_APPROACH, self.GARAGE_ENTRY, self.GARAGE_TRAVERSE, self.GARAGE_EXIT, self.CUP_MOVE):
                status = self.maneuver_status.value
                if not self.first_run and status.get("ID") == self.request_id and status.get("status") == "failed":
                    self.enter_state(self.FAULT)

            if self.state == self.IDLE:
                if self.start_event.value == True:
                    if self.selected_track.value == "course":
                        self.enter_state(self.PRE_LANE)
                        self.start_event.value = False
                    elif self.selected_track.value == "test":
                        self.enter_state(self.TEST)
                        self.start_event.value = False

            # ----Begin testing loop----
            elif self.state == self.TEST:
                # Run only at the start of this state
                if self.first_run:
                    print("bingus is here")
                    self.imu_flag.set(True)
                    self.request_maneuver("blind drive", speed=4.0)

                    # Always set first run to false after this section
                    self.first_run = False

                # Core state logic

                # State exit condition
                if False:
                    print("bingus out!")
                    self.enter_state(self.IDLE)

                
            elif self.state == self.PRE_LANE:
                # go into line follow mode, may need to tune speeds
                if self.first_run: #set by enter state
                    self.sensor_flag.set(True)
                    self.imu_flag.set(True)
                    self.request_maneuver("line follow", distance=40.0, speed=3.0)
                    self.first_run = False
                if self.displacement_cm() >= 40.0:
                    self.enter_state(self.LANE_CHANGE)

            elif self.state == self.LANE_CHANGE:
                if self.first_run:
                    self.imu_flag.set(True)
                    self.request_maneuver("lane change", speed=3.0)
                    self.first_run = False
                elif self.maneuver_complete():
                    self.enter_state(self.GARAGE_APPROACH)

            elif self.state == self.GARAGE_APPROACH:
                if self.first_run:
                    self.garage_line_acquired = False #all white memory (clear)
                    self.sensor_flag.set(True) #enable sensor and imu updates
                    self.imu_flag.set(True)
                    self.request_maneuver("line follow", speed=self.APPROACH_SPEED)
                    self.first_run = False #clear first run so not repeated each pass
                sensor_time = self.sensor_data.value.get("sensor_time_us")
                #check if sensor timestamp exists, reading taken at or after garage entry, and is les than .25s
                fresh = (sensor_time is not None
                         and ticks_diff(sensor_time, self.start_time) >= 0
                         and 0 <= ticks_diff(time.ticks_us(), sensor_time) <= 250_000)
                if fresh: #if valid line reading
                    if self.sensor_data.value.get("line_detected", False):
                        self.garage_line_acquired = True #detected set true for state
                    #get line follow after lane change before entering garage
                    if self.garage_line_acquired and self.sensor_data.value.get("white_background", False):
                        self.enter_state(self.GARAGE_ENTRY)

            elif self.state == self.GARAGE_ENTRY:
                if ticks_diff(time.ticks_us(), self.start_time) >= self.ENTRY_TIMEOUT_MS * 1000:
                    self.enter_state(self.FAULT)
                    self.request_maneuver("stop")
                    self.first_run = False
                elif self.first_run:
                    self.imu_flag.set(True)
                    #ENTRY_CM = 12.5 cm ( may need to tune)
                    self.request_maneuver("blind drive", distance=self.ENTRY_CM,
                                          speed=self.ENTRY_SPEED)
                    self.first_run = False
                elif self.substate == 0:
                    #drive forward 12.5 cm
                    if self.displacement_cm() >= self.ENTRY_CM:
                        self.request_maneuver("stop")
                        self.substate = 1
                elif self.substate == 1 and self.maneuver_complete():
                    self.enter_state(self.GARAGE_TRAVERSE)

            elif self.state == self.GARAGE_TRAVERSE: #estop dissactivated in the garrage
                if self.first_run:
                    if not self.imu_ready(): #stop if no IMU data
                        self.enter_state(self.FAULT)

                    else:
                        self.imu_flag.set(True) #keep imu enabled
                        self.sensor_flag.set(False) #dissable line sensor

                        self.request_maneuver(
                            "angle point",
                            angle=self.EAST,#TURN RIGHT
                            speed=self.TURN_SPEED,
                        )
                        self.begin_step(1)
                        self.first_run = False

                #blind drive start substate
                elif self.substate == 1 and self.maneuver_complete():
                    # #set flags for wall contact and estop wont work here
                    self.wall_contact_event.set(False) #clear prev. wall contact events
                    self.wall_approach_active.set(True)

                    self.request_maneuver(
                        "blind drive",
                        speed=self.WALL_SPEED,
                    )
                    self.begin_step(2) #position at start of blind drive

                #bump substate
                elif self.substate == 2:
                    if self.wall_contact_event.value:
                        self.request_maneuver("stop")
                        self.begin_step(3)

                #reverse substate
                elif self.substate == 3 and self.maneuver_complete():
                    #this lets us still move after bump 
                    self.wall_approach_active.set(False)

                    self.request_maneuver(
                        "blind drive reverse",
                        speed=self.REVERSE_SPEED,
                    )
                    self.begin_step(4)

                #check if backed up required amount
                elif self.substate == 4:
                    if -self.displacement_cm() >= self.REVERSE_CM:
                        self.request_maneuver("stop")#one true stop
                        self.begin_step(5)

                #after stoping turn right (absolute heading)
                elif self.substate == 5 and self.maneuver_complete():
                    self.request_maneuver(
                        "angle point",
                        angle=self.NORTH,
                        speed=self.TURN_SPEED,
                    )
                    self.begin_step(6)

                elif self.substate == 6 and self.maneuver_complete():
                    self.enter_state(self.GARAGE_EXIT)

            elif self.state == self.GARAGE_EXIT:
                if self.first_run:
                    self.sensor_flag.set(True)
                    self.imu_flag.set(True)
                    self.request_maneuver("blind drive", speed=self.EXIT_SPEED)
                    self.first_run = False

                elif (
                    self.fresh_line_data()
                    and ticks_diff(self.sensor_data.value["sensor_time_us"], self.start_time) >= 0
                ):
                    if self.sensor_data.value.get("all_black", False):
                        self.enter_state(self.CUP_MOVE)
                        self.request_maneuver("angle point", angle=self.WEST, speed=self.TURN_SPEED)
                        self.begin_step(1)
                        self.first_run = False
                    elif self.substate == 0 and self.sensor_data.value.get("line_detected", False):
                        #line following until all black
                        self.request_maneuver("line follow", speed=self.EXIT_SPEED)
                        self.substate = 1

            elif self.state == self.CUP_MOVE:
                if self.first_run:
                    self.imu_flag.set(True)
                    #90 degree turn to left with absolute heading
                    self.request_maneuver("angle point", angle=self.WEST, speed=self.TURN_SPEED)
                    self.begin_step(1)
                    self.first_run = False

                elif self.substate == 1 and self.maneuver_complete():
                    self.request_maneuver("blind drive", speed=self.CUP_SPEED)
                    self.begin_step(2)

                elif self.substate == 2:
                    if self.displacement_cm() >= self.CUP_CM:# go 40 cm-may need to tune (and make sure no drift)
                        self.request_maneuver("stop")
                        self.begin_step(3)

                elif self.substate == 3 and self.maneuver_complete(): #same kind of tuning here for const. and drift
                    self.request_maneuver("blind drive reverse", speed=self.CUP_SPEED)
                    self.begin_step(4)

                elif self.substate == 4:
                    if -self.displacement_cm() >= self.CUP_CM:
                        self.request_maneuver("stop")
                        self.begin_step(5)

                elif self.substate == 5 and self.maneuver_complete():
                    #right turn base on absolute heading
                    self.request_maneuver("angle point", angle=self.NORTH, speed=self.TURN_SPEED)
                    self.begin_step(6)

                elif self.substate == 6 and self.maneuver_complete(): #blind drive to final right turn
                    self.request_maneuver("blind drive", speed=self.CUP_SPEED)
                    self.begin_step(7)

                elif self.substate == 7: #stop so we can do a turn on a spot
                    if self.displacement_cm() >= self.CUP_ADVANCE_CM:
                        self.request_maneuver("stop")
                        self.begin_step(8)

                elif self.substate == 8 and self.maneuver_complete():
                    self.request_maneuver("angle point", angle=self.EAST, speed=self.TURN_SPEED)
                    self.begin_step(9)

                elif self.substate == 9 and self.maneuver_complete():
                    # facing 90deg to finish (east)
                    self.enter_state(self.FINISHED)
            elif self.state == self.LOOP_FIRST_HALF:
                pass  # TODO: complete the first half of the loop.
            elif self.state == self.LOOP_SECOND_HALF:
                pass  # TODO: complete the second half of the loop.
            elif self.state == self.SLALOM_APPROACH:
                pass  # TODO: approach the slalom.
            elif self.state == self.SLALOM:
                pass  # TODO: complete the slalom.
            elif self.state == self.REVERSE_PARK:
                pass  # TODO: reverse into the parking space.
            elif self.state == self.VICTORY:
                pass  # TODO: perform the victory maneuver.
            elif self.state == self.FINISHED:
                pass  # TODO: hold position after completing the course.
            elif self.state == self.FAULT:
                if self.first_run:
                    self.request_maneuver("stop")
                    self.first_run = False
                    print("fault stopped the motors")
            # TODO: publish course state/substate without excessive printing.


            yield self.state
