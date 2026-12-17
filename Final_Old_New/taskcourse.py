"""Skeletal taskcourse"""
import time
from time import ticks_diff, ticks_add
from maneuver_request import ManeuverRequest
from sensor_data import SensorData
from tshare import Share
from typing import Literal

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

    TEST = 69
    TEST2 = 67

    def __init__(self, start_event: Share, selected_track, bump_status, bump_flag, ignore_right_bump, sensor_data,
                 left_position_cm, right_position_cm,
                 maneuver_request, maneuver_status, course_status, stop_latch,
                 linesense_flag: Share, imu_flag: Share, imu_reset: Share):
        self.start_event = start_event
        self.selected_track = selected_track
        self.bump_status = bump_status #true if bumped in garrage
        self.bump_flag = bump_flag
        self.ignore_right_bump = ignore_right_bump
        self.sensor_data: SensorData = sensor_data.value
        self.left_position_cm = left_position_cm
        self.right_position_cm = right_position_cm
        self.maneuver_request: ManeuverRequest = maneuver_request.value
        self.maneuver_status = maneuver_status
        self.course_status = course_status
        self.stop_latch = stop_latch
        self.linesense_flag = linesense_flag
        self.imu_flag = imu_flag
        self.imu_reset = imu_reset
        self.state = self.IDLE
        self.substate = 0
        self.request_id = 0
        self.course_heading = None
        self.first_run: bool = True

        self.selected_track.value = "course"
        # TODO: entry time, encoder origins, heading origin, accumulated yaw.

    def enter_state(self, state):
        """get starting position starting heading, and start time, set the state and reset substate"""
        self.start_position_right = self.right_position_cm.value #position at the start of the state
        self.start_position_left = self.left_position_cm.value #starting positions so that we can get displacement

        imu = self.sensor_data["imu"]
        if imu is not None:
            self.start_heading = imu[0]

        else:
            self.start_heading = None

        self.bump_status.value = False
        self.bump_flag.value = state == self.GARAGE_TRAVERSE
        self.ignore_right_bump.value = state == self.GARAGE_APPROACH

        self.start_time = time.ticks_us()

        self.first_run = True
        self.state = state
        self.substate = 0

    #request only for begining a new maneuver like entering a new state or substate
    def request_maneuver(self, mode:Literal["line follow", "stop", "lane change", "blind drive", "angle point"], distance:float=0, angle:int=0, speed:int=0, omega=0.0):
        """increment ID and publish request."""

        self.request_id += 1

        self.maneuver_request["mode"] = mode
        self.maneuver_request["distance"] = distance
        self.maneuver_request["angle"] = angle
        self.maneuver_request["speed"] = speed
        self.maneuver_request["omega"] = omega
        self.maneuver_request["request_id"] = self.request_id


    def maneuver_complete(self):
        """require matching request ID ompleted status."""
        return(
            self.maneuver_request["request_id"] >= 0
            and self.maneuver_status.value["ID"] == self.maneuver_request["request_id"] 
            and self.maneuver_status.value["status"] == "complete"
        )

    def end_run(self):
        self.state = self.IDLE
        self.ignore_right_bump.value = False
        self.start_event.value = False
        self.bump_flag.value = False
        self.request_maneuver("stop", 0, 0, 0)


    def run(self):
        while True:

            if self.stop_latch.value:
                self.state = self.IDLE
                self.ignore_right_bump.value = False
                self.substate = 0
                self.bump_flag.value = False
                self.bump_status.value = False
                self.start_event.value = False
                yield self.state
                continue

            if self.state != self.IDLE:
                self.start_event.value = False

            if self.state == self.IDLE:
                if self.start_event.value == True:
                    if self.selected_track.value == "course":
                        self.stop_latch.value = False # I DON'T UNDERSTAND STOP LATCH, CHECK THIS IF THINGS ARE BREAKING
                        self.enter_state(self.PRE_LANE)
                        self.start_event.value = False
                    elif self.selected_track.value == "test":
                        self.stop_latch.value = False
                        self.enter_state(self.TEST)
                        self.start_event.value = False

            # ----Begin testing loop----
            elif self.state == self.TEST:
                if self.first_run:
                    self.linesense_flag.value = True
                    self.imu_flag.value = True

                    imu = self.sensor_data["imu"]
                    sensor_time = self.sensor_data["sensor_time_us"]

                    if imu is None or sensor_time is None:
                        yield self.state
                        continue

                    self.first_run = False

                if self.substate == 0:
                    pass


                if False:
                    print("bingus out!")
                    self.enter_state(self.IDLE)


            # ----Begin main course loop----
            elif self.state == self.PRE_LANE:
                if self.first_run:
                    self.linesense_flag.value = True
                    self.imu_flag.value = True

                    imu = self.sensor_data["imu"]
                    if imu is None:
                        yield self.state
                        continue

                    self.course_heading = imu[0]
                    print("Course heading reference:", self.course_heading)

                    self.request_maneuver("line follow", 40, 0, 6)
                    self.first_run = False

                displacement = (
                    self.left_position_cm.value + self.right_position_cm.value
                    - self.start_position_left - self.start_position_right
                ) / 2

                if displacement >= 40:
                    self.enter_state(self.LANE_CHANGE)


            elif self.state == self.LANE_CHANGE:
                if self.first_run:
                    self.linesense_flag.value = True
                    self.imu_flag.value = True
                    self.request_maneuver("blind drive", speed=2, omega=-.5, distance=10)
                    self.substate = 0
                    self.first_run = False

                line_detected = self.sensor_data["line_detected"]
                print("Lane change:", self.substate, "line:", line_detected)

                if self.substate == 0:
                    if self.maneuver_complete() and not line_detected:
                        self.request_maneuver("line follow", speed=3)
                        self.substate = 1

                elif self.substate == 1:
                    if line_detected:
                        self.request_maneuver("line follow", speed=3, distance=30)
                        self.substate = 2


                elif self.substate == 2:
                    if self.maneuver_complete():
                        self.enter_state(self.GARAGE_APPROACH)
                        self.first_run = False


            elif self.state == self.GARAGE_APPROACH:
                if self.first_run:
                    self.request_maneuver("line follow", 0, 0, 3)
                    self.first_run = False

                displacement = (
                    self.left_position_cm.value + self.right_position_cm.value
                    - self.start_position_left - self.start_position_right
                ) / 2

                if displacement > 20 and self.sensor_data["white_background"]:
                    imu = self.sensor_data["imu"]
                    if imu is not None:
                        print("Garage heading:", imu[0], "degrees")
                    self.enter_state(self.GARAGE_ENTRY)

            elif self.state == self.GARAGE_ENTRY:
                print(
                    "Entry:", self.substate,
                    "Mode:", self.maneuver_request["mode"],
                    "IMU:", self.sensor_data["imu"],
                    "Status:", self.maneuver_status.value
                )
                if self.first_run:
                    # Align to absolute IMU heading 90 degrees.
                    print("ahhhhhhS")
                    self.request_maneuver("angle point", 0, 90, 1)
                    self.substate = 0
                    self.first_run = False

                if self.substate == 0:
                    if self.maneuver_complete():
                        self.start_position_left = self.left_position_cm.value
                        self.start_position_right = self.right_position_cm.value
                        self.request_maneuver("blind drive", 16.5, 0, 2)
                        self.substate = 1

                elif self.substate == 1:
                    displacement = (
                        self.left_position_cm.value + self.right_position_cm.value
                        - self.start_position_left - self.start_position_right
                    ) / 2

                    if displacement >= 16.5:
                        self.request_maneuver("stop", 0, 0, 0)
                        self.substate = 2

                elif self.substate == 2:
                    self.request_maneuver("angle point", 0, 175, 2)
                    self.substate = 3

                elif self.substate == 3:
                    if self.maneuver_complete():
                        self.enter_state(self.GARAGE_TRAVERSE)

            elif self.state == self.GARAGE_TRAVERSE:

                if self.substate == 0:
                    self.request_maneuver("blind drive", speed=3)

                    if self.bump_status.value:
                        self.bump_status.value = False  #refresh wall hit event after it happened
                        self.request_maneuver("stop", None, None, 0)   
                        self.substate = 1

                elif self.substate == 1:
                     self.request_maneuver("blind drive", 3, 0, -2) 
                     self.substate = 2

                elif self.substate == 2:
                    self.request_maneuver("angle point", 0, 90, 2)
                    self.substate = 3

                elif self.substate == 3:
                    if self.maneuver_complete():
                        self.enter_state(self.GARAGE_EXIT)

            elif self.state == self.GARAGE_EXIT:
                if self.first_run:
                    self.linesense_flag.value = True
                    self.request_maneuver("line follow", 0, 0, 2)
                    self.first_run = False

                if self.sensor_data["all_black"]:
                    self.request_maneuver("stop", 0, 0, 0)
                    self.enter_state(self.CUP_MOVE)
                
            elif self.state == self.CUP_MOVE:
                if self.first_run:
                    self.imu_flag.value = True
                    self.first_run = False

                displacement = (
                    self.left_position_cm.value + self.right_position_cm.value
                    - self.start_position_left - self.start_position_right
                ) / 2

                if self.substate == 0:
                    # wait until stop at black line
                    if self.maneuver_complete():
                        self.start_position_left = self.left_position_cm.value
                        self.start_position_right = self.right_position_cm.value
                        self.request_maneuver("blind drive", 0, 0, 2)
                        self.substate = 1

                elif self.substate == 1:
                    if displacement >= 7.5:
                        self.request_maneuver("stop", 0, 0, 0)
                        self.substate = 2

                elif self.substate == 2:
                    if self.maneuver_complete():
                        self.request_maneuver("angle point", 0, 0, 1)
                        self.substate = 3

                elif self.substate == 3:
                    # After alignment, measure a new 45 cm drive.
                    if self.maneuver_complete():
                        self.start_position_left = self.left_position_cm.value
                        self.start_position_right = self.right_position_cm.value
                        self.request_maneuver("blind drive", 38.5, 0, 2)
                        self.substate = 4

                elif self.substate == 4:
                    if displacement >= 38.5:
                        self.request_maneuver("stop", 0, 0, 0)
                        self.substate = 5

                elif self.substate == 5:
                    # Wait for the forward stop, then measure reverse travel.
                    if self.maneuver_complete():
                        self.start_position_left = self.left_position_cm.value
                        self.start_position_right = self.right_position_cm.value
                        self.request_maneuver("blind drive", 38.5, 0, -2)
                        self.substate = 6

                elif self.substate == 6:
                    if displacement <= -38.5:
                        self.request_maneuver("stop", 0, 0, 0)
                        self.substate = 7

                elif self.substate == 7:
                    if self.maneuver_complete():
                        self.request_maneuver("angle point", angle=90, speed=4)
                        self.substate = 8

                elif self.substate == 8:
                    if self.maneuver_complete():
                        self.request_maneuver("blind drive", distance=12.5, speed=4)
                        self.substate = 9

                elif self.substate == 9:
                    if self.maneuver_complete():
                        self.request_maneuver("angle point", angle=180, speed=4)
                        self.substate = 10

                elif self.substate == 10:
                    if self.maneuver_complete():
                        self.enter_state(self.LOOP_FIRST_HALF)

            
            elif self.state == self.LOOP_FIRST_HALF:
                # Begin following loop
                if self.first_run:
                    self.request_maneuver("line follow", speed=4)
                    self.first_run = False

                imu = self.sensor_data["imu"]
                print(f"1st: {imu[0]}")


                # Check if in 3rd quadrant of loop. Move to next state if so
                if self.substate == 0:
                    if imu is not None and imu[0] >= 0 and imu[0] <= 90:
                        self.enter_state(self.LOOP_SECOND_HALF)

            elif self.state == self.LOOP_SECOND_HALF:
                if self.first_run:
                    self.first_run = False

                imu = self.sensor_data["imu"]
                print(f"2nd: {imu[0]}")


                # Check if roughly alligned with bottom of loop. Move to next state if so
                if self.substate == 0:
                    if imu is not None and imu[0] >= 177:
                        self.enter_state(self.SLALOM_APPROACH)

            elif self.state == self.SLALOM_APPROACH:
                # Start driving forward.
                if self.first_run:
                    self.request_maneuver("blind drive", speed=4)
                    self.first_run = False

                # Wait for an all white backround (leave the loop)
                if self.substate == 0:
                    if self.sensor_data["white_background"]:
                        self.substate = 1

                # Wait for line sensor to pick up the slalom start
                if self.substate == 1:
                    if self.sensor_data["line_detected"]:
                        self.enter_state(self.SLALOM)


            elif self.state == self.SLALOM:
                # Start traversing the slalom
                if self.first_run:
                    self.request_maneuver("line follow", speed=2)
                    self.first_run = False

                # Wait for tip of endpoint
                if self.substate == 0:
                    if self.sensor_data["white_background"]:
                        self.enter_state(self.REVERSE_PARK)


            elif self.state == self.REVERSE_PARK:
                # First orient away from finish point
                if self.first_run:
                    self.request_maneuver("angle point", angle= 50, speed=4)
                    self.first_run = False

                # Wait for orientation, then drive backward set distance
                if self.substate == 0:
                    if self.maneuver_complete():
                        self.request_maneuver("blind drive", distance=38.1, speed= -4)
                        self.substate = 1

                # Final point reached!
                if self.substate == 1:
                    if self.maneuver_complete():
                        self.state = self.VICTORY

            elif self.state == self.VICTORY:
                self.end_run()  # TODO: perform the victory maneuver.
            elif self.state == self.FINISHED:
                pass  # TODO: hold position after completing the course.
            elif self.state == self.FAULT:
                pass  # TODO: stop and wait for fault recovery.
            # TODO: publish course state/substate without excessive printing.


            elif self.state == self.FAULT:
                pass  # TODO: stop and wait for fault recovery.

            yield self.state