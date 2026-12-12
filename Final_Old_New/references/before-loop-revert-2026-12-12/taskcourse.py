"""Skeletal taskcourse"""
import time
from time import ticks_diff, ticks_add
ManeuverRequest = dict  # Keep the TypedDict definition for desktop use.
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

    TEST = 69
    TEST2 = 67

    def __init__(self, start_event: Share, selected_track, bump_status, bump_flag, ignore_right_bump, sensor_data,
                 left_position_cm, right_position_cm,
                 maneuver_request, maneuver_status, course_status, stop_latch,
                 linesense_flag: Share, imu_flag: Share):
        self.start_event = start_event
        self.selected_track = selected_track
        self.bump_status = bump_status #true if bumped in garrage
        self.bump_flag = bump_flag
        self.ignore_right_bump = ignore_right_bump
        self.sensor_data = sensor_data
        self.left_position_cm = left_position_cm
        self.right_position_cm = right_position_cm
        self.maneuver_request: ManeuverRequest = maneuver_request.value
        self.maneuver_status = maneuver_status
        self.course_status = course_status
        self.stop_latch = stop_latch
        self.linesense_flag = linesense_flag
        self.imu_flag = imu_flag
        self.state = self.IDLE
        self.substate = 0
        self.request_id = 0
        self.course_heading = None
        self.first_run: bool = True
        # TODO: entry time, encoder origins, heading origin, accumulated yaw.

    def enter_state(self, state):
        """get starting position starting heading, and start time, set the state and reset substate"""
        self.start_position_right = self.right_position_cm.value #position at the start of the state
        self.start_position_left = self.left_position_cm.value #starting positions so that we can get displacement

        imu = self.sensor_data.value["imu"]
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
    def request_maneuver(self, mode:str, distance:float, angle:int, speed:int, omega=0.0):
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
                        self.enter_state(self.PRE_LANE)
                        self.start_event.value = False
                    elif self.selected_track.value == "test":
                        self.enter_state(self.TEST)
                        self.start_event.value = False

            # ----Begin testing loop----
            elif self.state == self.TEST:
                self.linesense_flag.value = True
                self.imu_flag.value = True

                imu = self.sensor_data.value["imu"]
                sensor_time = self.sensor_data.value["sensor_time_us"]

                if imu is None or sensor_time is None:
                    yield self.state
                    continue

                print("Test starting heading:", imu[0], "degrees")
                self.enter_state(self.GARAGE_APPROACH)

                if False: # self.substate == 0:
                    if displacement >= 40:
                        self.substate = 1
                        self.maneuver_request["mode"] = "blind drive"
                        self.maneuver_request["speed"] = 4
                        self.maneuver_request["omega"] = -.5
                        self.maneuver_request["request_id"] = 302
                        self.start_position_right = self.right_position_cm.value #position at the start of the state
                        self.start_position_left = self.left_position_cm.value #starting positions so that we can get displacement

                if self.substate == 1:
                    if displacement >= 10:
                        self.maneuver_request["mode"] = "line follow"
                        self.maneuver_request["speed"] = 4
                        self.maneuver_request["request_id"] = 303
                        self.substate = 2

                if self.substate == 2:
                    if self.sensor_data.value["white_background"]:
                        self.maneuver_request["mode"] = "stop"
                        self.maneuver_request["request_id"] = 304
                    

                # State exit condition
                if False:
                    print("bingus out!")
                    self.enter_state(self.IDLE)


            # ----Begin main course loop----
            # ----Begin main course loop----
            elif self.state == self.PRE_LANE:
                if self.first_run:
                    self.linesense_flag.value = True
                    self.imu_flag.value = True

                    imu = self.sensor_data.value["imu"]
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
                    self.request_maneuver("blind drive", 0, 30, 4, omega=-0.25)
                    self.substate = 0
                    self.first_run = False

                line_detected = self.sensor_data.value["line_detected"]
                print("Lane change:", self.substate, "line:", line_detected)

                if self.substate == 0:
                    if not line_detected:
                        self.substate = 1


                elif self.substate == 1:
                    if line_detected:
                        self.enter_state(self.GARAGE_APPROACH)
                        self.request_maneuver("line follow", 0, 0, 3)
                        self.first_run = False


            elif self.state == self.GARAGE_APPROACH:
                if self.first_run:
                    self.request_maneuver("line follow", 0, 0, 3)
                    self.first_run = False

                displacement = (
                    self.left_position_cm.value + self.right_position_cm.value
                    - self.start_position_left - self.start_position_right
                ) / 2

                if displacement > 5 and self.sensor_data.value["white_background"]:
                    imu = self.sensor_data.value["imu"]
                    if imu is not None:
                        print("Garage heading:", imu[0], "degrees")
                    self.enter_state(self.GARAGE_ENTRY)

            elif self.state == self.GARAGE_ENTRY:
                print(
                    "Entry:", self.substate,
                    "Mode:", self.maneuver_request["mode"],
                    "IMU:", self.sensor_data.value["imu"],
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
                    self.request_maneuver("blind drive", NotImplemented, 0, 3)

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

                if self.sensor_data.value["all_black"]:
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
                    if displacement >= 15:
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
                        self.request_maneuver("blind drive", 45, 0, 2)
                        self.substate = 4

                elif self.substate == 4:
                    if displacement >= 45:
                        self.request_maneuver("stop", 0, 0, 0)
                        self.substate = 5

                elif self.substate == 5:
                    # Wait for the forward stop, then measure reverse travel.
                    if self.maneuver_complete():
                        self.start_position_left = self.left_position_cm.value
                        self.start_position_right = self.right_position_cm.value
                        self.request_maneuver("blind drive", 45, 0, -2)
                        self.substate = 6

                elif self.substate == 6:
                    if displacement <= -45:
                        self.request_maneuver("stop", 0, 0, 0)
                        self.substate = 7

                elif self.substate == 7:
                    if self.maneuver_complete():
                        self.enter_state(self.LOOP_FIRST_HALF)
            
            elif self.state == self.LOOP_FIRST_HALF:
                if self.first_run:
                    self.imu_flag.value = True
                    self.request_maneuver("angle point", 0, 90, 1)
                    self.substate = 0
                    self.first_run = False

                if self.state == 0:
                     if self.maneuver_complete():
                        self.request_maneuver("blind drive", 3, 0, 2)
                        self.substate = 1

                if self.substate == 1:
                    # Wait until absolute heading 90 degrees is reached.
                    if self.maneuver_complete():
                        self.request_maneuver("angle point", 0, 180, 1)
                        self.substate = 2

                elif self.substate == 2:
                    # After reaching 180 degrees, start line following.
                    if self.maneuver_complete():
                        self.linesense_flag.value = True
                        self.request_maneuver("line follow", 0, 0, 2)
                        self.substate = 3

                elif self.substate == 3:
                   pass
                        
            elif self.state == self.LOOP_SECOND_HALF:
                pass
            elif self.state == self.SLALOM_APPROACH:
                pass
            elif self.state == self.SLALOM:
                pass  # TODO: complete the slalom.
            elif self.state == self.REVERSE_PARK:
                pass  # TODO: reverse into the parking space.
            elif self.state == self.VICTORY:
                pass  # TODO: perform the victory maneuver.
            elif self.state == self.FINISHED:
                pass  # TODO: hold position after completing the course.
            elif self.state == self.FAULT:
                pass  # TODO: stop and wait for fault recovery.
            # TODO: publish course state/substate without excessive printing.


            elif self.state == self.FAULT:
                pass  # TODO: stop and wait for fault recovery.

            yield self.state
