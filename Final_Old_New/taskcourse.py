"""Skeletal taskcourse"""
import time
from time import ticks_diff, ticks_add
<<<<<<< HEAD
ManeuverRequest = dict  # Keep the TypedDict definition for desktop use.
=======
from maneuver_request import ManeuverRequest
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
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

<<<<<<< HEAD
    def __init__(self, start_event: Share, selected_track, bump_status, bump_flag, sensor_data,
=======
    def __init__(self, start_event: Share, selected_track, bump_status, sensor_data,
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
                 left_position_cm, right_position_cm,
                 maneuver_request, maneuver_status, course_status, stop_latch,
                 linesense_flag: Share, imu_flag: Share):
        self.start_event = start_event
        self.selected_track = selected_track
<<<<<<< HEAD
        self.bump_status = bump_status #true if bumped in garrage
        self.bump_flag = bump_flag
=======
        self.bump_status = bump_status
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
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
        self.first_run: bool = True
        # TODO: entry time, encoder origins, heading origin, accumulated yaw.

    def enter_state(self, state):
        """get starting position starting heading, and start time, set the state and reset substate"""
        self.start_position_right = self.right_position_cm.value #position at the start of the state
        self.start_position_left = self.left_position_cm.value #starting positions so that we can get displacement

        if self.sensor_data.value["imu"] != None and self.sensor_data.value["imu"] != None:
            self.start_heading = self.sensor_data.value["imu"][0]

        else:
            self.start_heading = None

<<<<<<< HEAD
        self.bump_status.value = False
        self.bump_flag.value = state == self.GARAGE_TRAVERSE

=======
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
        self.start_time = time.ticks_us()

        self.first_run = True
        self.state = state
        self.substate = 0

    #request only for begining a new maneuver like entering a new state or substate
<<<<<<< HEAD
    def request_maneuver(self, mode:str, distance:float, angle:int, speed:int, omega=0.0):
=======
    def request_maneuver(self, mode:str, distance:float, angle:int, speed:int):
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
        """increment ID and publish request."""

        self.request_id += 1

<<<<<<< HEAD
=======
        self.maneuver_request["request_id"] = self.request_id
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
        self.maneuver_request["mode"] = mode
        self.maneuver_request["distance"] = distance
        self.maneuver_request["angle"] = angle
        self.maneuver_request["speed"] = speed
<<<<<<< HEAD
        self.maneuver_request["omega"] = omega
        self.maneuver_request["request_id"] = self.request_id
=======
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0


    def maneuver_complete(self):
        """require matching request ID ompleted status."""
        return(
            self.maneuver_request["request_id"] >= 0
<<<<<<< HEAD
            and self.maneuver_status.value["ID"] == self.maneuver_request["request_id"] 
            and self.maneuver_status.value["status"] == "complete"
=======
            and self.maneuver_status["ID"] == self.maneuver_request["request_id"] 
            and self.maneuver_status["status"] == "complete"
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
        )

    def end_run(self):
        self.state = self.IDLE
        self.start_event.value = False
<<<<<<< HEAD
        self.bump_flag.value = False
=======
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
        self.maneuver_request["request_id"] = 000
        self.maneuver_request["mode"] = "stop"


    def run(self):
        while True:
<<<<<<< HEAD

            if self.stop_latch.value:
                self.state = self.IDLE
                self.substate = 0
                self.bump_flag.value = False
                self.bump_status.value = False
                self.start_event.value = False
                yield self.state
                continue

            if self.state != self.IDLE:
                self.start_event.value = False

=======
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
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
                    self.linesense_flag.value = True
                    self.imu_flag = True
                    self.maneuver_request["mode"] = "line follow"
                    self.maneuver_request["speed"] = 4
                    self.maneuver_request["distance"] = 40
                    self.maneuver_request["request_id"] = 301

                    # Always set first run to false after this section
                    self.first_run = False

                # Core state logic
                print(self.maneuver_status.value["status"])
                if self.maneuver_complete(): self.end_run()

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
            elif self.state == self.PRE_LANE:
                # go into line follow mode, may need to tune speeds
<<<<<<< HEAD
                if self.first_run:
                    self.linesense_flag.value = True
                    self.imu_flag.value = True
                    self.request_maneuver("line follow", 40, 0, 6)
                    self.first_run = False

                displacement = ((self.left_position_cm.value + self.right_position_cm.value)/2) - ((self.start_position_right + self.start_position_left)/2)
                if displacement > self.maneuver_request["distance"]: #status controleld by taskcourse
=======
                self.request_maneuver("line follow", 40, NotImplemented, 6)
                displacement = ((self.left_position_cm + self.right_position_cm)/2) - ((self.start_position_right + self.start_position_left)/2)
                if displacement > self.maneuver_request.value["distance"]: #status controleld by taskcourse
                    self.maneuver_complete()
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
                    self.enter_state(self.LANE_CHANGE)


            elif self.state == self.LANE_CHANGE:
<<<<<<< HEAD
                if self.first_run:
                    self.request_maneuver("lane change", 0, 0, 4)
                    self.first_run = False
                if self.maneuver_complete(): #status controlled by taskmaneuver
=======
                self.request_maneuver( "lane change", NotImplemented, NotImplemented,4)
                if self.maneuver_status.value["status"] == "complete": #status controlled by taskmaneuver
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
                    self.enter_state(self.GARAGE_APPROACH)


            elif self.state == self.GARAGE_APPROACH:
                self.request_maneuver("line follow", NotImplemented, NotImplemented, 6)
                if self.sensor_data.value["white_background"] is True:
                    self.maneuver_complete()
                    self.enter_state(self.LANE_CHANGE)

                
            elif self.state == self.GARAGE_ENTRY:

                if self.substate == 0:
                    #drive forward 12.5 cm
                    displacement = ((self.left_position_cm + self.right_position_cm)/2) - ((self.start_position_right + self.start_position_left)/2)
                    self.request_maneuver("blind drive forward", 12.5, NotImplemented, 3) #may need to tune speed or update speed midway through
<<<<<<< HEAD
                    if displacement > self.maneuver_request["distance"]: #status controleld by taskcourse
=======
                    if displacement > self.maneuver_request.value["distance"]: #status controleld by taskcourse
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
                        self.request_maneuver("stop", None, None, 0)
                        self.substate = 1

                if self.substate == 1:
                    if self.maneuver_complete():
<<<<<<< HEAD
                        self.substate = 2

                if self.substate == 2:
=======
                        self.substate == 2

                if self.subtate == 2:
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
                    self.request_maneuver("angle point", NotImplemented, -90, 2)

                pass  # TODO: enter the garage.
            elif self.state == self.GARAGE_TRAVERSE:
<<<<<<< HEAD

                if self.substate == 0:
                    #impliment blind drive

                    if self.bump_status.value:
                        self.bump_status.value = False  #refresh wall hit event after it happened
                        self.request_maneuver("stop", None, None, 0)   
                        self.substate = 1

                if self.substate == 1:
                     # TODO: backup (~25mm (maybe))
                     pass


=======
                pass  # TODO: traverse the garage.
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
            elif self.state == self.GARAGE_EXIT: #all black detection should happen in taskcourse here
                pass  # TODO: exit the garage.
            elif self.state == self.CUP_MOVE:
                pass  # TODO: move the cup.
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
                pass  # TODO: stop and wait for fault recovery.
            # TODO: publish course state/substate without excessive printing.


<<<<<<< HEAD
            yield self.state
=======
            yield self.state
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
