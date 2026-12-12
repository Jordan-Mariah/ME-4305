from typing import TypedDict, Any

class SensorData(TypedDict):
    line: float | None # Position of line centroid from center of line sensor in cm. - to + == left to right.
    all_black: bool # Whether line sensor is parallel with line. Must be reset, line sensor will not change it back to false.
    imu: tuple[float, float, int] | None # (angle, omega, time ellapsed) TODO document units, I no rember :(
<<<<<<< HEAD
    white_backround: bool | None # Whether line sensor detects the whit backround. Must reset like all_black.
    line_detected: bool | None # Whether the sensor is on a line
    sensor_time_us: Any # Unkown TODO document
    linear_displacement: float | None # Total linear displacement in cm according to both encoders
    angular_displacement: float | None # Total angular displacement in radians accordint to both encoders
=======
    white_backround: bool | None # Whether line sensor detects the whit backround. Must reset like all_black (latched).
    line_detected: bool | None # Whether the sensor is on a line
    sensor_time_us: Any # Unkown TODO document
    linear_displacement: float | None # Total linear displacement in cm according to both encoders
    angular_displacement: float | None # Total angular displacement in radians accordint to both encoders
    bump_flag: bool | None # Whether bumper has been hit. Must be reset (latched)
>>>>>>> 11d4f69e883af068a72f3ce8748c8254278327b0
