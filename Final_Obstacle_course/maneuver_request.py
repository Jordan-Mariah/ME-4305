from typing import TypedDict, Literal

class ManeuverRequest(TypedDict):
    request_id: int
    distance: float
    angle: float
    omega: float
    speed: float
    mode: Literal["line follow", "stop", "lane change", "blind drive forward", "blind drive reverse", "angle point"]