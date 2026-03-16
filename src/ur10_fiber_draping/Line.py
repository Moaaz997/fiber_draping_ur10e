from enum import Enum


class Axis(Enum):
    X = 0
    Y = 1

class AxisDirection(Enum):
    POSITIVE = 0
    NEGATIVE = 1


class Line:
    _axis = None
    _plane_value = None
    _coordinates = None
    _plot = None

    def __init__(self, axis, plane, coordinates):
        self._axis = axis
        self._plane_value = plane
        self._coordinates = coordinates

    def set_plot(self,plot):
        self._plot = plot

    def get_plane_value(self):
        return self._plane_value

    def get_axis(self):
        return self._axis

    def set_coordinates(self, coordinates):
        self._coordinates = coordinates

    def get_coordinates(self):
        return self._coordinates

    def set_plot(self, plot):
        self._plot = plot

    def get_plot(self):
        return self._plot
