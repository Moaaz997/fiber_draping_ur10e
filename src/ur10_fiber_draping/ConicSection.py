import math
import numpy as np
from ur10_fiber_draping.Line import Line, Axis, AxisDirection


class ConicSection:
    _top_diameter = None
    _bottom_diameter = None
    _height = None
    _num_points = None
    _radius_grid = None
    _z_grid = None
    _surface = []
    _lines = None
    trajectories = None
    _trajectory_plots = None
    _figure = None

    def __init__(self, top_diameter, bottom_diameter, height, num_points):
        self._mesh_size = None
        self._top_diameter = top_diameter
        self._bottom_diameter = bottom_diameter
        self._height = height
        self._create_conical_surface(num_points)

    def _create_conical_surface(self, num_points):
        self._num_points = num_points
        top_radius = self._top_diameter / 2
        bottom_radius = self._bottom_diameter / 2
        height = self._height

        theta = np.linspace(0, 2 * np.pi, num_points)
        z = np.linspace(0, height, num_points)
        theta, z = np.meshgrid(theta, z)

        self._z_grid = z

        radius = bottom_radius - (bottom_radius - top_radius) * (z / height)
        self._radius_grid = radius

    def get_surface(self):
        return self._surface

    def _split_surface_x(self):
        lines = []
        mesh_size = self._mesh_size
        radius_bottom = self._bottom_diameter / 2
        radius_grid = self._radius_grid

        x_section_values_positive = np.arange(0, radius_bottom, mesh_size)
        x_section_values_negative = np.arange(0, -radius_bottom, -mesh_size)
        x_section_values = list(set(x_section_values_negative) | set(x_section_values_positive))
        x_section_values.sort()

        for x_section in x_section_values:
            valid_mask = radius_grid >= x_section

            z_grid = self._z_grid
            y_line_positive = np.full_like(radius_grid, np.nan)
            y_line_positive[valid_mask] = np.sqrt(radius_grid[valid_mask] ** 2 - x_section ** 2)

            if abs(x_section) < self._top_diameter / 2:
                rows, cols = y_line_positive.shape
                y_line_positive = np.column_stack((y_line_positive, np.zeros(rows)))
                y_line_positive = np.vstack((y_line_positive, np.zeros((1, cols + 1))))
                z_grid = np.column_stack((z_grid, np.full((rows,), self._height)))
                new_row = np.full((1, cols + 1), self._height)
                z_grid = np.vstack((z_grid, new_row))

            y_line_positive_reversed = y_line_positive[::-1, :]
            y_line = np.concatenate((y_line_positive, -y_line_positive_reversed), axis=0)

            z_reversed = z_grid[::-1, :]
            z_line = np.concatenate((z_grid, z_reversed), axis=0)

            x_coords = np.full(y_line.shape, x_section)[:, 1].flatten()
            y_coords = y_line[:, 1].flatten()
            z_coords = z_line[:, 1].flatten()

            valid_indices = ~np.isnan(y_coords)
            x_coords = x_coords[valid_indices]
            y_coords = y_coords[valid_indices]
            z_coords = z_coords[valid_indices]
            coordinates = np.column_stack((x_coords, y_coords, z_coords))

            line = Line(axis=Axis.X, plane=x_section, coordinates=coordinates)
            lines.append(line)
        return lines

    def _split_surface_y(self):
        lines = []
        mesh_size = self._mesh_size
        radius_bottom = self._bottom_diameter / 2
        radius_grid = self._radius_grid
        y_section_values_positive = np.arange(0, radius_bottom, mesh_size)
        y_section_values_negative = np.arange(0, -radius_bottom, -mesh_size)
        y_section_values = list(set(y_section_values_negative) | set(y_section_values_positive))
        y_section_values.sort()

        for y_section in y_section_values:
            valid_mask = radius_grid >= y_section

            z_grid = self._z_grid

            x_line_positive = np.full_like(radius_grid, np.nan)
            x_line_positive[valid_mask] = np.sqrt(radius_grid[valid_mask] ** 2 - y_section ** 2)

            if abs(y_section) < self._top_diameter / 2:
                rows, cols = x_line_positive.shape
                x_line_positive = np.column_stack((x_line_positive, np.zeros(rows)))
                x_line_positive = np.vstack((x_line_positive, np.zeros((1, cols + 1))))
                z_grid = np.column_stack((z_grid, np.full((rows,), self._height)))
                new_row = np.full((1, cols + 1), self._height)
                z_grid = np.vstack((z_grid, new_row))

            x_line_positive_reversed = x_line_positive[::-1, :]
            x_line = np.concatenate((x_line_positive, -x_line_positive_reversed), axis=0)

            z_reversed = z_grid[::-1, :]
            z_line = np.concatenate((z_grid, z_reversed), axis=0)

            x_coords = x_line[:, 1].flatten()
            y_coords = np.full(x_line.shape, y_section)[:, 1].flatten()
            z_coords = z_line[:, 1].flatten()

            if y_section < self._top_diameter:
                np.append(x_coords, [0])

            valid_indices = ~np.isnan(x_coords)

            x_coords = x_coords[valid_indices]
            y_coords = y_coords[valid_indices]
            z_coords = z_coords[valid_indices]

            coordinates = np.column_stack((x_coords, y_coords, z_coords))

            line = Line(axis=Axis.Y, plane=y_section, coordinates=coordinates)
            lines.append(line)
        return lines

    def split_surface(self, mesh_size):
        self._mesh_size = mesh_size
        self._lines = self._split_surface_x() + self._split_surface_y()

    def get_line(self, axis, plane):
        lines = self._lines
        filtered_lines = list(filter(lambda line: line.get_axis() == axis and line.get_plane_value() == plane, lines))
        return filtered_lines

    def line_reducer(self, matrix):
        if matrix.shape[0] <= 5:
            return matrix
        else:
            return matrix[[0, 1, 2, 3, 4, -4, -3, -2, -1], :]

    def trajectory_start_fixer(self, trajectories_dictionary):
        for k, v in trajectories_dictionary.items():
            z_axis = v[:, 2]
            if z_axis[1] > z_axis[0]:
                trajectories_dictionary[k] = v[::-1, :]
        return trajectories_dictionary

    def trajectory_planer(self):
        mesh_size = self._mesh_size
        trajectories_coordinates = {}
        trajectory_counter = 1
        plane_offset = 0
        top_cap_reach = (self._top_diameter / 2) * math.sin(math.pi / 4)
        bottom_cap_reach = (self._bottom_diameter / 2) * math.sin(math.pi / 4)

        height = self._height

        trajectories_coordinates[trajectory_counter] = self.line_reducer(
            self.get_line_coordinates(Axis.X, AxisDirection.POSITIVE,
                                      0))
        trajectory_counter += 1
        trajectories_coordinates[trajectory_counter] = self.line_reducer(
            self.get_line_coordinates(Axis.X, AxisDirection.NEGATIVE,
                                      0))
        trajectory_counter += 1
        trajectories_coordinates[trajectory_counter] = self.line_reducer(
            self.get_line_coordinates(Axis.Y, AxisDirection.NEGATIVE,
                                      0))
        trajectory_counter += 1
        trajectories_coordinates[trajectory_counter] = self.line_reducer(
            self.get_line_coordinates(Axis.Y, AxisDirection.POSITIVE,
                                      0))
        trajectory_counter += 1

        plane_offset += mesh_size
        for i in range(int(bottom_cap_reach / mesh_size)):
            line_coordinates = self.get_line_coordinates(Axis.Y, AxisDirection.NEGATIVE, plane_offset)
            if plane_offset < top_cap_reach:
                new_row = np.array([-plane_offset, plane_offset, height])
                line_coordinates = np.vstack((new_row, line_coordinates))
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  0] <= -plane_offset])
            else:
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  0] < -plane_offset])
            trajectory_counter += 1

            line_coordinates = self.get_line_coordinates(Axis.X, AxisDirection.POSITIVE, -plane_offset)[::-1]
            if plane_offset < top_cap_reach:
                new_row = np.array([-plane_offset, plane_offset, height])
                line_coordinates = np.vstack((new_row, line_coordinates))
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  1] >= plane_offset])
            else:
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  1] > plane_offset])
            trajectory_counter += 1

            line_coordinates = self.get_line_coordinates(Axis.X, AxisDirection.NEGATIVE, plane_offset)
            if plane_offset < top_cap_reach:
                new_row = np.array([plane_offset, -plane_offset, height])
                line_coordinates = np.vstack((new_row, line_coordinates))
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  1] <= -plane_offset])
            else:
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  1] < -plane_offset])
            trajectory_counter += 1

            line_coordinates = self.get_line_coordinates(Axis.Y, AxisDirection.POSITIVE, -plane_offset)[::-1]
            if plane_offset < top_cap_reach:
                new_row = np.array([plane_offset, -plane_offset, height])
                line_coordinates = np.vstack((new_row, line_coordinates))
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  0] >= plane_offset])
            else:
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  0] > plane_offset])
            trajectory_counter += 1

            line_coordinates = self.get_line_coordinates(Axis.Y, AxisDirection.NEGATIVE, -plane_offset)
            if plane_offset < top_cap_reach:
                new_row = np.array([-plane_offset, -plane_offset, height])
                line_coordinates = np.vstack((new_row, line_coordinates))
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  0] <= -plane_offset])
            else:
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  0] < -plane_offset])
            trajectory_counter += 1

            line_coordinates = self.get_line_coordinates(Axis.X, AxisDirection.NEGATIVE, -plane_offset)
            if plane_offset < top_cap_reach:
                new_row = np.array([-plane_offset, -plane_offset, height])
                line_coordinates = np.vstack((new_row, line_coordinates))
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  1] <= -plane_offset])
            else:
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  1] < -plane_offset])
            trajectory_counter += 1

            line_coordinates = self.get_line_coordinates(Axis.X, AxisDirection.POSITIVE, plane_offset)[::-1]
            if plane_offset < top_cap_reach:
                new_row = np.array([plane_offset, plane_offset, height])
                line_coordinates = np.vstack((new_row, line_coordinates))
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  1] >= plane_offset])
            else:
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  1] > plane_offset])
            trajectory_counter += 1

            line_coordinates = self.get_line_coordinates(Axis.Y, AxisDirection.POSITIVE, plane_offset)[::-1]
            if plane_offset < top_cap_reach:
                new_row = np.array([plane_offset, plane_offset, height])
                line_coordinates = np.vstack((new_row, line_coordinates))
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  0] >= plane_offset])
            else:
                trajectories_coordinates[trajectory_counter] = self.line_reducer(line_coordinates[line_coordinates[:,
                                                                                                  0] > plane_offset])
            trajectory_counter += 1

            plane_offset += mesh_size

        rearranged_trajectory_coordinates = self.trajectory_start_fixer(trajectories_coordinates)
        self.trajectories = rearranged_trajectory_coordinates
        return rearranged_trajectory_coordinates

    def get_line_coordinates(self, axis, axis_direction, plane_section):
        line = self.get_line(axis, plane_section)
        if line:
            coordinates = line[0].get_coordinates()
        else:
            print("No line found for the given axis and plane section.")
            return None

        rows, cols = np.shape(coordinates)
        if axis_direction == AxisDirection.POSITIVE:
            return coordinates[:int(rows / 2), :]
        else:
            return coordinates[int(rows / 2):, :]
