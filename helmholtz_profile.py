"""Measured low-frequency coil model, independent of the original calibration."""
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

CHANNELS = ('xp', 'xm', 'yp', 'ym', 'z')
LABELS = ('MD1 X pair (parallel)', 'MD2 +Y', 'MD3 -Y', 'MD4 +Z', 'MD5 -Z')
AXES = ('x', 'y', 'y', 'z', 'z')
DRIVER_CURRENT_CAP_A = 10.0
HELMHOLTZ_MAX_HZ = 50.0
CUSTOM_LAYOUT = 'helmholtz_x_biased'
PREVIOUS_CUSTOM_LOADS = ('+X', '-X', '+Y', '-Y', 'Z pair')
LOAD_OPTIONS = tuple(load for axis in 'XYZ' for load in (f'+{axis}', f'-{axis}', f'{axis} pair'))
MODE_LABELS = {
    'legacy': 'Microscope Mount',
    'helmholtz': 'Helmholtz (0-50 Hz)',
    CUSTOM_LAYOUT: 'Helmholtz Custom (0-50 Hz)',
}


@dataclass(frozen=True)
class CoilLayout:
    labels: tuple
    axes: tuple
    shares: tuple
    default_limits: tuple


COIL_LAYOUTS = {
    'helmholtz': CoilLayout(LABELS, AXES, (1, .5, .5, .5, .5), (10.0, 6.0, 6.0, 6.0, 6.0)),
    CUSTOM_LAYOUT: CoilLayout(
        tuple(f'MD{i} {load}' for i, load in enumerate(PREVIOUS_CUSTOM_LOADS, 1)),
        ('x', 'x', 'y', 'y', 'z'), (.5, .5, .5, .5, 1), (6.0,) * 5),
}
UNASSIGNED_WIRING = CoilLayout(tuple(f'MD{i}' for i in range(1, 6)), ('',) * 5,
                               (0,) * 5, COIL_LAYOUTS[CUSTOM_LAYOUT].default_limits)


def validate_driver_loads(loads):
    if not isinstance(loads, (list, tuple)) or len(loads) != len(CHANNELS):
        raise ValueError('Assign one load to each driver.')
    valid = [{f'{paired} pair', *(f'{sign}{axis}' for axis in 'XYZ' if axis != paired for sign in '+-')}
             for paired in 'XYZ']
    if any(load not in LOAD_OPTIONS for load in loads) or set(loads) not in valid:
        raise ValueError('Assign one coil pair and the four individual coils from the other two axes, each once.')
    return tuple(loads)


def get_coil_wiring(layout, loads=None):
    wiring = COIL_LAYOUTS[layout]
    if loads is None:
        return wiring
    if layout != CUSTOM_LAYOUT:
        raise ValueError('Custom driver assignments belong to Helmholtz Custom.')
    loads = validate_driver_loads(loads)
    return CoilLayout(
        tuple(f'MD{i} {load}' for i, load in enumerate(loads, 1)),
        tuple((load[0] if load.endswith(' pair') else load[1]).lower() for load in loads),
        tuple(1 if load.endswith(' pair') else .5 for load in loads),
        wiring.default_limits,
    )


def solve3(matrix, rhs):
    """Solve a three-variable linear system with partial pivoting."""
    rows = [list(row) + [value] for row, value in zip(matrix, rhs)]
    for col in range(3):
        pivot = max(range(col, 3), key=lambda i: abs(rows[i][col]))
        rows[col], rows[pivot] = rows[pivot], rows[col]
        scale = rows[col][col]
        if abs(scale) < 1e-10:
            raise ValueError('Three-axis system is singular.')
        rows[col] = [value / scale for value in rows[col]]
        for i, row in enumerate(rows):
            if i != col:
                rows[i] = [value - row[col] * pivot_value for value, pivot_value in zip(row, rows[col])]
    return [row[3] for row in rows]


@dataclass
class HelmholtzProfile:
    # Signed net system-axis mT per driver amp, including both coils on a shared driver.
    slopes: list
    limits: list | None = None
    sensor_signs: list = field(default_factory=lambda: [1, -1, -1])
    sensor_axes: list = field(default_factory=lambda: ['y', 'z', 'x'])
    response_mT_per_A: list | None = None
    enabled_bias_mT: list | None = None

    layout: str = 'helmholtz'
    driver_loads: tuple | None = None

    def __post_init__(self):
        if self.layout not in COIL_LAYOUTS:
            raise ValueError('Unsupported Helmholtz wiring layout.')
        if self.layout == CUSTOM_LAYOUT and self.driver_loads is None:
            self.driver_loads = PREVIOUS_CUSTOM_LOADS
        wiring = get_coil_wiring(self.layout, self.driver_loads)
        if self.driver_loads is not None:
            self.driver_loads = tuple(self.driver_loads)
        if self.limits is None:
            self.limits = wiring.default_limits
        if len(self.slopes) != 5 or len(self.limits) != 5 or len(self.sensor_signs) != 3:
            raise ValueError('Need five slopes, five limits and three sensor signs.')
        self.slopes = [float(v) for v in self.slopes]
        self.limits = [float(v) for v in self.limits]
        if not all(math.isfinite(v) and abs(v) >= 1e-6 for v in self.slopes):
            raise ValueError('Enter measured nonzero signed mT/A slopes for all five drivers.')
        if not all(math.isfinite(v) and 0 < v <= DRIVER_CURRENT_CAP_A for v in self.limits):
            raise ValueError(f'Each driver limit must be positive and at most {DRIVER_CURRENT_CAP_A:g} A.')
        if any(v not in (-1, 1) for v in self.sensor_signs):
            raise ValueError('Sensor signs must be +1 or -1.')
        if sorted(self.sensor_axes) != ['x', 'y', 'z']:
            raise ValueError('Assign each raw sensor axis exactly once to system X, Y and Z.')
        self.sensor_axes = list(self.sensor_axes)
        basis = [(1, 0, 0), (0, 1, 0), (0, 0, 1)]
        indices = ['xyz'.index(axis) for axis in wiring.axes]
        coefficients = self.coefficients
        self._current_gain = [[coefficient * value for value in basis[axis]]
                              for coefficient, axis in zip(coefficients, indices)]
        self._neutral_current = [0.0] * 5
        if self.response_mT_per_A is not None or self.enabled_bias_mT is not None:
            if (self.response_mT_per_A is None or len(self.response_mT_per_A) != 3
                    or any(len(row) != 5 for row in self.response_mT_per_A)
                    or self.enabled_bias_mT is None or len(self.enabled_bias_mT) != 3):
                raise ValueError('Field correction needs a 3 × 5 response matrix and three zero offsets.')
            self.response_mT_per_A = [list(map(float, row)) for row in self.response_mT_per_A]
            self.enabled_bias_mT = list(map(float, self.enabled_bias_mT))
            if not (all(math.isfinite(v) for row in self.response_mT_per_A for v in row)
                    and all(math.isfinite(v) for v in self.enabled_bias_mT)):
                raise ValueError('Field correction values must be finite.')

            # Keep the nominal coil-pair sharing while correcting cross-axis
            # response with the measured map from the three field commands.
            response = [[sum(v * gain[j] for v, gain in zip(row, self._current_gain)) for j in range(3)]
                        for row in self.response_mT_per_A]
            correction = [solve3(response, unit) for unit in basis]
            self._current_gain = [[sum(a * b for a, b in zip(row, column)) for column in correction]
                                  for row in self._current_gain]
            self._neutral_current = [-sum(gain * bias for gain, bias in zip(row, self.enabled_bias_mT))
                                     for row in self._current_gain]
            if any(not math.isfinite(amps) or abs(amps) >= limit
                   for amps, limit in zip(self._neutral_current, self.limits)):
                raise ValueError('Enabled-zero correction exceeds the tested driver range. Check the zero-current field.')

    @property
    def coefficients(self):
        # Each independently driven coil in a pair supplies half the requested axis field.
        return [share / slope for share, slope in zip(get_coil_wiring(self.layout, self.driver_loads).shares, self.slopes)]

    def axis_limits(self):
        return {axis: self.field_limit(unit) for axis, unit in zip('xyz', ((1, 0, 0), (0, 1, 0), (0, 0, 1)))}

    def field_limit(self, in_phase, quadrature=(0, 0, 0), *, square=False):
        """Largest symmetric peak within every driver's tested current range."""
        limits = []
        for row, offset, limit in zip(self._current_gain, self._neutral_current, self.limits):
            a = sum(gain * value for gain, value in zip(row, in_phase))
            b = sum(gain * value for gain, value in zip(row, quadrature))
            demand = abs(a) + abs(b) if square else math.hypot(a, b)
            if demand > 1e-12:
                limits.append((limit - abs(offset)) / demand)
        return min(limits, default=0.0)

    def currents(self, bx, by, bz):
        return [offset + x * bx + y * by + z * bz
                for offset, (x, y, z) in zip(self._neutral_current, self._current_gain)]

    def save(self, path):
        data = dict(version=2, layout=self.layout,
            slopes=self.slopes, limits=self.limits, sensor_signs=self.sensor_signs,
            sensor_axes=self.sensor_axes)
        if self.response_mT_per_A is not None:
            data.update(version=3, response_mT_per_A=self.response_mT_per_A, enabled_bias_mT=self.enabled_bias_mT)
        if self.layout == CUSTOM_LAYOUT:
            data.update(version=4, driver_loads=self.driver_loads)
        Path(path).write_text(json.dumps(data, indent=2, allow_nan=False))

    @classmethod
    def load(cls, path):
        data = json.loads(Path(path).read_text())
        version = data.get('version')
        layout = data.get('layout')
        if version not in (1, 2, 3, 4) or layout not in COIL_LAYOUTS:
            raise ValueError('Unsupported Helmholtz calibration file.')
        if version >= 2 and 'sensor_axes' not in data:
            raise ValueError('The calibration file is missing its sensor axis mapping.')
        args = (data['slopes'], data['limits'], data['sensor_signs'], data.get('sensor_axes', ['y', 'z', 'x']))
        if version == 4:
            if layout != CUSTOM_LAYOUT or 'driver_loads' not in data:
                raise ValueError('The calibration file is missing its custom driver mapping.')
            loads = validate_driver_loads(data['driver_loads'])
            return cls(*args, data.get('response_mT_per_A'), data.get('enabled_bias_mT'),
                       layout=layout, driver_loads=loads)
        if version < 3:
            return cls(*args, layout=layout)
        if data.get('response_mT_per_A') is None or data.get('enabled_bias_mT') is None:
            raise ValueError('The calibration file is missing its field correction.')
        return cls(*args, data['response_mT_per_A'], data['enabled_bias_mT'], layout=layout)
