""" Support for logs from Dragonfly-Autopilot: translates its topics and fields to
the PX4 ones that the rest of the app uses """

import copy
import struct

import numpy as np
from pyulog import ULog

# vehicle_status.flight_mode (Dragonfly) -> vehicle_status.nav_state (PX4, see
# flight_modes_table)
_NAV_STATES = {
    0: 15, # Stabilized
    1: 1, # Altitude
    2: 2, # Position
    3: 4, # Loiter
    4: 17, # Takeoff
    5: 18, # Land
    6: 5, # Return to Land
    7: 3, # Mission
    8: 14, # Offboard
    9: 12, # Descend
    }
_NAV_STATE_UNKNOWN = 255 # not in flight_modes_table

# Order of the plots on the page: plots to compare are next to each other.
# These are the plot titles without the part in brackets, e.g. '(FIFO, IMU0)'.
_PLOT_ORDER = [
    # position
    'Altitude Estimate',
    'Local Position X', 'Local Position Y', 'Local Position Z',
    'Velocity',
    # attitude control: estimated and setpoint
    'Roll Angle', 'Roll Angular Rate',
    'Pitch Angle', 'Pitch Angular Rate',
    'Yaw Angle', 'Yaw Angular Rate',
    # from the controller to the motors
    'Manual Control Inputs',
    'Actuator Controls', 'Motor Outputs', 'Motor RPM',
    'Thrust and Magnetic Field',
    # gyro noise: raw, filtered and what is left in the controller output
    'Raw Gyro',
    'Gyro Power Spectral Density', 'Angular velocity Power Spectral Density',
    'Roll Gyro FFT', 'Pitch Gyro FFT', 'Yaw Gyro FFT',
    'Angular Velocity FFT', 'Actuator Controls FFT',
    # vibration
    'Raw Acceleration', 'Acceleration Power Spectral Density', 'Raw Acceleration FFT',
    'Vibration Metrics',
    # system: all other plots are added after these
    'Power',
    'Sampling Regularity of Sensor Data',
    ]


def get_plot_position(title):
    """ get the position of a plot on the page (sort key), from the plot title """
    title = title.split('(')[0].strip()
    return _PLOT_ORDER.index(title) if title in _PLOT_ORDER else len(_PLOT_ORDER)


def translate_dragonfly_topics(ulog):
    """ translate all Dragonfly topics of a loaded log in-place.

    Each topic is detected by a field that PX4 does not have, so PX4 logs are not
    changed, and it works for any set of logged topics.
    :param ulog: ULog object
    """
    for topic in list(ulog.data_list): # copy, because we add topics
        data = topic.data
        if topic.name == 'vehicle_status' and 'flight_mode' in data:
            data['nav_state'] = np.array(
                [_NAV_STATES.get(int(mode), _NAV_STATE_UNKNOWN) for mode in data['flight_mode']],
                dtype=np.uint8)

        elif topic.name == 'vehicle_angular_velocity' and 'angular_vel_x' in data:
            for i, axis in enumerate(['x', 'y', 'z']):
                data['xyz[{:}]'.format(i)] = data.pop('angular_vel_'+axis)

        elif topic.name == 'vehicle_angular_velocity' and 'sample_count' in data:
            topic.data = _unpack_angular_velocity(data)

        elif topic.name == 'vehicle_force_torque_setpoint':
            _add_topic(ulog, topic, 'vehicle_thrust_setpoint', _xyz_fields(data, 'force'))
            _add_topic(ulog, topic, 'vehicle_torque_setpoint', _xyz_fields(data, 'torque'))

        elif topic.name == 'actuator_motors' and 'motor_count' in data:
            # the slots after the last motor are always 0 (NaN in PX4)
            i = int(np.amax(data['motor_count']))
            while 'control[{:}]'.format(i) in data:
                del data['control[{:}]'.format(i)]
                i += 1

        elif topic.name in ('sensor_gyro', 'sensor_accel') and 'sample_count' in data:
            _add_topic(ulog, topic, topic.name+'_fifo', _fifo_fields(data))

        elif topic.name == 'telem_text':
            _add_logged_messages(ulog, data)


def _add_topic(ulog, source_topic, name, fields):
    """ add a new topic with the timestamps of an existing one """
    topic = copy.copy(source_topic)
    topic.name = name
    topic.data = {'timestamp': source_topic.data['timestamp'], **fields}
    ulog.data_list.append(topic)


def _xyz_fields(data, field_name):
    """ get a vector field under the name 'xyz' """
    return {'xyz[{:}]'.format(i): data['{:}[{:}]'.format(field_name, i)] for i in range(3)}


def _fifo_fields(data):
    """ get the fields of sensor_gyro_fifo/sensor_accel_fifo from a batch of samples.
    The timestamp is the one of the newest sample, as in PX4. """
    sample_rate = data['sample_rate_hz'].astype(np.float64)
    fields = {
        'timestamp_sample': data['timestamp'],
        # the rate is measured and can be 0 at the beginning
        'dt': np.divide(1e6, sample_rate, out=np.zeros_like(sample_rate), where=sample_rate > 0),
        'samples': data['sample_count'],
        'scale': np.ones(len(sample_rate)), # already in SI units
        }
    for name in data:
        if name.startswith(('x[', 'y[', 'z[')):
            fields[name] = data[name]
    return fields


def _unpack_angular_velocity(data):
    """ get the vector field 'xyz' with one entry per sample, from batches of samples.
    The timestamp of a batch is the one of its newest sample.

    If batches are skipped (lower logging rate), only the newest sample of each batch is
    used: the time between all samples is not constant, which gives a wrong spectrum. """
    timestamp = data['timestamp'].astype(np.int64)
    sample_count = data['sample_count'].astype(np.int64)
    sample_interval = 1e6 / data['sample_rate_hz'].astype(np.float64)
    batches_skipped = (np.median(np.diff(timestamp)) >
                       1.5 * np.median(sample_count * sample_interval))

    num_slots = sum(1 for name in data if name.startswith('x['))
    # number of newer samples in the same batch, negative for unused slots
    newer_samples = sample_count[:, np.newaxis] - 1 - np.arange(num_slots)
    used = newer_samples == 0 if batches_skipped else newer_samples >= 0

    sample_age = np.rint(newer_samples * sample_interval[:, np.newaxis]).astype(np.int64)
    fields = {'timestamp': (timestamp[:, np.newaxis] - sample_age)[used].astype(np.uint64)}
    for i, axis in enumerate(['x', 'y', 'z']):
        slots = [data['{:}[{:}]'.format(axis, slot)] for slot in range(num_slots)]
        fields['xyz[{:}]'.format(i)] = np.stack(slots, axis=1)[used]
    return fields


def _add_logged_messages(ulog, data):
    """ add the texts of telem_text to the logged messages """
    num_chars = sum(1 for name in data if name.startswith('text['))
    texts = np.stack([data['text[{:}]'.format(i)] for i in range(num_chars)], axis=1)
    for timestamp, severity, text in zip(data['timestamp'], data['severity'], texts):
        text = text.tobytes().split(b'\0')[0]
        if len(text) > 0:
            # the severities are the same as the ULog levels
            ulog.logged_messages.append(ULog.MessageLogging(
                struct.pack('<BQ', ord('0') + int(severity), int(timestamp)) + text, None))
