"""The text messages exchanged with the ESP32 (Python side of protocol.h).

Each line is ``$TYPE,field,...*CS``: CS is the XOR of the characters between $ and *,
as two hex digits. The list of messages is in arduino/robot_firmware/protocol.h.
"""

# Status flags, the same bits as in protocol.h.
FLAGS = {
    1 << 0: 'ESTOP',
    1 << 1: 'COMMAND_TIMEOUT',
    1 << 2: 'ENCODER_REVERSED',
    1 << 3: 'WHEEL_STALLED',
    1 << 4: 'NOT_CONFIGURED',
    1 << 5: 'IMU_MISSING',
}
FLAG_ESTOP = 1 << 0
# Normal while nothing is driving the robot, so not reported as a fault.
FLAG_COMMAND_TIMEOUT = 1 << 1


def checksum(body):
    c = 0
    for b in body.encode('ascii', 'replace'):
        c ^= b
    return c


def frame(body):
    """'V,0.1,0,0' -> b'$V,0.1,0,0*55\\n'"""
    return f'${body}*{checksum(body):02X}\n'.encode('ascii')


def parse(line):
    """One received line (bytes or str) -> (type, [fields]), or None if it is damaged."""
    if isinstance(line, bytes):
        line = line.decode('ascii', 'replace')
    line = line.strip()
    if len(line) < 5 or line[0] != '$' or line[-3] != '*':
        return None
    body = line[1:-3]
    try:
        if int(line[-2:], 16) != checksum(body):
            return None
    except ValueError:
        return None
    kind, *fields = body.split(',')
    return kind, fields


def velocity(vx, vy, wz):
    return f'V,{vx:.4f},{vy:.4f},{wz:.4f}'


def settings(radius, half_sum, counts_per_rev, full_speed, kp, ki,
             max_linear_accel, max_angular_accel, encoder_signs):
    values = [radius, half_sum, counts_per_rev, full_speed, kp, ki,
              max_linear_accel, max_angular_accel]
    return 'G,' + ','.join([f'{v:.5g}' for v in values] + [str(int(s)) for s in encoder_signs])


def flag_names(flags):
    return [name for bit, name in FLAGS.items() if flags & bit]
