"""Apply the direction-conditioned calibration on a board with standard Python."""
import argparse
import json
import math
from pathlib import Path


def correction(phase, order, coefficients):
    return (coefficients[0]
            + sum(coefficients[k] * math.sin(k * phase)
                  + coefficients[order + k] * math.cos(k * phase)
                  for k in range(1, order + 1)))


def angle(raw, direction, model):
    if type(raw) != int or not 0 <= raw <= 4095 or direction not in ('forward', 'reverse'):
        raise ValueError('Expected a 12-bit raw count and a forward or reverse approach')
    phase = raw * math.tau / 4096
    order = model['order']
    c = model['coefficients_deg']
    value = model['sign'] * math.degrees(phase) + correction(phase, order, c)
    if model['directional_order'] >= 0:
        adjustment = correction(phase, model['directional_order'], c[2 * order + 1:])
        value += adjustment if direction == 'forward' else -adjustment
    return value % 360


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('coefficients', type=Path)
    p.add_argument('condition', help='stationary, 8rpm, or 10rpm for the latest calibration')
    p.add_argument('direction', choices=['forward', 'reverse'])
    p.add_argument('raw', type=int)
    args = p.parse_args()
    model = json.loads(args.coefficients.read_text())[args.condition]
    print(f'{angle(args.raw, args.direction, model):.5f}')
