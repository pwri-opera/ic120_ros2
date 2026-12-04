import re


def parse_vehicle_names(value: str) -> tuple[str, ...]:
    names = tuple(name.strip() for name in value.split(','))
    if not names or any(not name for name in names):
        raise ValueError('vehicles must be a non-empty comma-separated list')
    if any(re.fullmatch(r'ic120_[0-9]+', name) is None for name in names):
        raise ValueError('vehicle names must match ic120_<digits>')
    if len(set(names)) != len(names):
        raise ValueError('vehicle names must be unique')
    return names
