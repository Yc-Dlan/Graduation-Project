"""Shared identifiers and review data for the island map."""

import json


FRAME = 'island_v06'


def stream_key(stream):
    return stream['id'], stream['axis_direction']


def movement_id(junction, movement):
    start_id, start_sign = stream_key(movement['incoming'])
    end_id, end_sign = stream_key(movement['outgoing'])
    return f'{junction}|{start_id}:{start_sign:+d}|{end_id}:{end_sign:+d}'


def read_reviews(path, *, required=False, fallback=None):
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        if required:
            raise
        if fallback is not None:
            return read_reviews(fallback)
        return {'frame_id': FRAME, 'schema_version': 1, 'decisions': {}}
    if data.get('frame_id') != FRAME or data.get('schema_version') != 1 or not isinstance(data.get('decisions'), dict):
        raise ValueError(f'Invalid review file {path}')
    return data
