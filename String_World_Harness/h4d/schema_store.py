"""One JSON file per Schema; shared method notes live outside schemas/.

Legacy aggregate files remain readable as explicit input, never as new output.
"""
from pathlib import Path
import re
from .io import atomic_json, encoded, read_json

NOTES = 'schema-notes.json'


def schema_filename(schema_id):
    if not isinstance(schema_id, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', schema_id):
        raise ValueError('Schema ID must be a safe filename')
    return schema_id + '.json'


def schema_sources(path):
    """All files to freeze for a directory or individual --prior input."""
    path = Path(path).resolve()
    if not path.is_dir():
        return [path]
    files = sorted(path.glob('*.json'))
    if any(p.is_symlink() for p in files):
        raise ValueError('Schema files cannot be symlinks')
    notes = path.parent / NOTES
    return files + ([notes] if notes.exists() else [])


def load_schema_collection(path):
    path = Path(path)
    if path.is_dir():
        if path.is_symlink():
            raise ValueError('Schema folder cannot be a symlink')
        schemas = []
        for source in sorted(path.glob('*.json')):
            if source.is_symlink():
                raise ValueError('Schema files cannot be symlinks')
            schema = read_json(source)
            if source.name != schema_filename(schema.get('id')):
                raise ValueError('Schema filename and ID differ')
            schemas.append(schema)
        notes = path.parent / NOTES
        metadata = read_json(notes) if notes.exists() else {}
        if 'schemas' in metadata:
            raise ValueError('Shared notes cannot contain Schema bodies')
        return {**metadata, 'schemas': schemas}
    value = read_json(path)
    if 'schemas' in value:
        return value
    if 'id' in value:
        return {'schemas': [value]}
    raise ValueError('Expected a Schema directory, one Schema or legacy response')


def _equivalent(left, right):
    def keyed(value):
        return {**{k: v for k, v in value.items() if k != 'schemas'},
                'schemas': {s['id']: s for s in value['schemas']}}
    return encoded(keyed(left)) == encoded(keyed(right))


def write_schema_collection(directory, response):
    """Preflight all collisions; publish individual files and shared notes."""
    root = Path(directory)
    target = root / 'schemas'
    legacy = root / 'schemas.json'
    notes = root / NOTES
    if any(p.is_symlink() for p in (root, target, legacy, notes)):
        raise ValueError('Schema output cannot be a symlink')
    if legacy.exists() and not _equivalent(load_schema_collection(legacy), response):
        raise ValueError('Existing experience differs; use a new asset revision')
    metadata = {k: v for k, v in response.items() if k != 'schemas'}
    if notes.exists() and encoded(read_json(notes)) != encoded(metadata):
        raise ValueError('Existing experience differs; use a new asset revision')
    paths = []
    expected = set()
    for schema in response['schemas']:
        name = schema_filename(schema['id'])
        if name in expected:
            raise ValueError('Duplicate Schema ID')
        expected.add(name)
        path = target / name
        if path.is_symlink():
            raise ValueError('Schema output cannot be a symlink')
        if path.exists() and encoded(read_json(path)) != encoded(schema):
            raise ValueError('Existing Schema differs; use a new asset revision')
        paths.append((schema, path))
    if target.exists() and {p.name for p in target.iterdir()} - expected:
        raise ValueError('Unexpected existing Schema files; use a new asset revision')
    target.mkdir(parents=True, exist_ok=True)
    for schema, path in paths:
        if not path.exists():
            atomic_json(path, schema)
    atomic_json(notes, metadata)
    if legacy.exists():
        legacy.unlink()
    return target
