"""Package KRL motion blocks into controller-sized source modules."""

from itertools import chain
from zipfile import ZIP_DEFLATED, ZipFile


# Keep modules below the smartPAD editor's practical line count.
_MODULE_LINES = 8000


def _source(lines):
    return ('\r\n'.join(lines) + '\r\n').encode('ascii')


def _module_blocks(blocks, capacity):
    lines = []
    for block in blocks:
        if lines and len(lines) + len(block) > capacity:
            yield lines
            lines = []
        lines.extend(block)
    if lines:
        yield lines


class _ZipStream:
    def __init__(self):
        self.buffer = bytearray()
        self.position = 0

    def write(self, data):
        self.buffer.extend(data)
        self.position += len(data)
        return len(data)

    def tell(self):
        return self.position

    def flush(self):
        pass

    def drain(self):
        data = bytes(self.buffer)
        self.buffer.clear()
        return data


def _write_module(archive, name, lines, signals=()):
    archive.writestr(f'{name}.src', _source(lines))
    if signals:
        archive.writestr(f'{name}.dat', _source([f'DEFDAT {name}', *signals, 'ENDDAT']))


def _single_module_archive(module_name, lines, signals):
    stream = _ZipStream()
    with ZipFile(stream, 'w', compression=ZIP_DEFLATED) as archive:
        _write_module(archive, module_name, lines, signals)
    yield stream.drain()


def _archive(module_name, header, motion_groups, footer, signals):
    stream = _ZipStream()
    called_modules = []
    permit_guard = any(line.strip() == 'DECL BOOL SLC_CONTINUE' for line in header)
    parameters = 'SLC_CONTINUE:OUT' if permit_guard else ''
    part_declarations = ('  DECL BOOL SLC_CONTINUE', '  SLC_CONTINUE = TRUE') if permit_guard else ()
    with ZipFile(stream, 'w', compression=ZIP_DEFLATED) as archive:
        for index, motion in enumerate(motion_groups, 1):
            part = f'seg_{module_name[6:18]}_{index:06d}'
            called_modules.append(part)
            _write_module(archive, part, [
                '&ACCESS RVP', f'DEF {part}({parameters})', *part_declarations, *motion, 'END',
            ], signals)
            yield stream.drain()

        declaration = next(i for i, line in enumerate(header) if line.upper().startswith('DEF ')) + 1
        argument_type = 'BOOL:OUT' if permit_guard else ''
        calls = []
        for part in called_modules:
            if permit_guard:
                calls.extend((f'  {part}(SLC_CONTINUE)', '  IF NOT SLC_CONTINUE THEN', '    RETURN', '  ENDIF'))
            else:
                calls.append(f'  {part}()')
        runner = chain(header[:declaration], (f'  EXT {part}({argument_type})' for part in called_modules),
                       header[declaration:], calls, footer)
        _write_module(archive, module_name, runner)
    yield stream.drain()


def package_krl(module_name, header, blocks, footer):
    """Return one SRC or a ZIP with a main SRC calling the motion modules."""
    signals = [line for line in header if line.lstrip().startswith('SIGNAL ')]
    header = [line for line in header if line not in signals]
    blocks = iter(blocks)
    available = _MODULE_LINES - len(header) - len(footer)
    prefix = []
    size = 0
    for block in blocks:
        if size + len(block) > available:
            auxiliary = 2 if any(line.strip() == 'DECL BOOL SLC_CONTINUE' for line in header) else 0
            groups = _module_blocks(chain(prefix, (block,), blocks), _MODULE_LINES - 3 - auxiliary)
            return 'zip', _archive(module_name, header, groups, footer, signals)
        prefix.append(block)
        size += len(block)
    lines = chain(header, chain.from_iterable(prefix), footer)
    if signals:
        return 'zip', _single_module_archive(module_name, lines, signals)
    return 'src', iter((_source(lines),))
