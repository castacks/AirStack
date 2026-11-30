"""Selected-file image reconstruction: whiteouts affect only earlier layers."""
import posixpath


def apply_layer(previous, whiteouts, updates):
    result = dict(previous)
    for name in whiteouts:
        directory, base = posixpath.split(name)
        if base == '.wh..wh..opq':
            remove = [p for p in result if not directory or p.startswith(directory + '/')]
        elif base.startswith('.wh.'):
            target = posixpath.join(directory, base[4:])
            remove = [p for p in result if p == target or p.startswith(target + '/')]
        else:
            raise ValueError('NOT_A_WHITEOUT')
        for path in remove:
            result.pop(path)
    result.update(updates)
    return result
