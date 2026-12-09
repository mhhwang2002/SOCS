from math import isfinite


Vector = tuple[float, ...]


def _vector(values):
    result = tuple(float(value) for value in values)
    if not result or not all(isfinite(value) for value in result):
        raise ValueError("A vector must be nonempty and finite.")
    return result
