"""Small dense matrix operations for the local EKF."""

from math import isfinite, sqrt

Matrix = list[list[float]]


def diagonal(values: list[float]) -> Matrix:
    return [[value if row == col else 0.0 for col in range(len(values))]
            for row, value in enumerate(values)]


def transpose(matrix: Matrix) -> Matrix:
    return [list(column) for column in zip(*matrix)]


def multiply(left: Matrix, right: Matrix) -> Matrix:
    columns = transpose(right)
    return [[sum(a * b for a, b in zip(row, column)) for column in columns]
            for row in left]


def symmetric(matrix: Matrix) -> Matrix:
    return [[0.5 * value + 0.5 * matrix[col][row] for col, value in enumerate(line)]
            for row, line in enumerate(matrix)]


def cholesky(matrix: Matrix) -> Matrix:
    """Factor a symmetric positive-definite matrix or raise ArithmeticError."""
    size = len(matrix)
    factor = [[0.0] * size for _ in range(size)]
    # Plain loops: this runs after every 400 Hz prediction.
    for row in range(size):
        lower, source = factor[row], matrix[row]
        for col in range(row + 1):
            other = factor[col]
            residual = source[col]
            for k in range(col):
                residual -= lower[k] * other[k]
            if not isfinite(residual) or (row == col and residual <= 0.0):
                raise ArithmeticError("Covariance must be finite and positive definite.")
            if row == col:
                lower[col] = sqrt(residual)
            else:
                lower[col] = residual / other[col]
    return factor


def solve_cholesky(factor: Matrix, rhs: list[float]) -> list[float]:
    """Solve L L^T x = rhs using the lower-triangular factor L."""
    size = len(factor)
    intermediate = [0.0] * size
    for row in range(size):
        known = sum(factor[row][k] * intermediate[k] for k in range(row))
        intermediate[row] = (rhs[row] - known) / factor[row][row]
    result = [0.0] * size
    for row in reversed(range(size)):
        known = sum(factor[k][row] * result[k] for k in range(row + 1, size))
        result[row] = (intermediate[row] - known) / factor[row][row]
    return result
