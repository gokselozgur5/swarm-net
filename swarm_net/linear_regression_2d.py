"""Ordinary least-squares 1D linear trend fitter for battery-drain and drift forecasting."""

from dataclasses import dataclass
import math
import sys
from typing import Sequence, Tuple


@dataclass(frozen=True)
class LinearRegressionResult:
    """Fitted ordinary least-squares linear trend model."""

    slope: float
    intercept: float
    r_squared: float
    rmse: float
    sample_count: int


def fit_linear_regression(points: Sequence[Tuple[float, float]]) -> LinearRegressionResult:
    """Fit an OLS line y = slope * x + intercept to (x, y) points."""
    if len(points) < 2:
        raise ValueError("at least two points are required")
    for x, y in points:
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError("all coordinates must be finite")
    n = float(len(points))
    mean_x = sum(x for x, _ in points) / n
    mean_y = sum(y for _, y in points) / n
    ys = [y for _, y in points]
    if min(ys) == max(ys):
        mean_y = min(ys)
    sxx = sum((x - mean_x) ** 2 for x, _ in points)
    if sxx <= sys.float_info.epsilon:
        raise ValueError("x values must have non-zero variance")
    sxy = sum((x - mean_x) * (y - mean_y) for x, y in points)
    sst = sum((y - mean_y) ** 2 for _, y in points)
    slope = sxy / sxx
    intercept = mean_y - slope * mean_x
    sse = sum((y - (slope * x + intercept)) ** 2 for x, y in points)
    r_squared = 1.0 if sst <= sys.float_info.epsilon else max(0.0, min(1.0, 1.0 - sse / sst))
    rmse = math.sqrt(sse / n)
    return LinearRegressionResult(slope, intercept, r_squared, rmse, len(points))


def predict_y(model: LinearRegressionResult, x: float) -> float:
    """Predict y for a given x using a fitted linear regression model."""
    if not math.isfinite(x):
        raise ValueError("x must be finite")
    return model.slope * x + model.intercept
