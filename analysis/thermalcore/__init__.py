"""ThermalCore reference model: thermal, glider, variometer, pilot, simulation and metrics."""
from .model import Config, Flight, thermal_profile, thermal_w  # noqa: F401
from .params import load, load_all, derive_glider  # noqa: F401

__version__ = "0.1.0"
