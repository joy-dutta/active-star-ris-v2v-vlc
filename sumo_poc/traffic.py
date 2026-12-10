"""SUMO process and traffic records used by the signalized-corner studies."""

from dataclasses import dataclass
import os
from pathlib import Path
import shutil
import subprocess
from xml.etree import ElementTree as ET


STEP_SECONDS = 0.10


@dataclass(frozen=True)
class Vehicle:
    """Front bumper centre, Cartesian heading in radians, and physical size."""

    x: float
    y: float
    heading: float
    speed: float
    length: float
    width: float
    height: float


@dataclass(frozen=True)
class Frame:
    time: float
    vehicles: dict[str, Vehicle]


def _binary(directory: Path | None, name: str) -> str | None:
    if directory is None:
        return shutil.which(name)
    for filename in (f'{name}.exe', name):
        candidate = directory / filename
        if candidate.is_file():
            return str(candidate.resolve())
    return None


def find_sumo(bin_dir: Path | None = None) -> str:
    """Find SUMO for the supplied network and signal files."""
    if bin_dir is None and os.environ.get('SUMO_HOME'):
        bin_dir = Path(os.environ['SUMO_HOME']) / 'bin'
    executable = _binary(bin_dir, 'sumo')
    if executable is None:
        raise FileNotFoundError('Could not find SUMO. Put it on PATH or pass --sumo-bin.')
    return executable


def _write_xml(root: ET.Element, path: Path) -> None:
    ET.indent(root, space='  ')
    ET.ElementTree(root).write(path, encoding='utf-8', xml_declaration=True)


def _run(command: list[str], log: Path) -> str:
    environment = os.environ.copy()
    runtime = Path(command[0]).resolve().parent.parent
    if (runtime / 'data/xsd').is_dir():
        environment['SUMO_HOME'] = str(runtime)
    result = subprocess.run(command, capture_output=True, text=True, timeout=90, env=environment)
    log.write_text(result.stdout + result.stderr, encoding='utf-8')
    if result.returncode:
        raise RuntimeError(f'{Path(command[0]).stem} failed. See {log}: {result.stderr.strip()}')
    return result.stdout + result.stderr
