"""Use the archived study network to generate the seeded junction replays."""

from __future__ import annotations

import json
from os.path import relpath
from pathlib import Path
from xml.etree import ElementTree as ET
from zipfile import ZipFile

from sumo_poc import optics, traffic


ROOT = Path(__file__).resolve().parents[2]
FIGURE_INPUTS = ROOT / "data" / "figure_replays"
STUDY_INPUTS = ROOT / "data" / "signalized_corner"
SETUP = json.loads((STUDY_INPUTS / "study_setup.json").read_text(encoding="utf-8"))
MOTION = SETUP["traffic"]
DEPART = MOTION["start_seconds"]
NORTH_GREEN_END = MOTION["end_seconds"]
CASES = ("straight", "turning", "bus")
VEHICLES = {"ev": (4.6, 1.85, 1.55), "bus": (10.8, 2.47, 2.86)}

_scene = json.loads((FIGURE_INPUTS / "snapshot_checks.json").read_text(encoding="utf-8"))["site"]
SITE = optics.Scene(tuple(_scene["panel_xyz"]), tuple(_scene["normal_xy"]),
                    tuple(optics.Prism(**building) for building in _scene["buildings"]))


def seeds_for(group):
    return {split: range(first, last+1) for split, (first, last) in SETUP[group].items()}


def prepare_network(directory: Path):
    directory.mkdir(parents=True, exist_ok=False)
    with ZipFile(STUDY_INPUTS / "replay_inputs.zip") as archive:
        for name in ("corner.net.xml", "signals.add.xml"):
            (directory / name).write_bytes(archive.read(f"motion/network/{name}"))
    return ET.parse(directory / "corner.net.xml").getroot()


def find_sumo(bin_path):
    if bin_path is None:
        try:
            import sumo
        except ImportError:
            pass
        else:
            bin_path = Path(sumo.SUMO_HOME) / "bin"
    return traffic.find_sumo(bin_path)


def project_position(net, lane_id, x, y):
    lane = next(lane for lane in net.iter("lane") if lane.get("id")==lane_id)
    points = [tuple(map(float,point.split(","))) for point in lane.attrib["shape"].split()]
    return ((x-points[0][0]) if lane_id.startswith("W") else (points[0][1]-y))


def run_case(directory: Path, network_dir: Path, net, sumo, case: str, *,
             launch_positions: dict[str, float], speed: float, seed: int):
    directory.mkdir(parents=True, exist_ok=False)
    bus_speed = MOTION["bus_speed_m_s"]
    routes = ET.Element("routes")
    for key,(length,width,height) in VEHICLES.items():
        max_speed = bus_speed if key == "bus" else speed
        ET.SubElement(routes,"vType", id=key, vClass="bus" if key=="bus" else "passenger",
                      length=str(length),width=str(width),height=str(height),maxSpeed=str(max_speed),
                      minGap="2.2",accel="0.7",decel="3.5",sigma="0",speedFactor="1",speedDev="0")
    path_specs = [
        ("tx","W_in E_out",0,"ev",launch_positions["tx"],MOTION["C_lane_y_m"]),
        ("r","N_in S_out",0,"ev",MOTION["A_lane_x_m"],launch_positions["r"]),
        ("t","N_in "+("S_out" if case=="straight" else "E_out"),1,"ev",MOTION["B_lane_x_m"],launch_positions["t"]),
    ]
    if case=="bus":
        path_specs.insert(0,("bus","N_in S_out",0,"bus",MOTION["A_lane_x_m"],launch_positions["bus"]))
    for vehicle_id,path,lane,kind,x,y in path_specs:
        ET.SubElement(routes,"route",id=f"{vehicle_id}_path",edges=path)
        departpos=project_position(net,f"{path.split()[0]}_{lane}",x,y)
        ET.SubElement(routes,"vehicle",id=vehicle_id,route=f"{vehicle_id}_path",type=kind,
                      depart="0" if kind=="bus" else str(DEPART),departPos=f"{departpos:.6f}",
                      departLane=str(lane),departSpeed=str(bus_speed if kind == "bus" else speed))
    traffic._write_xml(routes,directory/"vehicles.rou.xml")
    config = ET.Element("configuration")
    relative_network = Path(relpath(network_dir, directory))
    options = {
        "input": {"net-file": (relative_network / "corner.net.xml").as_posix(), "route-files": "vehicles.rou.xml",
                  "additional-files": (relative_network / "signals.add.xml").as_posix()},
        "time": {"begin": "0", "end": str(MOTION["simulation_end_seconds"]),
                 "step-length": str(MOTION["sample_seconds"])},
        "random_number": {"seed": str(seed)},
        "processing": {"time-to-teleport": "-1", "collision.action": "warn"},
        "report": {"no-step-log": "true", "duration-log.disable": "true"},
        "output": {"fcd-output": "trajectory.fcd.xml", "precision": "5"},
    }
    for group, values in options.items():
        block = ET.SubElement(config, group)
        for key, value in values.items():
            ET.SubElement(block, key, value=value)
    traffic._write_xml(config,directory/"corner.sumocfg")
    log=traffic._run([sumo,"-c",str(directory/"corner.sumocfg")],directory/"sumo.log")
    if any(term in log.casefold() for term in ("collision","teleport","invalid depart")):
        raise RuntimeError(f"Invalid traffic replay: {log}")
    return read_trajectory(directory/"trajectory.fcd.xml")


def read_trajectory(path):
    steps=[]
    for frame in ET.parse(path).getroot().findall("timestep"):
        cars={}
        for v in frame.findall("vehicle"):
            length,width,height=VEHICLES[v.get("type")]
            ident=v.get("id")
            cars[ident]=optics.VehiclePose(ident,float(v.get("x")),float(v.get("y")),float(v.get("angle")),
                                          length,width,height,float(v.get("speed")))
        if {"tx","r","t"} <= cars.keys():
            steps.append((float(frame.get("time")),cars))
    return steps
