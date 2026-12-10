"""Build causal geometry and pilot inputs for the daylight experiment."""

import csv
from dataclasses import dataclass, replace
import math

from .glare_replay import LAYOUT, SITE, added_receiver_noise, glare, sun_for
from .study_optics import poses_at
from sumo_poc import optics, residual_benchmark as benchmark, traffic, validate
from sumo_poc.validation_optics import make_profile, pilot_action


@dataclass(frozen=True)
class Replay:
    episodes: list
    estimates: dict
    light_records: list


def _nominal(poses, env, config):
    return optics.channel_pair(poses["tx"],poses["r"],poses["t"],poses.values(),SITE,env,config=config)


def _turn_frames(study, row):
    return [traffic.Frame(time,{key:traffic.Vehicle(p.x,p.y,math.radians(90-p.heading_deg),
                                                    p.speed,p.length,p.width,p.height)
                                for key,p in cars.items()}) for time,cars in poses_at(study,row["fcd"])]


def _update_pilots(innovation, baseline_truth, new_truth, baseline_nominal, sun_nominal):
    if innovation is None:
        return None,None
    assert min(baseline_truth,new_truth,baseline_nominal,sun_nominal)>0
    measured = innovation+math.log(baseline_nominal)+math.log(new_truth/baseline_truth)
    if measured<-35*validate.LOG10:
        return None,None
    return measured-math.log(baseline_nominal),measured-math.log(sun_nominal)


def _trend(inputs, index, samples, weight):
    if index==0:
        return inputs
    newest = ((index-1)//benchmark.CADENCE)*benchmark.CADENCE
    older = newest-benchmark.CADENCE
    if older<0:
        return inputs
    adjusted = []
    for side,features in enumerate(inputs):
        prior = samples[older].probe_innovations[side]
        age = features.pilot_age_s
        if prior is not None and features.pilot_valid:
            ratio_change = features.pilot_log_ratio-max(-8,min(8,prior))
            change = weight*ratio_change*(age+benchmark.DELAY*validate.DT)/(benchmark.CADENCE*validate.DT)
            trend = max(-math.log(2),min(math.log(2),change))
            features = replace(features,pilot_log_ratio=max(-8,min(8,features.pilot_log_ratio+trend)))
        adjusted.append(features)
    return tuple(adjusted)


def _episode(frames, seed, scale, config):
    original = validate.collect(frames,LAYOUT,SITE,seed,"turning",config)
    poses = [validate.to_poses(frame) for frame in frames]
    ambient = validate.choose_env(validate.seeded("environment",LAYOUT,seed)).ambient
    profile, sun = make_profile(LAYOUT,seed),sun_for(seed)
    probe = pilot_action(config)
    raw, solar, light = [],[],[]
    forecast_loads = []
    # Controllers know the diffuse-versus-sunny weather class. The weaker and
    # stronger sensitivity cases retain the ordinary sunny forecast parameters.
    use_sun_proxy = float(scale>0)
    for sample,state in zip(original.samples,poses,strict=True):
        visible, loads = zip(*(glare(state[key],sun,profile,ambient,config) for key in ("r","t")))
        true_pair = added_receiver_noise(sample.truth,[scale*load for load in loads])
        measured = sample.observed
        conditions = sample.environment
        nominal = _nominal(measured,conditions,config)
        estimated_loads = [use_sun_proxy*glare(measured[key],sun,profile,conditions.ambient,config,estimated=True)[1]
                           for key in ("r","t")]
        solar_nominal = added_receiver_noise(nominal,estimated_loads)
        old_truth, new_truth, normal, improved = (validate.snrs(pair,probe)
                                                  for pair in (sample.truth,true_pair,nominal,solar_nominal))
        standard,new = zip(*(_update_pilots(*values) for values in zip(sample.probe_innovations,old_truth,
                                                                     new_truth,normal,improved,strict=True)))
        raw.append(replace(sample,truth=true_pair,probe_innovations=standard))
        solar.append(replace(sample,truth=true_pair,probe_innovations=new))
        future = {key:validate.project(p,benchmark.DELAY*validate.DT) for key,p in measured.items()}
        next_loads = [use_sun_proxy*glare(future[key],sun,profile,conditions.ambient,config,estimated=True)[1]
                      for key in ("r","t")]
        forecast_loads.append(next_loads)
        light.append(dict(seed=seed,time_s=sample.time,nlos=sample.eligibility,
                          A_solar_visibility=visible[0],B_solar_visibility=visible[1],
                          A_variance_ratio=1+scale*loads[0],B_variance_ratio=1+scale*loads[1],
                          B_projected_variance_ratio=1+next_loads[1],A_x=state["r"].x,A_y=state["r"].y,
                          B_x=state["t"].x,B_y=state["t"].y,B_heading_deg=state["t"].heading_deg))

    raw_episode = replace(original,samples=raw)
    solar_episode = replace(original,samples=solar)
    raw_estimates = validate.build_estimates(raw_episode,benchmark.DELAY,benchmark.CADENCE,config)
    conventional = validate.build_estimates(solar_episode,benchmark.DELAY,benchmark.CADENCE,config)
    estimates, half, full = [],[],[]
    for index,(estimate,loads) in enumerate(zip(conventional,forecast_loads,strict=True)):
        nominal = added_receiver_noise(estimate.nominal,loads)
        features = tuple(replace(row,ambient=row.ambient*(1+load))
                         for row,load in zip(estimate.inputs,loads,strict=True))
        target_index = index+benchmark.DELAY
        targets = (None,None)
        if target_index<len(solar):
            targets = tuple(math.log(actual/predicted) if actual>0 and predicted>0 else None
                            for actual,predicted in zip(validate.snrs(solar[target_index].truth,probe),
                                                        validate.snrs(nominal,probe),strict=True))
        estimates.append(validate.Estimate(nominal,features,targets))
        half.append(validate.Estimate(nominal,_trend(features,index,solar,0.5),targets))
        full.append(validate.Estimate(nominal,_trend(features,index,solar,1.0),targets))
    return raw_episode,{"raw":raw_estimates,"solar":estimates,"trend_half":half,"trend_full":full},light


def make_replay(study, split, scale, config):
    with (study/"traffic_index.csv").open(encoding="utf-8",newline="") as stream:
        rows = [row for row in csv.DictReader(stream) if row["split"]==split]
    episodes, light = [],[]
    views = {key:[] for key in ("raw","solar","trend_half","trend_full")}
    for row in rows:
        episode, estimates, trace = _episode(_turn_frames(study,row), int(row["seed"]),scale,config)
        episodes.append(episode)
        for key,values in estimates.items():
            views[key].append(values)
        light.extend(trace)
    return Replay(episodes,views,light)
