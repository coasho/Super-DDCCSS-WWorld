"""Multi-seed Arena scenario evaluation and vectorized VecEnv throughput benchmark.

All metrics come strictly from native simulation referee state (`LiveSimulation.status()`
and `fsim.VecEnv` step timing): no synthetic outcomes, no hit fabrication, and clean
resource teardown between episodes.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass, field
import datetime as dt
import json
import math
import os
from pathlib import Path
import time
from typing import Any, Sequence

import numpy as np

from .live_scenario import LiveSimulation
from .vecenv import VecEnv


ARENA_EVAL_SCHEMA = "fsim.arena-eval.v1"
VECENV_BENCH_SCHEMA = "fsim.vecenv-bench.v1"


@dataclass
class EpisodeMetrics:
    """Authentic native referee metrics recorded for one headless episode."""

    seed: int
    sim_time_s: float
    wall_time_s: float
    throughput_x_rt: float
    winner: str
    blue_total: int
    blue_alive: int
    blue_losses: int
    red_total: int
    red_alive: int
    red_losses: int
    weapons_released: int
    weapon_hits: int
    hit_rate: float
    first_launch_s: float | None
    first_kill_s: float | None
    weapons_by_type: dict[str, dict[str, int]] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "seed": self.seed,
            "sim_time_s": round(self.sim_time_s, 3),
            "wall_time_s": round(self.wall_time_s, 4),
            "throughput_x_rt": round(self.throughput_x_rt, 3),
            "winner": self.winner,
            "blue_total": self.blue_total,
            "blue_alive": self.blue_alive,
            "blue_losses": self.blue_losses,
            "red_total": self.red_total,
            "red_alive": self.red_alive,
            "red_losses": self.red_losses,
            "weapons_released": self.weapons_released,
            "weapon_hits": self.weapon_hits,
            "hit_rate": round(self.hit_rate, 4),
            "first_launch_s": round(self.first_launch_s, 3) if self.first_launch_s is not None else None,
            "first_kill_s": round(self.first_kill_s, 3) if self.first_kill_s is not None else None,
            "weapons_by_type": self.weapons_by_type,
        }


@dataclass
class ArenaEvaluationReport:
    """Aggregated multi-seed combat evaluation report."""

    scenario_id: str
    generated_at_utc: str
    duration_limit_s: float
    workers: int
    stop_when_decided: bool
    episodes: list[EpisodeMetrics]
    blue_wins: int
    red_wins: int
    draws: int
    blue_win_rate: float
    red_win_rate: float
    draw_rate: float
    total_blue_kills: int
    total_red_kills: int
    exchange_ratio: float | None
    total_weapons_released: int
    total_weapon_hits: int
    overall_hit_rate: float
    mean_ammo_expended: float
    mean_first_launch_s: float | None
    mean_first_kill_s: float | None
    mean_throughput_x_rt: float
    total_wall_time_s: float
    weapons_by_type: dict[str, dict[str, int]] = field(default_factory=dict)

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": ARENA_EVAL_SCHEMA,
            "scenario_id": self.scenario_id,
            "generated_at_utc": self.generated_at_utc,
            "duration_limit_s": self.duration_limit_s,
            "workers": self.workers,
            "stop_when_decided": self.stop_when_decided,
            "episode_count": len(self.episodes),
            "summary": {
                "blue_wins": self.blue_wins,
                "red_wins": self.red_wins,
                "draws": self.draws,
                "blue_win_rate": round(self.blue_win_rate, 4),
                "red_win_rate": round(self.red_win_rate, 4),
                "draw_rate": round(self.draw_rate, 4),
                "total_blue_kills": self.total_blue_kills,
                "total_red_kills": self.total_red_kills,
                "exchange_ratio": round(self.exchange_ratio, 4) if self.exchange_ratio is not None else None,
                "total_weapons_released": self.total_weapons_released,
                "total_weapon_hits": self.total_weapon_hits,
                "overall_hit_rate": round(self.overall_hit_rate, 4),
                "mean_ammo_expended": round(self.mean_ammo_expended, 3),
                "mean_first_launch_s": round(self.mean_first_launch_s, 3) if self.mean_first_launch_s is not None else None,
                "mean_first_kill_s": round(self.mean_first_kill_s, 3) if self.mean_first_kill_s is not None else None,
                "mean_throughput_x_rt": round(self.mean_throughput_x_rt, 3),
                "total_wall_time_s": round(self.total_wall_time_s, 4),
                "weapons_by_type": self.weapons_by_type,
            },
            "episodes": [ep.to_dict() for ep in self.episodes],
        }


@dataclass
class VecEnvBenchmarkReport:
    """Authentic native vectorized `VecEnv` throughput benchmark report."""

    generated_at_utc: str
    num_envs: int
    vehicles_per_env: int
    num_vehicles: int
    steps: int
    warmup_steps: int
    task: str
    action: str
    aircraft: str
    workers: int
    dt: float
    frame_skip: int
    agent_step_seconds: float
    observation_size: int
    action_size: int
    wall_time_s: float
    total_env_steps: int
    total_fdm_vehicle_steps: int
    env_steps_per_sec: float
    fdm_vehicle_steps_per_sec: float
    x_realtime_total: float
    us_per_batch_step: float
    mean_reward: float
    finite_observations: bool
    finite_rewards: bool

    def to_dict(self) -> dict[str, Any]:
        return {
            "schema": VECENV_BENCH_SCHEMA,
            "generated_at_utc": self.generated_at_utc,
            "config": {
                "num_envs": self.num_envs,
                "vehicles_per_env": self.vehicles_per_env,
                "num_vehicles": self.num_vehicles,
                "steps": self.steps,
                "warmup_steps": self.warmup_steps,
                "task": self.task,
                "action": self.action,
                "aircraft": self.aircraft,
                "workers": self.workers,
                "dt": self.dt,
                "frame_skip": self.frame_skip,
                "agent_step_seconds": self.agent_step_seconds,
                "observation_size": self.observation_size,
                "action_size": self.action_size,
            },
            "metrics": {
                "wall_time_s": round(self.wall_time_s, 4),
                "total_env_steps": self.total_env_steps,
                "total_fdm_vehicle_steps": self.total_fdm_vehicle_steps,
                "env_steps_per_sec": round(self.env_steps_per_sec, 2),
                "fdm_vehicle_steps_per_sec": round(self.fdm_vehicle_steps_per_sec, 2),
                "x_realtime_total": round(self.x_realtime_total, 2),
                "us_per_batch_step": round(self.us_per_batch_step, 2),
                "mean_reward": round(self.mean_reward, 5),
                "finite_observations": self.finite_observations,
                "finite_rewards": self.finite_rewards,
            },
        }


def _classify_winner(blue_total: int, blue_alive: int, blue_losses: int,
                     red_total: int, red_alive: int, red_losses: int) -> str:
    if red_total > 0 and red_alive == 0 and blue_alive > 0:
        return "blue"
    if blue_total > 0 and blue_alive == 0 and red_alive > 0:
        return "red"
    if red_losses > blue_losses:
        return "blue"
    if blue_losses > red_losses:
        return "red"
    return "draw"


def evaluate_live_scenario(
    script_or_id: str | Path,
    *,
    seeds: Sequence[int] = (1001, 1002, 1003),
    duration_s: float = 90.0,
    step_s: float = 0.5,
    scenarios_dir: str | Path | None = None,
    workers: int = 0,
    stop_when_decided: bool = False,
    terrain: bool = True,
    terrain_offline: bool = True,
    weather_override: str | None = None,
    dt_s: float = 1.0 / 120.0,
    frame_skip: int = 2,
) -> ArenaEvaluationReport:
    """Run a live Python scenario headlessly across multiple seeds and aggregate native metrics."""
    seed_list = [int(s) for s in seeds]
    if not seed_list:
        raise ValueError("seeds must be non-empty")
    if duration_s <= 0.0:
        raise ValueError("duration_s must be positive")
    if step_s <= 0.0:
        raise ValueError("step_s must be positive")

    world_step_s = dt_s * max(1, int(frame_skip))
    ticks_per_poll = max(1, int(round(step_s / world_step_s)))
    episodes: list[EpisodeMetrics] = []
    agg_weapons: dict[str, dict[str, int]] = {}
    resolved_id = str(script_or_id)
    t_suite_start = time.perf_counter()

    for seed in seed_list:
        sim = LiveSimulation.from_script(
            script_or_id,
            scenarios_dir=scenarios_dir,
            seed=seed,
            ipc_name=f"arena-eval-{seed}-{os.getpid()}",
            publish=False,
            record_path=None,
            weather_override=weather_override,
            dt=dt_s,
            frame_skip=frame_skip,
            terrain=terrain,
            terrain_offline=terrain_offline,
            workers=workers,
            auto_start=True,
        )
        resolved_id = sim.scenario_id
        first_launch_s: float | None = None
        first_kill_s: float | None = None
        t0 = time.perf_counter()
        try:
            st = sim.status()
            while float(st.get("sim_time", 0.0)) + 1e-6 < duration_s and not sim.stop_requested:
                rem_s = duration_s - float(st.get("sim_time", 0.0))
                rem_ticks = max(1, int(math.ceil(rem_s / world_step_s)))
                st = sim.step(min(ticks_per_poll, rem_ticks), return_status=True)
                sim_t = float(st.get("sim_time", 0.0))
                if first_launch_s is None and int(st.get("weapons_released", 0)) > 0:
                    first_launch_s = sim_t
                sides = st.get("side_summary", {})
                b_loss = int(sides.get("blue", {}).get("losses", 0))
                r_loss = int(sides.get("red", {}).get("losses", 0))
                if first_kill_s is None and (b_loss > 0 or r_loss > 0):
                    first_kill_s = sim_t
                if stop_when_decided:
                    b_tot = int(sides.get("blue", {}).get("total", 0))
                    b_alive = int(sides.get("blue", {}).get("alive", 0))
                    r_tot = int(sides.get("red", {}).get("total", 0))
                    r_alive = int(sides.get("red", {}).get("alive", 0))
                    if (b_tot > 0 and b_alive == 0) or (r_tot > 0 and r_alive == 0):
                        break
            wall_s = max(1e-6, time.perf_counter() - t0)
        finally:
            sim.close()

        sim_time_s = float(st.get("sim_time", 0.0))
        sides = st.get("side_summary", {})
        blue_row = sides.get("blue", {})
        red_row = sides.get("red", {})
        blue_total = int(blue_row.get("total", 0))
        blue_alive = int(blue_row.get("alive", 0))
        blue_losses = int(blue_row.get("losses", 0))
        red_total = int(red_row.get("total", 0))
        red_alive = int(red_row.get("alive", 0))
        red_losses = int(red_row.get("losses", 0))
        released = int(st.get("weapons_released", 0))
        hits = int(st.get("weapon_hits", 0))
        w_by_type = {
            str(k): {
                "released": int(v.get("released", 0)),
                "hits": int(v.get("hits", 0)),
                "in_flight": int(v.get("in_flight", 0)),
            }
            for k, v in (st.get("weapons_by_type") or {}).items()
        }
        for k, v in w_by_type.items():
            agg = agg_weapons.setdefault(k, {"released": 0, "hits": 0, "in_flight": 0})
            agg["released"] += v["released"]
            agg["hits"] += v["hits"]
            agg["in_flight"] += v["in_flight"]

        winner = _classify_winner(blue_total, blue_alive, blue_losses, red_total, red_alive, red_losses)
        episodes.append(
            EpisodeMetrics(
                seed=seed,
                sim_time_s=sim_time_s,
                wall_time_s=wall_s,
                throughput_x_rt=sim_time_s / wall_s,
                winner=winner,
                blue_total=blue_total,
                blue_alive=blue_alive,
                blue_losses=blue_losses,
                red_total=red_total,
                red_alive=red_alive,
                red_losses=red_losses,
                weapons_released=released,
                weapon_hits=hits,
                hit_rate=(float(hits) / float(released)) if released > 0 else 0.0,
                first_launch_s=first_launch_s,
                first_kill_s=first_kill_s,
                weapons_by_type=w_by_type,
            )
        )

    total_wall = max(1e-6, time.perf_counter() - t_suite_start)
    n = len(episodes)
    blue_wins = sum(1 for e in episodes if e.winner == "blue")
    red_wins = sum(1 for e in episodes if e.winner == "red")
    draws = sum(1 for e in episodes if e.winner == "draw")
    total_blue_kills = sum(e.red_losses for e in episodes)
    total_red_kills = sum(e.blue_losses for e in episodes)
    exchange_ratio = (float(total_blue_kills) / float(total_red_kills)) if total_red_kills > 0 else None
    total_released = sum(e.weapons_released for e in episodes)
    total_hits = sum(e.weapon_hits for e in episodes)
    launch_times = [e.first_launch_s for e in episodes if e.first_launch_s is not None]
    kill_times = [e.first_kill_s for e in episodes if e.first_kill_s is not None]

    return ArenaEvaluationReport(
        scenario_id=resolved_id,
        generated_at_utc=dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        duration_limit_s=duration_s,
        workers=workers,
        stop_when_decided=stop_when_decided,
        episodes=episodes,
        blue_wins=blue_wins,
        red_wins=red_wins,
        draws=draws,
        blue_win_rate=blue_wins / n,
        red_win_rate=red_wins / n,
        draw_rate=draws / n,
        total_blue_kills=total_blue_kills,
        total_red_kills=total_red_kills,
        exchange_ratio=exchange_ratio,
        total_weapons_released=total_released,
        total_weapon_hits=total_hits,
        overall_hit_rate=(float(total_hits) / float(total_released)) if total_released > 0 else 0.0,
        mean_ammo_expended=float(total_released) / n,
        mean_first_launch_s=(sum(launch_times) / len(launch_times)) if launch_times else None,
        mean_first_kill_s=(sum(kill_times) / len(kill_times)) if kill_times else None,
        mean_throughput_x_rt=sum(e.throughput_x_rt for e in episodes) / n,
        total_wall_time_s=total_wall,
        weapons_by_type=agg_weapons,
    )


def benchmark_vecenv(
    *,
    num_envs: int = 16,
    vehicles_per_env: int = 1,
    steps: int = 200,
    warmup_steps: int = 5,
    task: str = "altitude_heading_hold",
    action: str = "surfaces",
    aircraft: str = "f16c",
    workers: int = 0,
    seed: int = 1,
    dt_s: float = 1.0 / 120.0,
    frame_skip: int = 2,
    terrain: bool = False,
) -> VecEnvBenchmarkReport:
    """Measure native `fsim.VecEnv` vectorized throughput and observation/reward sanity."""
    if num_envs < 1 or vehicles_per_env < 1 or steps < 1:
        raise ValueError("num_envs, vehicles_per_env, and steps must be >= 1")
    clean_aircraft = aircraft[7:] if aircraft.startswith("jsbsim:") else aircraft

    with VecEnv(
        num_envs=num_envs,
        vehicles_per_env=vehicles_per_env,
        task=task,
        action=action,
        aircraft=clean_aircraft,
        seed=seed,
        workers=workers,
        dt=dt_s,
        frame_skip=frame_skip,
        terrain=terrain,
        publish=False,
    ) as env:
        env.reset(seed=seed)
        actions = np.zeros((env.num_vehicles, env.action_size), dtype=np.float32)
        for _ in range(max(0, int(warmup_steps))):
            env.step(actions)

        fdm_before = int(env.vehicle_steps)
        finite_obs = True
        finite_rew = True
        reward_sum = 0.0
        reward_count = 0

        t0 = time.perf_counter()
        for step_idx in range(steps):
            # Subtle bounded control perturbation so FDM actuators are genuinely exercised.
            if env.action_size > 0:
                actions[:, 0] = 0.05 * math.sin(0.05 * step_idx)
            obs, rew, _term, _trunc = env.step(actions)
            if not bool(np.all(np.isfinite(obs))):
                finite_obs = False
            if not bool(np.all(np.isfinite(rew))):
                finite_rew = False
            reward_sum += float(np.sum(rew))
            reward_count += int(rew.size)
        wall_s = max(1e-6, time.perf_counter() - t0)
        fdm_after = int(env.vehicle_steps)

        total_env_steps = int(env.num_vehicles) * int(steps)
        total_fdm_steps = max(0, fdm_after - fdm_before)
        sim_seconds_total = float(total_env_steps) * float(env.agent_step_seconds)

        return VecEnvBenchmarkReport(
            generated_at_utc=dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
            num_envs=int(env.num_envs),
            vehicles_per_env=int(env.vehicles_per_env),
            num_vehicles=int(env.num_vehicles),
            steps=int(steps),
            warmup_steps=int(max(0, warmup_steps)),
            task=task,
            action=action,
            aircraft=aircraft,
            workers=int(workers),
            dt=float(dt_s),
            frame_skip=int(frame_skip),
            agent_step_seconds=float(env.agent_step_seconds),
            observation_size=int(env.observation_size),
            action_size=int(env.action_size),
            wall_time_s=wall_s,
            total_env_steps=total_env_steps,
            total_fdm_vehicle_steps=total_fdm_steps,
            env_steps_per_sec=float(total_env_steps) / wall_s,
            fdm_vehicle_steps_per_sec=float(total_fdm_steps) / wall_s,
            x_realtime_total=sim_seconds_total / wall_s,
            us_per_batch_step=(wall_s * 1e6) / float(steps),
            mean_reward=(reward_sum / float(reward_count)) if reward_count > 0 else 0.0,
            finite_observations=finite_obs,
            finite_rewards=finite_rew,
        )


def format_arena_markdown(report: ArenaEvaluationReport) -> str:
    """Format an `ArenaEvaluationReport` as a compact Markdown summary table."""
    er = f"{report.exchange_ratio:.2f}" if report.exchange_ratio is not None else "N/A (0 blue losses)"
    fl = f"{report.mean_first_launch_s:.1f}s" if report.mean_first_launch_s is not None else "N/A"
    fk = f"{report.mean_first_kill_s:.1f}s" if report.mean_first_kill_s is not None else "N/A"
    lines = [
        f"# Arena Multi-Seed Evaluation: `{report.scenario_id}`",
        "",
        f"- Generated (UTC): `{report.generated_at_utc}`",
        f"- Episodes: `{len(report.episodes)}` (duration limit `{report.duration_limit_s:.1f}s`, workers=`{report.workers}`)",
        f"- Outcomes: Blue `{report.blue_wins}` ({report.blue_win_rate * 100:.1f}%) | "
        f"Red `{report.red_wins}` ({report.red_win_rate * 100:.1f}%) | "
        f"Draw `{report.draws}` ({report.draw_rate * 100:.1f}%)",
        f"- Kills / Exchange Ratio: Blue kills `{report.total_blue_kills}`, Red kills `{report.total_red_kills}`, "
        f"Exchange ratio `{er}`",
        f"- Ordnance: `{report.total_weapons_released}` released, `{report.total_weapon_hits}` hits "
        f"({report.overall_hit_rate * 100:.1f}% hit rate, mean `{report.mean_ammo_expended:.2f}`/episode)",
        f"- Engagement Timing: mean first launch `{fl}`, mean first kill `{fk}`",
        f"- Performance: mean `{report.mean_throughput_x_rt:.2f}x` real-time (total wall `{report.total_wall_time_s:.2f}s`)",
        "",
        "| Seed | Winner | Sim (s) | Wall (s) | Speed (xRT) | Blue Alive/Tot | Red Alive/Tot | Released | Hits | Hit Rate | First Launch | First Kill |",
        "| ---: | :---: | ---: | ---: | ---: | :---: | :---: | ---: | ---: | ---: | ---: | ---: |",
    ]
    for ep in report.episodes:
        fl_s = f"{ep.first_launch_s:.1f}s" if ep.first_launch_s is not None else "-"
        fk_s = f"{ep.first_kill_s:.1f}s" if ep.first_kill_s is not None else "-"
        lines.append(
            f"| {ep.seed} | {ep.winner} | {ep.sim_time_s:.1f} | {ep.wall_time_s:.2f} | "
            f"{ep.throughput_x_rt:.2f}x | {ep.blue_alive}/{ep.blue_total} | {ep.red_alive}/{ep.red_total} | "
            f"{ep.weapons_released} | {ep.weapon_hits} | {ep.hit_rate * 100:.1f}% | {fl_s} | {fk_s} |"
        )
    if report.weapons_by_type:
        lines += [
            "",
            "## Weapons Breakdown",
            "",
            "| Store | Released | Hits | Hit Rate | In Flight (end) |",
            "| :--- | ---: | ---: | ---: | ---: |",
        ]
        for store_id, stats in sorted(report.weapons_by_type.items()):
            rel = stats["released"]
            hit = stats["hits"]
            hr = (100.0 * hit / rel) if rel > 0 else 0.0
            lines.append(f"| `{store_id}` | {rel} | {hit} | {hr:.1f}% | {stats['in_flight']} |")
    return "\n".join(lines) + "\n"


def format_vecenv_markdown(report: VecEnvBenchmarkReport) -> str:
    """Format a `VecEnvBenchmarkReport` as Markdown."""
    lines = [
        "# Vectorized `VecEnv` Throughput Benchmark",
        "",
        f"- Generated (UTC): `{report.generated_at_utc}`",
        f"- Batch: `{report.num_envs}` envs x `{report.vehicles_per_env}` vehicles = `{report.num_vehicles}` vehicles (`{report.aircraft}`)",
        f"- Task / Action: `{report.task}` / `{report.action}` (obs=`{report.observation_size}`, act=`{report.action_size}`, workers=`{report.workers}`)",
        f"- Timed steps: `{report.steps}` batch steps (`{report.total_env_steps}` env-steps, `{report.total_fdm_vehicle_steps}` FDM vehicle-steps)",
        "",
        "| Metric | Value |",
        "| :--- | ---: |",
        f"| Wall Time | `{report.wall_time_s:.4f} s` |",
        f"| Batch Step Latency | `{report.us_per_batch_step:.1f} us/step` |",
        f"| Env Step Throughput | `{report.env_steps_per_sec:,.1f} env-steps/s` |",
        f"| FDM Vehicle-Step Throughput | `{report.fdm_vehicle_steps_per_sec:,.1f} vehicle-steps/s` |",
        f"| Aggregate Realtime Factor | `{report.x_realtime_total:,.2f}x RT` |",
        f"| Mean Reward | `{report.mean_reward:.5f}` |",
        f"| Finite Obs / Rewards | `{report.finite_observations}` / `{report.finite_rewards}` |",
    ]
    return "\n".join(lines) + "\n"


def write_report_files(
    report_dict: dict[str, Any],
    markdown_text: str,
    *,
    json_path: str | Path | None = None,
    md_path: str | Path | None = None,
) -> None:
    if json_path is not None:
        jp = Path(json_path)
        jp.parent.mkdir(parents=True, exist_ok=True)
        jp.write_text(json.dumps(report_dict, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    if md_path is not None:
        mp = Path(md_path)
        mp.parent.mkdir(parents=True, exist_ok=True)
        mp.write_text(markdown_text, encoding="utf-8")


def _parse_seeds(raw: str) -> list[int]:
    out: list[int] = []
    for tok in raw.split(","):
        tok = tok.strip()
        if not tok:
            continue
        if "-" in tok and not tok.startswith("-"):
            a_s, b_s = tok.split("-", 1)
            a, b = int(a_s), int(b_s)
            step = 1 if b >= a else -1
            out.extend(range(a, b + step, step))
        else:
            out.append(int(tok))
    return out


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="fsim.arena_benchmark",
        description="Multi-seed live scenario evaluation and vectorized VecEnv throughput benchmark.",
    )
    sub = parser.add_subparsers(dest="cmd", required=True)

    p_eval = sub.add_parser("eval", help="Evaluate a live Python scenario across multiple seeds.")
    p_eval.add_argument("scenario", help="Scenario ID under scenarios/ or path to main.py")
    p_eval.add_argument("--seeds", default="1001,1002,1003", help="Comma-separated seeds or ranges (e.g. 1001-1005)")
    p_eval.add_argument("--duration", type=float, default=90.0, help="Max simulated seconds per episode")
    p_eval.add_argument("--step-s", type=float, default=0.5, help="Referee telemetry polling interval in seconds")
    p_eval.add_argument("--workers", type=int, default=0, help="Native worker threads (0=auto, 1=serial)")
    p_eval.add_argument("--stop-when-decided", action="store_true", help="Stop episode early if one side is wiped out")
    p_eval.add_argument("--no-terrain", action="store_true", help="Disable terrain lookup for fast flat-earth sweep")
    p_eval.add_argument("--scenarios-dir", default=None, help="Override scenarios/ root directory")
    p_eval.add_argument("--json-out", default=None, help="Optional path to write structured JSON report")
    p_eval.add_argument("--md-out", default=None, help="Optional path to write Markdown report")

    p_vec = sub.add_parser("vecenv", help="Benchmark vectorized native fsim.VecEnv throughput.")
    p_vec.add_argument("--num-envs", type=int, default=16)
    p_vec.add_argument("--vehicles-per-env", type=int, default=1)
    p_vec.add_argument("--steps", type=int, default=200)
    p_vec.add_argument("--warmup-steps", type=int, default=5)
    p_vec.add_argument("--task", default="altitude_heading_hold")
    p_vec.add_argument("--action", default="surfaces")
    p_vec.add_argument("--aircraft", default="f16c")
    p_vec.add_argument("--workers", type=int, default=0)
    p_vec.add_argument("--seed", type=int, default=1)
    p_vec.add_argument("--terrain", action="store_true")
    p_vec.add_argument("--json-out", default=None)
    p_vec.add_argument("--md-out", default=None)

    args = parser.parse_args(list(argv) if argv is not None else None)
    if args.cmd == "eval":
        seeds = _parse_seeds(args.seeds)
        rep = evaluate_live_scenario(
            args.scenario,
            seeds=seeds,
            duration_s=args.duration,
            step_s=args.step_s,
            scenarios_dir=args.scenarios_dir,
            workers=args.workers,
            stop_when_decided=args.stop_when_decided,
            terrain=not args.no_terrain,
        )
        md = format_arena_markdown(rep)
        write_report_files(rep.to_dict(), md, json_path=args.json_out, md_path=args.md_out)
        print(md)
        return 0

    rep_v = benchmark_vecenv(
        num_envs=args.num_envs,
        vehicles_per_env=args.vehicles_per_env,
        steps=args.steps,
        warmup_steps=args.warmup_steps,
        task=args.task,
        action=args.action,
        aircraft=args.aircraft,
        workers=args.workers,
        seed=args.seed,
        terrain=args.terrain,
    )
    md_v = format_vecenv_markdown(rep_v)
    write_report_files(rep_v.to_dict(), md_v, json_path=args.json_out, md_path=args.md_out)
    print(md_v)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
